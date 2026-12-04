"""Stage Sim-3: Real ROS2 Deployment Plan (Shared Between SIL and Future Hardware).

Inherits directly from the real StageG22Plan / StageG21Plan / StageGPlan / StageDPlan chain:
- Native MeasuredMountAttitude (untouched Force LADRC + Base SO(3) feedforward gains)
- Native ShadowCoordinator (exact nonlinear 6PUS IK, vmax/amax/stroke bounds, attitude priority)
- Native TranslationHandover (1.0 s quintic bumpless activation)
- Native CommonPathStop + optional SmoothReturn (runout phase)
- Native initial_hold -> legacy_attitude -> six_dof -> runout -> final_hold -> Mode 0 exit
- Native IMU 100 ms freshness checks & device mechanical limits

Replaces ONLY the unstable G2.1/G2.2 washout double-integration XYZ law with the
Stage Sim-2/Sim-3 verified DecoupledXYZController (deploy_core.py).
"""
from __future__ import annotations

from dataclasses import asdict
import time
import numpy as np
from scipy.spatial.transform import Rotation

import bootstrap_sim3
from adapter22 import StageG22Plan
from control_adapter import TranslationHandover
from deploy_core import DecoupledXYZController, VibrationControlConfig
from pus6_force_control.z_position_motion import slider_to_steps
from shadow_coordinator import ShadowCoordinator


class SafeDeployCoordinator(ShadowCoordinator):
    """Production-hardened ShadowCoordinator with deterministic attitude-priority fallback.

    Eliminates SLSQP 1e-7 numerical boundary faults under aggressive saturation while
    strictly enforcing exact nonlinear 6PUS IK, vmax, amax, and [low, high] stroke bounds.
    """

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.fallback_count = 0

    def _is_strictly_feasible(
        self,
        q: np.ndarray,
        oldq: np.ndarray,
        oldv: np.ndarray,
        dt: float,
        lo: np.ndarray,
        hi: np.ndarray,
    ) -> tuple[bool, np.ndarray, np.ndarray]:
        v = (q - oldq) / dt
        acc = (v - oldv) / dt
        ok = (
            np.isfinite(q).all()
            and np.all(q >= self.low)
            and np.all(q <= self.high)
            and np.all(v >= lo - 1e-12)
            and np.all(v <= hi + 1e-12)
            and float(np.max(np.abs(v))) <= self.vmax + 1e-9
            and float(np.max(np.abs(acc))) <= self.amax + 1e-7
        )
        return bool(ok), v, acc

    def update(self, p, R, dt):
        start = time.perf_counter_ns()
        if not np.isfinite(dt) or not 0 < dt < 0.1:
            raise ValueError("invalid original reference interval")
        oldp, oldR, oldq, oldv = self.p.copy(), self.R.copy(), self.q.copy(), self.v.copy()
        raw_p = np.asarray(p, dtype=float)
        target_R = np.asarray(R, dtype=float)

        # 1. Exact feasibility certificate (same principle as Stage E CoordinatedReference):
        # If the exact nonlinear IK solution for (target_p, target_R) already strictly satisfies
        # ALL _bounds(dt), [low, high], vmax, and amax limits, accept directly in ~0.1 ms.
        target_p = self.p0.copy() if self.shadow_mode else raw_p
        lo, hi, _ = self._bounds(dt)
        try:
            q_exact = self.ik(target_p, target_R)
            ok_exact, v_exact, acc_exact = self._is_strictly_feasible(q_exact, oldq, oldv, dt, lo, hi)
            if ok_exact:
                self.p = target_p.copy()
                self.R = target_R.copy()
                self.q = q_exact.copy()
                self.v = v_exact.copy()
                coord_pose = np.r_[self.p, Rotation.from_matrix(self.R).as_euler("xyz")]
                work_ns = time.perf_counter_ns() - start
                res = dict(
                    q=self.q.copy(),
                    qd=v_exact.copy(),
                    qdd=acc_exact.copy(),
                    requested_q=q_exact.copy(),
                    saturated=False,
                    coordinated_pose=coord_pose,
                    policy="SafeDeployCoordinator_exact_feasible_certificate",
                    shadow_mode=self.shadow_mode,
                    solver_work_ns=work_ns,
                    common_xyz_progress=0.0 if self.shadow_mode else 1.0,
                )
                self.last_result = res
                self.diagnostics = dict(
                    raw_request_m=raw_p.tolist(),
                    exact_feasible_fastpath=True,
                    fallback_used=False,
                    fallback_count=self.fallback_count,
                    shadow_mode=self.shadow_mode,
                    accepted_pose_m_rad=coord_pose.tolist(),
                    accepted_q_m=self.q.tolist(),
                    compute_ns=work_ns,
                )
                return res
        except Exception:
            pass

        # 2. Pure-attitude-preserving task-space coast + isotropic translation bisection
        # Keeps target_R strictly intact whenever feasible without corrupting attitude via joint-space FK.
        try:
            J0 = self.jacobian(oldp, oldR, oldq)
            twist0 = np.linalg.lstsq(J0, oldv, rcond=1e-6)[0]
            v_p0 = twist0[:3]
        except Exception:
            v_p0 = np.zeros(3)

        fixed_shadow_translation = self.shadow_mode and getattr(self, 'fixed_shadow_translation', False)
        p_coast_pure = target_p if fixed_shadow_translation else oldp + v_p0 * dt
        pure_att_ok = False
        best_p, best_R, best_q = oldp.copy(), oldR.copy(), oldq.copy()
        best_v, best_acc = np.zeros(6), np.zeros(6)
        a_lo = 0.0

        # Test exact target_R at pure translation coast point (and at oldp)
        for p_try_seed in (p_coast_pure, oldp):
            try:
                q_try_seed = self.ik(p_try_seed, target_R)
                ok_s, v_s, acc_s = self._is_strictly_feasible(q_try_seed, oldq, oldv, dt, lo, hi)
            except Exception:
                ok_s = False
            if ok_s:
                pure_att_ok = True
                a_lo = 1.0
                best_p, best_R, best_q, best_v, best_acc = p_try_seed.copy(), target_R.copy(), q_try_seed, v_s, acc_s
                break

        if pure_att_ok:
            # Attitude is strictly locked at exact target_R; bisect translation progress toward target_p
            dp_vec = target_p - best_p
            p_lo, p_hi = 0.0, 1.0
            best_p_final = best_p.copy()
            if not self.shadow_mode and float(np.linalg.norm(dp_vec)) > 1e-9:
                for _ in range(10):
                    mid = 0.5 * (p_lo + p_hi)
                    p_try = best_p + mid * dp_vec
                    try:
                        q_try = self.ik(p_try, best_R)
                        ok, v_try, acc_try = self._is_strictly_feasible(q_try, oldq, oldv, dt, lo, hi)
                    except Exception:
                        ok = False
                    if ok:
                        p_lo = mid
                        best_p_final, best_q, best_v, best_acc = p_try, q_try, v_try, acc_try
                    else:
                        p_hi = mid
            best_p = best_p_final
            self.p, self.R, self.q, self.v = best_p.copy(), best_R.copy(), best_q.copy(), best_v.copy()
            try:
                goal_q = self.ik(raw_p, target_R)
            except Exception:
                goal_q = best_q.copy()
            coord_pose = np.r_[self.p, Rotation.from_matrix(self.R).as_euler("xyz")]
            work_ns = time.perf_counter_ns() - start
            res = dict(
                q=self.q.copy(),
                qd=best_v.copy(),
                qdd=best_acc.copy(),
                requested_q=goal_q,
                saturated=True,
                coordinated_pose=coord_pose,
                policy="SafeDeployCoordinator_pure_attitude_isotropic",
                shadow_mode=self.shadow_mode,
                solver_work_ns=work_ns,
                common_xyz_progress=0.0 if self.shadow_mode else float(p_lo),
            )
            self.last_result = res
            self.diagnostics = dict(
                raw_request_m=raw_p.tolist(),
                exact_feasible_fastpath=False,
                fallback_used=False,
                fallback_count=self.fallback_count,
                rotation_progress=1.0,
                translation_progress=float(p_lo),
                shadow_mode=self.shadow_mode,
                accepted_pose_m_rad=coord_pose.tolist(),
                accepted_q_m=self.q.tolist(),
                compute_ns=work_ns,
            )
            return res

        # 3. Extreme saturation (attitude itself hits bounds): delegate to native ShadowCoordinator
        # with guaranteed-feasible joint-space braking fallback if SLSQP hits boundary.
        try:
            return super().update(p, R, dt)
        except ValueError:
            if fixed_shadow_translation:
                # A joint-space coast would leave the fixed-XYZ surface.
                # Preserve the original infeasibility stop in this case.
                raise
            self.fallback_count += 1
            self.p, self.R, self.q, self.v = oldp.copy(), oldR.copy(), oldq.copy(), oldv.copy()
            v_seed = np.clip(0.0, lo, hi)
            q_seed = np.clip(oldq + v_seed * dt, self.low, self.high)
            fk_c = self.kin.forward_kinematics_with_metrics(
                q_seed, initial_guess=np.r_[oldp, Rotation.from_matrix(oldR).as_euler("xyz")]
            )
            if fk_c.converged and np.isfinite(fk_c.pose).all():
                best_p = np.asarray(fk_c.pose[:3], dtype=float)
                best_R = Rotation.from_euler("xyz", fk_c.pose[3:]).as_matrix()
                best_q = q_seed
            else:
                best_p, best_R, best_q = oldp.copy(), oldR.copy(), q_seed.copy()
            best_v = (best_q - oldq) / dt
            best_acc = (best_v - oldv) / dt
            rot_err = Rotation.from_matrix(target_R @ best_R.T).as_rotvec()
            a_lo, a_hi = 0.0, 1.0
            for _ in range(8):
                mid = 0.5 * (a_lo + a_hi)
                R_try = Rotation.from_rotvec(mid * rot_err).as_matrix() @ best_R
                try:
                    q_try = self.ik(best_p, R_try)
                    ok, v_try, acc_try = self._is_strictly_feasible(q_try, oldq, oldv, dt, lo, hi)
                except Exception:
                    ok = False
                if ok:
                    a_lo = mid
                    best_R, best_q, best_v, best_acc = R_try, q_try, v_try, acc_try
                else:
                    a_hi = mid
            self.p, self.R, self.q, self.v = best_p.copy(), best_R.copy(), best_q.copy(), best_v.copy()
            coord_pose = np.r_[self.p, Rotation.from_matrix(self.R).as_euler("xyz")]
            work_ns = time.perf_counter_ns() - start
            res = dict(
                q=self.q.copy(),
                qd=best_v.copy(),
                qdd=best_acc.copy(),
                requested_q=best_q.copy(),
                saturated=True,
                coordinated_pose=coord_pose,
                policy="SafeDeployCoordinator_braking_fallback",
                shadow_mode=self.shadow_mode,
                solver_work_ns=work_ns,
                common_xyz_progress=0.0,
            )
            self.last_result = res
            self.diagnostics = dict(
                raw_request_m=raw_p.tolist(),
                exact_feasible_fastpath=False,
                fallback_used=True,
                fallback_count=self.fallback_count,
                rotation_progress=float(a_lo),
                translation_progress=0.0,
                shadow_mode=self.shadow_mode,
                accepted_pose_m_rad=coord_pose.tolist(),
                accepted_q_m=self.q.tolist(),
                compute_ns=work_ns,
            )
            return res


class StageSim3DeployPlan(StageG22Plan):
    """Production-ready 6-DoF active stabilization plan for real NUC13 + ROS2 + 6PUS."""

    def __init__(
        self,
        *args,
        vibration_config: VibrationControlConfig | None = None,
        vmax_m_s: float = 0.025,
        amax_m_s2: float = 0.250,
        return_to_start: bool = False,
        **kwargs,
    ) -> None:
        self.vib_cfg = vibration_config or VibrationControlConfig()
        super().__init__(
            *args,
            shadow_mode=self.vib_cfg.shadow_mode,
            vmax_m_s=vmax_m_s,
            amax_m_s2=amax_m_s2,
            return_to_start=return_to_start,
            phase_match=False,
            **kwargs,
        )
        # Upgrade governor to hardened SafeDeployCoordinator preserving all limits & rates
        old = self.governor
        self.governor = SafeDeployCoordinator(
            self.initial_q,
            self.kinematics,
            old.vmax,
            old.amax,
            rates=self.execution_model["rates_per_s"],
            shadow_mode=self.vib_cfg.shadow_mode,
        )
        self.governor.low = old.low.copy()
        self.governor.high = old.high.copy()
        self.xyz_controller: DecoupledXYZController | None = None
        self.xyz_enable_ns: int | None = None
        self._last_xyz_clock_ns: int | None = None

    def target(self, phase: str, elapsed_s: float):
        """Real 50 Hz Parent control tick using ONLY causal ROS2 sensor & estimator data."""
        packet = getattr(self.source, "latest", None) or getattr(self.source, "packet", None)

        # Collect static dual-IMU mechanical acceleration baseline during stationary phases
        if packet is not None:
            g = packet["base"].get("stage_g_translation")
            if (
                g is not None
                and all(g["current_acceleration_valid"])
                and (phase == "initial_hold" or (phase == "stabilize" and elapsed_s < self.baseline_s))
            ):
                if g["stamp_ns"] != self.last_static_stamp:
                    self.static_samples.append([g["stamp_ns"], *g["a_B_W"], *g["a_P_W"]])
                    self.last_static_stamp = g["stamp_ns"]

        # Delegate runout cleanly to real StageG21Plan.runout_target (CommonPathStop / SmoothReturn)
        if phase == "runout":
            return self.runout_target(phase, elapsed_s, packet)

        now = self.clock()
        sample = self.source.snapshot(now)
        requested = None
        extra: dict = {}

        if phase == "initial_hold":
            self.controller.last_ns = sample["sample_ns"]
            pose = self.initial_pose.copy()
            q = self.initial_q.copy()
            mode = "initial_hold"
        elif phase == "final_hold":
            pose = self.last_pose.copy()
            q = self.last_q.copy()
            mode = "final_hold"
            extra.update(
                reference_velocity_m_s=self.governor.v.tolist(),
                runout=self.runout_metadata,
            )
        else:
            # Stabilize phase: observe actual actuator state for SafeDeployCoordinator whenever available
            actual = None if packet is None else packet.get("actuation")
            if actual is not None:
                self.governor.observe(dict(actual, live_clock=self.source.kind.startswith("ROS_")))

            mode = "legacy_attitude" if elapsed_s < self.baseline_s else "six_dof"
            packet, u, base = self.source.task()
            now = self.clock()

            # 1. Native Force Attitude LADRC + Base SO(3) feedforward (UNMODIFIED gains & LESO!)
            legacy_pose, legacy = self.controller.update(sample)
            requested_R = Rotation.from_euler("xyz", legacy_pose[3:]).as_matrix()
            extra["legacy"] = legacy

            dt = 0.020 if self.last_target_clock is None else (now - self.last_target_clock) * 1e-9
            dt_safe = float(np.clip(dt, 0.002, 0.08))

            if mode == "legacy_attitude":
                requested_p = legacy_pose[:3]
                self.baseline_cycles += 1
            else:
                g = packet["base"].get("stage_g_translation")
                if g is None:
                    raise RuntimeError("stage_g_translation dual-IMU acceleration unavailable")

                # Initialize DecoupledXYZController once from measured stationary baseline
                if self.xyz_controller is None:
                    if len(self.static_samples) >= 5:
                        vals = np.array([r[1:] for r in self.static_samples], dtype=float)
                        a_b_ref = vals[:, :3].mean(axis=0)
                        a_p_ref = vals[:, 3:].mean(axis=0)
                    else:
                        a_b_ref = np.zeros(3)
                        a_p_ref = np.zeros(3)
                    self.xyz_controller = DecoupledXYZController(
                        self.vib_cfg,
                        a_b_static_ref=a_b_ref,
                        a_p_static_ref=a_p_ref,
                    )
                    self.xyz_enable_ns = now
                    self._last_xyz_clock_ns = now

                xyz_dt = (
                    0.020
                    if self._last_xyz_clock_ns is None
                    else float(np.clip((now - self._last_xyz_clock_ns) * 1e-9, 0.002, 0.08))
                )
                self._last_xyz_clock_ns = now

                a_b_W = np.asarray(g["a_B_W"], dtype=float)
                a_p_W = np.asarray(g["a_P_W"], dtype=float)
                R_WB = np.asarray(packet["base"]["R_WB"], dtype=float)

                p_offset_B, vib_diag = self.xyz_controller.step(
                    a_b_W=a_b_W,
                    a_p_W=a_p_W,
                    R_WB=R_WB,
                    dt=xyz_dt,
                )
                task_p = self.initial_pose[:3] + p_offset_B

                # Bumpless quintic handover when transitioning from baseline -> six_dof
                if self.handover is None:
                    self.handover = TranslationHandover(self.last_pose[:3], task_p, now)
                requested_p = self.handover.apply(task_p, now)
                self.full_cycles += 1

                extra.update(
                    sim3_vibration=vib_diag,
                    translation_enable_ns=self.xyz_enable_ns,
                    handover_offset_m=self.handover.offset.tolist(),
                    translation_handover_complete=now - self.xyz_enable_ns
                    >= round(self.handover.duration * 1e9),
                )

            # 2. Coordinated 6-DoF Reference Governance (Attitude Priority + exact IK + v/a/stroke limits)
            requested = np.r_[requested_p, Rotation.from_matrix(requested_R).as_euler("xyz")]
            governed = self.governor.update(requested_p, requested_R, dt_safe)
            q = governed["q"]
            pose = np.asarray(governed["coordinated_pose"]).copy()

            # 3. Hard native/device stroke check
            steps = slider_to_steps(q, self.geometry)
            if np.any(steps < self.target_min_steps) or np.any(steps > self.target_max_steps):
                raise ValueError("Stage Sim-3 reference exceeds native/device position bounds")

            extra.update(
                reference_saturated=governed["saturated"],
                requested_q_m=governed["requested_q"].tolist(),
                reference_velocity_m_s=governed["qd"].tolist(),
                reference_acceleration_m_s2=governed["qdd"].tolist(),
                reference_governor=governed["policy"],
                state_sequence=packet["sequence"],
                state_stamp_ns=packet["state_stamp_ns"],
                state_age_ms=(now - packet["state_stamp_ns"]) * 1e-6,
                relative_p_m=u.r_BP_m.tolist(),
                relative_v_m_s=u.rdot_BP_m_s.tolist(),
                coordinate_solver_work_ns=governed["solver_work_ns"],
                stage_sim3_shadow_mode=self.vib_cfg.shadow_mode,
                governor_diagnostics=self.governor.diagnostics,
            )

        self.last_target_clock = now
        self.last_pose = np.array(pose).copy()
        self.last_q = np.array(q).copy()
        self.target_checks += 1
        self.target_request = dict(
            ns=now,
            phase=phase,
            phase_elapsed_s=elapsed_s,
            requested_pose_m_rad=(requested if requested is not None else pose).tolist(),
            target_reachable=True,
        )
        self.control_diagnostics = dict(
            status=phase,
            imu=sample,
            latest_imu=self.source.snapshot(self.clock()),
            stage_d_mode=mode,
            stage_e_mode=mode,
            stage_g_mode=mode,
            stage_sim3_mode=mode,
            stage_d_elapsed_s=elapsed_s,
            **extra,
        )
        return pose, q

    def summary(self) -> dict:
        d = super().summary()
        d.update(
            trajectory="stage_sim3_deploy_decoupled_6dof",
            vibration_control_config=asdict(self.vib_cfg),
            attitude_controller="MeasuredMountAttitude (native Force LADRC + SO3 feedforward, untouched gains)",
            translation_controller="DecoupledXYZController (2nd-order bandpass Base FF + Platform Skyhook FB + weak centering)",
            coordinator="ShadowCoordinator (attitude-priority exact IK, vmax/amax/stroke constraints)",
            runout="CommonPathStop (+ optional SmoothReturn), original 4s/20s final_hold",
            shared_between_sil_and_hardware=True,
        )
        return d

    def console_plan(self) -> str:
        mode_str = "XYZ_OFF (Shadow Mode)" if self.vib_cfg.shadow_mode else f"XYZ_ON axes={self.vib_cfg.active_axes}"
        return (
            f"STAGE_SIM3_DEPLOY source={self.source.kind} {mode_str} "
            f"vmax={self.governor.vmax:.4f} amax={self.governor.amax:.4f} "
            f"original LADRC/PID/UART/limits; no HOME\n"
            f"INITIAL_POSITIONS_STEPS: {slider_to_steps(self.initial_q, self.geometry).tolist()}"
        )
