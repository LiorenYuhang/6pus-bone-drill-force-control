"""CCSV-Online-2.1 A07.2 with source-driven emission and causal velocity confidence."""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass, replace
import math
from numbers import Integral, Real
import time
import numpy as np
from scipy.spatial.transform import Rotation

import bootstrap_v2
from ccsv_fusion import se3_synthesize_pose
from ccsv_verifier_v2 import CcsvConfigV2, ChannelCredibilityV2, HardenedClosedChainVerifier
from estimation import GeometryStream
from fast_line import FastCausalLine
from initialization import endpoint_from_mechanical
from model import State, inputs, mechanical, pose
from reuse import hat
from pus6_kinematics.kinematics_interface import KinematicsError
from reuse_c import extrinsics


def _integer(value, maximum=(1 << 63) - 1) -> int:
    """Validate before casting, preserving native integer timestamp precision."""
    if isinstance(value, (bool, np.bool_)):
        raise ValueError("boolean timestamp or sequence")
    if not isinstance(value, Integral):
        if not isinstance(value, Real) or not math.isfinite(value) or value % 1:
            raise ValueError("expected a finite integer")
    result = int(value)
    if not 0 <= result <= maximum:
        raise ValueError("integer outside supported range")
    return result


@dataclass
class _AnchorSnapV2:
    anchor_ns: int
    p0: np.ndarray
    R0: np.ndarray
    v0: np.ndarray
    nu0: np.ndarray
    q_hold: np.ndarray
    d_cv_rms_nom: float
    cred_at_anchor: ChannelCredibilityV2
    oldest_rx_ns: int | None = None
    cv_velocity_confidence: float = 0.0


class CcsvOnlineEstimatorV2:
    """Strictly causal, fault-resilient 200 Hz IMU + 50 Hz closed-chain estimator (v2)."""

    def __init__(
        self,
        calibration: dict,
        geometry_cfg: dict,
        cfg: CcsvConfigV2 | None = None,
        history_s: float = 0.10,
        imu_max_age_ms: float = 25.0,
        max_verify_gap_ms: float = 120.0,
        max_encoder_hold_ms: float = 150.0,
        nominal_horizon_s: float = 0.0165,
        emit_min_dt_ms: float = 0.0,
        verify_stride: int = 1,
    ) -> None:
        self.calib = calibration
        self.cal = extrinsics(calibration)
        self.geo = GeometryStream(geometry_cfg, window=history_s)
        self.geo.axes = [FastCausalLine(history_s) for _ in self.geo.axes]
        self.kin = self.geo.baseline.kin
        self.actuator = geometry_cfg["actuator"]
        self.cfg = cfg or CcsvConfigV2()
        self.verifier = HardenedClosedChainVerifier(self.cfg)
        self.imu_max_age_ns = int(round(imu_max_age_ms * 1e6))
        self.max_verify_gap_ns = int(round(max_verify_gap_ms * 1e6))
        self.max_encoder_hold_ns = int(round(max_encoder_hold_ms * 1e6))
        self.nominal_horizon_s = float(nominal_horizon_s)
        self.emit_min_dt_ns = int(round(emit_min_dt_ms * 1e6))
        self.verify_stride = max(1, int(verify_stride))

        self._imu_latest: dict[str, tuple[int, np.ndarray, np.ndarray] | None] = {"B": None, "P": None}
        self._imu_ring: deque[tuple[int, dict, int, int]] = deque(maxlen=512)
        self._anchor_ring: deque[_AnchorSnapV2] = deque(maxlen=48)
        self._origin_ns: int | None = None
        self._anchor: _AnchorSnapV2 | None = None
        self._live_cur_ns, self._last_emit_ns = 0, 0
        self._last_joint_ns, self._last_verified_anchor_ns = -1, -1
        self._event_ns = -1
        self._last_joint_rx: np.ndarray | None = None
        self._last_uart_seq: int | None = None
        self._last_imu_source = {"B": -1, "P": -1}
        self._live_raw_until_ns = -1
        self._anchor_ik_failed = False
        self._live_rot_d: np.ndarray | None = None
        self._live_state: State | None = None
        self._live_raw: dict | None = None
        self._cred = ChannelCredibilityV2(0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, "warmup_gyro_prior")
        self._last_res_um, self._last_res_rms_um = [None] * 6, None
        self._joint_seq, self.output_seq = 0, 0
        self.stats = dict(
            imu_b_in=0, imu_p_in=0, joint_in=0, imu_nonfinite=0, imu_ooo_or_dup=0,
            imu_source_age_rejected=0, joint_expired=0, geometry_failures=0,
            joint_ooo_or_dup=0, joint_nonfinite=0, partial_axis_faults=0, ik_fallbacks=0,
            verified_batches=0, verified_axes=0, imu_degraded_ticks=0, encoder_stale_ticks=0,
            outputs_emitted=0, hardware_write_count=0,
        )

    def _safe_ik(self, p: np.ndarray, R: np.ndarray) -> np.ndarray | None:
        try:
            if np.isfinite(p).all() and np.isfinite(R).all():
                q = np.asarray(self.kin.inverse_kinematics(np.r_[p, Rotation.from_matrix(R).as_euler("xyz")]), dtype=float)
                if q.shape == (6,) and np.isfinite(q).all():
                    return q
        except (KinematicsError, ValueError, ArithmeticError, np.linalg.LinAlgError):
            pass
        self.stats["ik_fallbacks"] += 1
        return None

    def _sensor_health(self, now_ns: int) -> tuple[dict | None, float, str, bool, bool]:
        b, p = self._imu_latest["B"], self._imu_latest["P"]
        b_ok = b is not None and 0 <= now_ns - b[0] <= self.imu_max_age_ns
        p_ok = p is not None and 0 <= now_ns - p[0] <= self.imu_max_age_ns
        if b_ok and p_ok:
            age_ms = max(now_ns - b[0], now_ns - p[0]) * 1e-6
            return dict(gB=b[1], aB=b[2], gP=p[1], aP=p[2]), age_ms, "dual_imu_ok", True, True
        if b_ok and not p_ok:
            return None, (now_ns - b[0]) * 1e-6, "base_imu_only", True, False
        if p_ok and not b_ok:
            return None, (now_ns - p[0]) * 1e-6, "platform_imu_only", False, True
        return None, float("inf"), "no_imu", False, False

    def _encoder_age(self, now_ns: int) -> int:
        an = self._anchor
        source_ns = an.anchor_ns if an.oldest_rx_ns is None else an.oldest_rx_ns
        return now_ns - source_ns

    def _reset_live_from_anchor(self, snap: _AnchorSnapV2) -> None:
        self._reset_live(snap.anchor_ns, self._sensor_health(snap.anchor_ns)[0])

    def _reset_live(self, now_ns: int, raw: dict | None) -> None:
        an = self._anchor
        self._live_cur_ns = now_ns
        self._live_state = self._live_rot_d = None
        if raw is not None:
            # After an IMU gap, seed at current availability from the encoder CV
            # prior. Never integrate the missing interval with the recovered IMU.
            el = (now_ns - an.anchor_ns) * 1e-9
            p = an.p0 + el * an.v0
            R = Rotation.from_rotvec(el * an.nu0).as_matrix() @ an.R0
            self._live_state = endpoint_from_mechanical(p, R, an.v0, raw, self.calib)
            self._live_rot_d = R
        self._remember_live_input(raw)

    def _remember_live_input(self, raw: dict | None) -> None:
        self._live_raw = raw
        self._live_raw_until_ns = (
            min(self._imu_latest[side][0] for side in ("B", "P")) + self.imu_max_age_ns
            if raw is not None else -1
        )

    def _step_live(self, stop_ns: int, new_raw: dict | None) -> None:
        if self._encoder_age(stop_ns) > self.max_encoder_hold_ns or self._anchor_ik_failed:
            new_raw = None
        if (new_raw is None or self._live_state is None or
                self._live_raw is None or stop_ns > self._live_raw_until_ns):
            self._reset_live(stop_ns, new_raw)
            return
        dt = (stop_ns - self._live_cur_ns) * 1e-9
        if dt > 0:
            self._live_rot_d = self._propagate(self._live_state, self._live_rot_d, self._live_raw, dt)
        self._live_cur_ns = stop_ns
        self._remember_live_input(new_raw)

    def _cv_weight(self, anchor: _AnchorSnapV2, displacement_rms_m: float) -> float:
        signal = displacement_rms_m ** 2
        noise = (self.cfg.cv_snr_k * self.cfg.quant_std_m) ** 2
        return max(anchor.cv_velocity_confidence, signal / (signal + noise))

    def _velocity_confidence(self, rates_m_s: np.ndarray) -> float:
        # The trailing fit already incorporates the quantization floor and Huber
        # weights. A well-observed slope stays useful at short evaluation horizons.
        variances = [axis.slope_variance for axis in self.geo.axes]
        if any(v is None or not math.isfinite(v) or v <= 0.0 for v in variances):
            return 0.0
        signal = float(np.mean(rates_m_s ** 2))
        noise = self.cfg.cv_snr_k ** 2 * float(np.mean(variances))
        return signal / (signal + noise)

    def _emit_state(self, now_ns: int, imu_age_ms: float, sensor_health: str) -> dict:
        t0 = time.perf_counter_ns()
        an = self._anchor
        el = (now_ns - an.anchor_ns) * 1e-9
        encoder_age_ns = self._encoder_age(now_ns)
        enc_stale = encoder_age_ns > self.max_encoder_hold_ns
        imu_bad = sensor_health != "dual_imu_ok" or self._live_raw is None or self._live_state is None or self._live_rot_d is None
        ik_failed = self._anchor_ik_failed
        c = self._cred
        q_ver = None

        if enc_stale:
            self.stats["encoder_stale_ticks"] += 1
        elif not ik_failed:
            p_cv = an.p0 + el * an.v0
            R_cv = Rotation.from_rotvec(el * an.nu0).as_matrix() @ an.R0
            q_cv = self._safe_ik(p_cv, R_cv)
            d_cv_rms = float(np.sqrt(np.mean((q_cv - an.q_hold) ** 2))) if q_cv is not None else 0.0
            w_cv = self._cv_weight(an, d_cv_rms)
            if imu_bad:
                self.stats["imu_degraded_ticks"] += 1
                mode = "degraded_encoder_cv" if w_cv >= 0.1 else "degraded_encoder_hold"
                cred = ChannelCredibilityV2(w_cv, 0.0, 0.0, c.f_cv, 0.0, 0.0, c.separability, c.eff_samples, mode, c.gram_cond, c.substep_blocked, c.verified_batches)
                p_acc, R_gyro, v_acc, nu_gyro = p_cv, R_cv, an.v0, an.nu0
            else:
                mode = c.mode
                if c.verified_batches >= self.cfg.min_batches and w_cv < 0.1 and c.w_trans < 0.1 and c.w_rot >= 0.2:
                    mode = "encoder_hold_gyro_ready"
                cred = ChannelCredibilityV2(w_cv, c.w_rot, c.w_trans, c.f_cv, c.f_rot, c.f_trans_orth, c.separability, c.eff_samples, mode, c.gram_cond, c.substep_blocked, c.verified_batches)
                p_acc, _ = pose(self._live_state, self.cal)
                _, _, v_acc, nu_gyro, _ = mechanical(self._live_state, self.cal, self._live_raw)
                R_gyro = self._live_rot_d
            p_ver, R_ver = se3_synthesize_pose(an.p0, an.R0, p_cv, R_cv, R_gyro, p_acc, cred)
            q_ver = self._safe_ik(p_ver, R_ver) if q_cv is not None else None
            nu_ver = cred.w_rot * nu_gyro + (1.0 - cred.w_rot) * cred.w_cv * an.nu0
            v_ver = cred.w_cv * an.v0 + cred.w_trans * (v_acc - an.v0)
            ik_failed = q_ver is None or not (np.isfinite(nu_ver).all() and np.isfinite(v_ver).all())
        if enc_stale or ik_failed:
            mode = "degraded_ik_failure" if ik_failed else "degraded_encoder_stale"
            cred = replace(c, w_cv=0.0, w_rot=0.0, w_trans=0.0, mode=mode)
            p_ver, R_ver, q_ver = an.p0, an.R0, an.q_hold
            v_ver, nu_ver = np.zeros(3), np.zeros(3)
        rpy_ver = Rotation.from_matrix(R_ver).as_euler("xyz")
        self.output_seq += 1
        self.stats["outputs_emitted"] += 1
        return dict(
            sequence=self.output_seq, stamp_ns=int(now_ns), anchor_ns=int(an.anchor_ns),
            p_BP_m=p_ver.tolist(), dp_short_m=(p_ver - an.p0).tolist(),
            quat_BP_xyzw=Rotation.from_matrix(R_ver).as_quat().tolist(), rpy_BP_rad=rpy_ver.tolist(),
            v_BP_m_s=v_ver.tolist(), nu_BP_rad_s=nu_ver.tolist(), q_pred_m=q_ver.tolist(),
            w_cv=cred.w_cv, w_rot=cred.w_rot, w_trans=cred.w_trans,
            f_cv=cred.f_cv, f_rot=cred.f_rot, f_trans_orth=cred.f_trans_orth,
            separability=cred.separability, gram_cond=cred.gram_cond if math.isfinite(cred.gram_cond) else None,
            substep_blocked=cred.substep_blocked,
            verified_batches=cred.verified_batches, mode=cred.mode, sensor_health=sensor_health,
            last_closed_chain_res_um=list(self._last_res_um), last_closed_chain_rms_um=self._last_res_rms_um,
            imu_age_ms=float(imu_age_ms) if math.isfinite(imu_age_ms) else -1.0,
            encoder_age_ms=encoder_age_ns * 1e-6, imu_stale=sensor_health != "dual_imu_ok",
            encoder_stale=enc_stale, ik_valid=not ik_failed,
            state_valid=not (imu_bad or enc_stale or ik_failed),
            compute_ns=int(time.perf_counter_ns() - t0), hardware_write_count=0,
        )

    def on_imu(self, side: str, stamp_ns: int, gyro, accel, *,
               available_ns: int | None = None, source_id_ns: int | None = None) -> dict | None:
        """Accept a sample using separate monotonic source and availability times."""
        try:
            stamp_ns = _integer(stamp_ns)
            source_id = stamp_ns if source_id_ns is None else _integer(source_id_ns)
            now_ns = stamp_ns if available_ns is None else _integer(available_ns)
            g, a = np.array(gyro, dtype=float), np.array(accel, dtype=float)
        except (TypeError, ValueError, OverflowError):
            self.stats["imu_nonfinite"] += 1
            return None
        if side not in ("B", "P") or g.shape != (3,) or a.shape != (3,) or not (np.isfinite(g).all() and np.isfinite(a).all()):
            self.stats["imu_nonfinite"] += 1
            return None
        if source_id <= self._last_imu_source[side] or now_ns < self._event_ns:
            self.stats["imu_ooo_or_dup"] += 1
            return None
        # The archived four-argument replay interface has no arrival clock. A
        # large jump needs either a watchdog tick or an explicit arrival time.
        unobserved_jump = (available_ns is None and self._event_ns >= 0 and
                           now_ns - self._event_ns > 2 * self.max_encoder_hold_ns)
        if unobserved_jump or not 0 <= now_ns - stamp_ns <= self.imu_max_age_ns:
            self.stats["imu_source_age_rejected"] += 1
            return None
        self._imu_latest[side] = (stamp_ns, g, a)
        self._last_imu_source[side] = source_id
        self._event_ns = now_ns
        self.stats["imu_b_in" if side == "B" else "imu_p_in"] += 1
        raw, imu_age_ms, s_health, b_ok, _ = self._sensor_health(now_ns)
        if raw is not None:
            b_ns, p_ns = self._imu_latest["B"][0], self._imu_latest["P"][0]
            if self._imu_ring and self._imu_ring[-1][0] == now_ns:
                self._imu_ring[-1] = (now_ns, raw, b_ns, p_ns)
            else:
                self._imu_ring.append((now_ns, raw, b_ns, p_ns))
        if self._anchor is None:
            return None
        self._step_live(now_ns, raw)
        trigger = (side == "B") or (not b_ok)
        if trigger and now_ns - self._last_emit_ns >= max(1, self.emit_min_dt_ns):
            self._last_emit_ns = now_ns
            return self._emit_state(now_ns, imu_age_ms, s_health)
        return None

    def on_watchdog_tick(self, now_ns: int) -> dict | None:
        """Emit degraded encoder-constrained state if both IMUs disconnect."""
        now_ns = _integer(now_ns)
        if now_ns < self._event_ns:
            return None
        self._event_ns = now_ns
        if self._anchor is None:
            return None
        _, imu_age_ms, s_health, _, _ = self._sensor_health(now_ns)
        if s_health != "dual_imu_ok":
            self._reset_live(now_ns, None)
        elif self._encoder_age(now_ns) <= self.max_encoder_hold_ns:
            return None
        if now_ns - self._last_emit_ns < max(1, self.imu_max_age_ns):
            return None
        self._last_emit_ns = now_ns
        return self._emit_state(now_ns, imu_age_ms, s_health)

    def _imu_at_from_ring(self, ring: list, idx: int, t_ns: int) -> dict | None:
        if idx < 0 or idx >= len(ring):
            return None
        available_ns, raw, b_ns, p_ns = ring[idx]
        if available_ns > t_ns or not (0 <= t_ns - b_ns <= self.imu_max_age_ns and 0 <= t_ns - p_ns <= self.imu_max_age_ns):
            return None
        return raw

    def _propagate(self, state: State, rot_d: np.ndarray, raw: dict, dt: float) -> np.ndarray:
        # Same midpoint update. Share the full-step SO(3) increments between
        # endpoint and gyro rotations, and evaluate each cross product via hat(b).
        b, p, fb, fp = inputs(state, self.cal, raw)
        bx = hat(b)
        half = 0.5 * dt
        b_mid, p_mid, b_step, p_step = Rotation.from_rotvec(
            np.array([-half * b, half * p, -dt * b, dt * p])
        ).as_matrix()
        dm = state.d + half * (state.w - bx @ state.d)
        wm = state.w + half * (state.R @ fp - fb - bx @ state.w)
        midpoint_rotation = b_mid @ state.R @ p_mid
        state.d += dt * (wm - bx @ dm)
        state.w += dt * (midpoint_rotation @ fp - fb - bx @ wm)
        state.R = b_step @ state.R @ p_step
        return b_step @ rot_d @ p_step

    def _verify_interval(self, prev: _AnchorSnapV2, ready_ns: int, rx_ns: np.ndarray, q_meas: np.ndarray) -> dict | None:
        ring = list(self._imu_ring)
        if not ring:
            return None
        stamps = [r[0] for r in ring]
        t0 = prev.anchor_ns
        em = int(np.searchsorted(stamps, t0, side="right") - 1)
        start_raw = self._imu_at_from_ring(ring, em, t0)
        if start_raw is None:
            return None
        state = endpoint_from_mechanical(prev.p0, prev.R0, prev.v0, start_raw, self.calib)
        rot_d, cur = prev.R0.copy(), t0
        # Group target axes by unique timestamp (real hardware sends 2 bursts -> 3x fewer IK calls!)
        by_ts: dict[int, list[int]] = {}
        for ax in range(6):
            ts = int(rx_ns[ax])
            if t0 < ts <= min(ready_ns, t0 + self.max_verify_gap_ns):
                by_ts.setdefault(ts, []).append(ax)
        if not by_ts:
            return None
        w_cv_anchor = self._cv_weight(prev, prev.d_cv_rms_nom)
        c0 = prev.cred_at_anchor
        cred_used = ChannelCredibilityV2(w_cv_anchor, c0.w_rot, c0.w_trans, c0.f_cv, c0.f_rot, c0.f_trans_orth, c0.separability, c0.eff_samples, c0.mode)
        res_um, scored = [None] * 6, []
        for ts in sorted(by_ts):
            # Advance shared state only at IMU availability boundaries. Target
            # axis timestamps are queries, never integration breakpoints.
            while em + 1 < len(stamps) and stamps[em + 1] <= ts:
                stop = stamps[em + 1]
                raw = self._imu_at_from_ring(ring, em, stop)
                if raw is None:
                    break
                rot_d = self._propagate(state, rot_d, raw, (stop - cur) * 1e-9)
                cur = stop
                em += 1
            if em + 1 < len(stamps) and stamps[em + 1] <= ts:
                break
            raw = self._imu_at_from_ring(ring, em, ts)
            if raw is None:
                break
            query_state, query_rot = state, rot_d
            if ts > cur:
                query_state = state.copy()
                query_rot = self._propagate(query_state, rot_d, raw, (ts - cur) * 1e-9)
            el = (ts - t0) * 1e-9
            pcv = prev.p0 + el * prev.v0
            rcv = Rotation.from_rotvec(el * prev.nu0).as_matrix() @ prev.R0
            pacc, _ = pose(query_state, self.cal)
            qcv_all = self._safe_ik(pcv, rcv)
            qgy_all = self._safe_ik(pcv, query_rot)
            qin_all = self._safe_ik(pacc, query_rot)
            pv, rv = se3_synthesize_pose(prev.p0, prev.R0, pcv, rcv, query_rot, pacc, cred_used)
            qver_all = self._safe_ik(pv, rv)
            if any(q is None for q in (qcv_all, qgy_all, qin_all, qver_all)):
                continue
            for ax in by_ts[ts]:
                qm, qh, qcv, qgy, qin, qver = float(q_meas[ax]), float(prev.q_hold[ax]), float(qcv_all[ax]), float(qgy_all[ax]), float(qin_all[ax]), float(qver_all[ax])
                if not self.verifier.observe(ready_ns, qm, qh, qcv, qgy, qin, axis=ax):
                    continue
                res_um[ax] = (qm - qver) * 1e6
                scored.append(dict(anchor_ns=t0, target_rx_ns=ts, ready_ns=ready_ns, axis=ax, actual=qm, q_hold=qh, q_cv=qcv, q_gyro=qgy, q_iner=qin, q_ccsv=qver))
        if not scored:
            return None
        self._last_res_um = res_um
        self._last_res_rms_um = math.sqrt(sum(x * x for x in res_um if x is not None) / len(scored))
        self.stats["verified_batches"] += 1
        self.stats["verified_axes"] += len(scored)
        return dict(anchor_ns=t0, ready_ns=ready_ns, res_rms_um=self._last_res_rms_um, scored=scored)

    def on_joint_feedback(self, joint_event: dict) -> dict | None:
        try:
            ready_ns = _integer(joint_event["monotonic_ns"])
            raw = joint_event["raw"]
            steps = np.asarray(raw["raw_steps"], dtype=float)
            rx = np.asarray([_integer(t) for t in raw["per_axis_rx_done_monotonic_ns"]], dtype=np.int64)
            faults = [_integer(f) for f in raw.get("fault_codes", [0] * 6)]
            seq = raw.get("uart_cycle_sequence")
            if seq is not None:
                seq = _integer(seq, (1 << 64) - 1)
        except (KeyError, TypeError, ValueError, OverflowError):
            self.stats["joint_nonfinite"] += 1
            return None
        if rx.shape != (6,) or steps.shape != (6,) or not np.isfinite(steps).all() or np.any(rx <= 0) or np.any(rx > ready_ns):
            self.stats["joint_nonfinite"] += 1
            return None
        if len(faults) != 6 or any(int(f) != 0 for f in faults):
            self.stats["partial_axis_faults"] += 1
            return None
        if (ready_ns < self._event_ns or ready_ns <= self._last_joint_ns or
                (seq is not None and self._last_uart_seq is not None and seq <= self._last_uart_seq) or
                (self._last_joint_rx is not None and np.any(rx <= self._last_joint_rx))):
            self.stats["joint_ooo_or_dup"] += 1
            return None
        oldest_rx = int(np.min(rx))
        if ready_ns - oldest_rx > self.max_encoder_hold_ns:
            self.stats["joint_expired"] += 1
            return None
        # Admit the complete six-axis batch only after validating every source.
        self._event_ns = self._last_joint_ns = ready_ns
        self._last_joint_rx = rx
        if seq is not None:
            self._last_uart_seq = seq
        self.stats["joint_in"] += 1
        if self._origin_ns is None:
            self._origin_ns = ready_ns

        event = dict(monotonic_ns=ready_ns, raw=dict(
            raw_steps=steps, per_axis_rx_done_monotonic_ns=rx, fault_codes=faults))
        try:
            anchor = self.geo.ingest(event, self._origin_ns)
        except (KinematicsError, ValueError, ArithmeticError, np.linalg.LinAlgError):
            self.stats["geometry_failures"] += 1
            return None
        if anchor is None:
            return None
        p0, R0 = np.asarray(anchor["p"], dtype=float), np.asarray(anchor["R"], dtype=float)
        v0, nu0 = np.asarray(anchor["v"], dtype=float), np.asarray(anchor["omega"], dtype=float)
        if not all(np.isfinite(x).all() for x in (p0, R0, v0, nu0)):
            self.stats["geometry_failures"] += 1
            return None
        q_hold = self._safe_ik(p0, R0)
        p_nom = p0 + self.nominal_horizon_s * v0
        R_nom = Rotation.from_rotvec(self.nominal_horizon_s * nu0).as_matrix() @ R0
        q_nom = self._safe_ik(p_nom, R_nom) if q_hold is not None else None
        self._anchor_ik_failed = q_hold is None or q_nom is None
        if self._anchor_ik_failed:
            return None

        verify_info = None
        if self._anchor_ring:
            q_meas = (
                np.asarray(self.actuator["operating_home_stroke_m"], dtype=float)
                + (steps - np.asarray(self.actuator["operating_home_raw_steps"], dtype=float)) * float(self.actuator["meters_per_step"])
            )
            prev = next((a for a in reversed(self._anchor_ring) if a.anchor_ns < oldest_rx and a.anchor_ns > self._last_verified_anchor_ns), None)
            if prev is not None:
                verify_info = self._verify_interval(prev, ready_ns, rx, q_meas)
                if verify_info is not None:
                    self._last_verified_anchor_ns = prev.anchor_ns

        d_cv_rms_nom = float(np.sqrt(np.mean((q_nom - q_hold) ** 2)))
        self._cred = self.verifier.verify_at(ready_ns, cur_d_cv_rms=d_cv_rms_nom)
        snap = _AnchorSnapV2(ready_ns, p0, R0, v0, nu0, q_hold, d_cv_rms_nom, self._cred, oldest_rx,
                             self._velocity_confidence(anchor["qd"]))
        self._anchor = snap
        if self._joint_seq % self.verify_stride == 0:
            self._anchor_ring.append(snap)
        self._reset_live_from_anchor(snap)
        self._joint_seq += 1
        return verify_info

    def health_snapshot(self) -> dict:
        return dict(
            stats=dict(self.stats),
            verifier_rejected=dict(self.verifier.rejected),
            ring_sizes=dict(imu_ring=len(self._imu_ring), anchor_ring=len(self._anchor_ring), verifier_buf=len(self.verifier._buf)),
            credibility=self._cred.__dict__,
            last_closed_chain_rms_um=self._last_res_rms_um,
            hardware_write_count=0,
        )
