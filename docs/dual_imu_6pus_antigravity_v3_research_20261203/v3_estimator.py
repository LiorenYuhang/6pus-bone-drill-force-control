"""V3 Adaptive Dual-IMU + 6PUS Closed-Chain State Estimator.

Implements:
1. Dual-IMU SO(3) midpoint gyro propagation (proven baseline).
2. Causal online residual accel bias estimator (active during quiet/low-motion windows).
3. Base-motion-adaptive acceleration fusion:
   - Stationary base (alpha_B -> 0): Platform Acc + online-calibrated static gravity prior.
   - Moving base (alpha_B -> 1): Dual-IMU differential specific force (R * f_P - f_B).
4. Causal IMU-to-IMU / IMU-to-encoder time-sync & delay compensation.
5. 6PUS closed-chain anchor + HardenedClosedChainVerifier (with ON/OFF ablation switches).
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
import sys
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import v3_common  # noqa: E402
from ccsv_fusion import se3_synthesize_pose  # noqa: E402
from ccsv_verifier_v2 import CcsvConfigV2, ChannelCredibilityV2, HardenedClosedChainVerifier  # noqa: E402
from estimation import GeometryStream  # noqa: E402
from fast_line import FastCausalLine  # noqa: E402
from initialization import endpoint_from_mechanical  # noqa: E402
from model import State, inputs, mechanical, pose  # noqa: E402
from pus6_kinematics.kinematics_interface import KinematicsError  # noqa: E402
from reuse import hat  # noqa: E402
from reuse_c import extrinsics  # noqa: E402


@dataclass
class V3Config:
    accel_mode: str = "adaptive"  # gyro_only | base_acc | platform_acc | dual_acc | adaptive
    use_online_bias: bool = True
    use_time_sync: bool = True
    use_closed_chain: bool = True
    use_ccsv_gate: bool = True
    # Online causal bias estimator parameters (fixed from physics, not tuned per-session)
    quiet_gyro_thresh_rad_s: float = 0.035
    bias_ema_alpha: float = 0.015  # ~0.33s time constant at 200 Hz during quiet
    # Base motion adaptive gating parameters (triggered by base linear accel innovation m/s^2)
    base_motion_low: float = 0.35    # m/s^2
    base_motion_high: float = 0.80   # m/s^2
    base_acc_weight_scale: float = 1.0
    # Causal time-sync compensation (fitted on held-out A08.5 only when enabled)
    imu_to_fk_lead_s: float = 0.0


class V3AdaptiveEstimator:
    """Strictly causal V3 estimator with modular ablation flags."""

    def __init__(self, calibration: dict, geometry_cfg: dict, v3_cfg: V3Config | None = None) -> None:
        self.calib = calibration
        self.cal = extrinsics(calibration)
        self.v3 = v3_cfg or V3Config()
        self.geo = GeometryStream(geometry_cfg, window=0.10)
        self.geo.axes = [FastCausalLine(0.10) for _ in self.geo.axes]
        self.kin = self.geo.baseline.kin
        self.actuator = geometry_cfg["actuator"]
        self.ccsv_cfg = CcsvConfigV2()
        self.verifier = HardenedClosedChainVerifier(self.ccsv_cfg)

        self.imu_max_age_ns = 25_000_000
        self.max_verify_gap_ns = 120_000_000
        self.max_encoder_hold_ns = 150_000_000
        self.nominal_horizon_s = 0.0165
        self.emit_min_dt_ns = 2_500_000

        self._imu_latest: dict[str, tuple[int, int, np.ndarray, np.ndarray] | None] = {"B": None, "P": None}
        self._imu_hist: dict[str, deque[tuple[int, np.ndarray, np.ndarray]]] = {"B": deque(maxlen=32), "P": deque(maxlen=32)}
        self._imu_ring: deque[tuple[int, dict, int, int]] = deque(maxlen=512)
        self._anchor_ring: deque = deque(maxlen=48)
        self._origin_ns: int | None = None
        self._anchor = None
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
        self._joint_seq, self.output_seq = 0, 0

        # Online causal bias & base motion states
        self._quiet_g_B: np.ndarray | None = None
        self._res_ba_B = np.zeros(3, dtype=float)
        self._res_ba_P = np.zeros(3, dtype=float)
        self._base_win: deque[tuple[np.ndarray, np.ndarray]] = deque(maxlen=40)  # 200 ms at 200 Hz
        self._alpha_B: float = 0.0
        self._last_R_est: np.ndarray = np.eye(3)

        # Open-loop state (when use_closed_chain=False)
        self._open_state: State | None = None
        self._open_rot_d: np.ndarray | None = None
        self._open_last_ns: int = -1

    def _safe_ik(self, p: np.ndarray, R: np.ndarray) -> np.ndarray | None:
        try:
            if np.isfinite(p).all() and np.isfinite(R).all():
                q = np.asarray(self.kin.inverse_kinematics(np.r_[p, Rotation.from_matrix(R).as_euler("xyz")]), dtype=float)
                if q.shape == (6,) and np.isfinite(q).all():
                    return q
        except (KinematicsError, ValueError, ArithmeticError, np.linalg.LinAlgError):
            pass
        return None

    def _interp_imu(self, side: str, target_src_ns: int) -> tuple[np.ndarray, np.ndarray] | None:
        """Causal linear interpolation / ZOH of IMU history at target_src_ns."""
        hist = self._imu_hist[side]
        if not hist:
            return None
        if not self.v3.use_time_sync or len(hist) < 2:
            return hist[-1][1], hist[-1][2]
        # Find bracketing samples in source_ns
        if target_src_ns >= hist[-1][0]:
            return hist[-1][1], hist[-1][2]
        for i in range(len(hist) - 1, 0, -1):
            t1, g1, a1 = hist[i - 1]
            t2, g2, a2 = hist[i]
            if t1 <= target_src_ns <= t2 and t2 > t1:
                u = (target_src_ns - t1) / (t2 - t1)
                return (1.0 - u) * g1 + u * g2, (1.0 - u) * a1 + u * a2
        return hist[-1][1], hist[-1][2]

    def _update_online_bias_and_base_motion(self, gB_raw: np.ndarray, aB_raw: np.ndarray, gP_raw: np.ndarray, aP_raw: np.ndarray) -> None:
        C_B = self.cal.C_B_IB
        C_P = self.cal.C_P_IP
        bgB = np.asarray(self.calib["biases"]["gyro_bias_B"], float)
        bgP = np.asarray(self.calib["biases"]["gyro_bias_P"], float)
        baB_nom = np.asarray(self.calib["biases"]["accel_bias_B"], float)
        baP_nom = np.asarray(self.calib["biases"]["accel_bias_P"], float)

        wB = C_B @ (gB_raw - bgB)
        wP = C_P @ (gP_raw - bgP)
        fB = C_B @ (aB_raw - baB_nom)
        fP = C_P @ (aP_raw - baP_nom)

        if self._quiet_g_B is None:
            self._quiet_g_B = fB.copy()

        # Quiet detection: both gyros below threshold
        if np.linalg.norm(wB) < self.v3.quiet_gyro_thresh_rad_s and np.linalg.norm(wP) < self.v3.quiet_gyro_thresh_rad_s:
            alpha = self.v3.bias_ema_alpha
            self._quiet_g_B = (1.0 - alpha) * self._quiet_g_B + alpha * fB
            if self.v3.use_online_bias:
                # Residual specific force difference in B frame: R * fP_corr - fB_corr -> 0
                fP_in_B = self._last_R_est @ fP
                diff_B = fP_in_B - fB
                # Attribute differential bias symmetrically or to platform relative to base gravity
                # Also clamp residual bias to +/- 0.15 m/s^2 for safety
                self._res_ba_P = np.clip(
                    (1.0 - alpha) * self._res_ba_P + alpha * (C_P.T @ (self._last_R_est.T @ diff_B)),
                    -0.15, 0.15,
                )

        # Rotation-invariant base linear acceleration residual: | ||fB|| - ||gB_quiet|| |
        df_norm = abs(float(np.linalg.norm(fB)) - float(np.linalg.norm(self._quiet_g_B)))
        self._base_win.append((wB, df_norm))
        if len(self._base_win) >= 5:
            a_rms = math.sqrt(float(np.mean([d * d for _, d in self._base_win])))
            score = self.v3.base_acc_weight_scale * a_rms
            self._alpha_B = float(np.clip(
                (score - self.v3.base_motion_low) / max(self.v3.base_motion_high - self.v3.base_motion_low, 1e-6),
                0.0, 1.0,
            ))

    def _effective_raw(self, raw: dict, R_cur: np.ndarray) -> dict:
        """Apply online bias compensation and base-motion-adaptive acceleration synthesis."""
        C_B = self.cal.C_B_IB
        C_P = self.cal.C_P_IP
        baB_nom = np.asarray(self.calib["biases"]["accel_bias_B"], float)
        baP_nom = np.asarray(self.calib["biases"]["accel_bias_P"], float)

        aB_out = raw["aB"].copy()
        aP_out = raw["aP"].copy()
        if self.v3.use_online_bias:
            aP_out = aP_out - self._res_ba_P

        g_B_ref = self._quiet_g_B if self._quiet_g_B is not None else np.array([0.0, 0.0, 9.80665])

        mode = self.v3.accel_mode
        if mode == "gyro_only":
            aB_out = baB_nom + C_B.T @ g_B_ref
            aP_out = baP_nom + C_P.T @ (R_cur.T @ g_B_ref)
        elif mode == "base_acc":
            aP_out = baP_nom + C_P.T @ (R_cur.T @ g_B_ref)
        elif mode == "platform_acc":
            aB_out = baB_nom + C_B.T @ g_B_ref
        elif mode == "adaptive":
            # Blend fB between static gravity (alpha_B=0) and measured fB (alpha_B=1)
            aB_static = baB_nom + C_B.T @ g_B_ref
            aB_out = self._alpha_B * aB_out + (1.0 - self._alpha_B) * aB_static
        # dual_acc uses both measured aB_out and aP_out
        return dict(gB=raw["gB"], aB=aB_out, gP=raw["gP"], aP=aP_out)

    def _propagate(self, state: State, rot_d: np.ndarray, raw: dict, dt: float) -> np.ndarray:
        eff = self._effective_raw(raw, state.R)
        b, p, fb, fp = inputs(state, self.cal, eff)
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
        self._last_R_est = state.R
        return b_step @ rot_d @ p_step

    def _sensor_health(self, now_ns: int) -> tuple[dict | None, float, str]:
        b, p = self._imu_latest["B"], self._imu_latest["P"]
        b_ok = b is not None and 0 <= now_ns - b[0] <= self.imu_max_age_ns
        p_ok = p is not None and 0 <= now_ns - p[0] <= self.imu_max_age_ns
        if b_ok and p_ok:
            age_ms = max(now_ns - b[0], now_ns - p[0]) * 1e-6
            if self.v3.use_time_sync:
                # Align P to B's source timestamp causally
                gp_al, ap_al = self._interp_imu("P", b[1])
                return dict(gB=b[2], aB=b[3], gP=gp_al, aP=ap_al), age_ms, "dual_imu_ok"
            return dict(gB=b[2], aB=b[3], gP=p[2], aP=p[3]), age_ms, "dual_imu_ok"
        return None, float("inf"), "degraded"

    def _reset_live(self, now_ns: int, raw: dict | None) -> None:
        an = self._anchor
        self._live_cur_ns = now_ns
        self._live_state = self._live_rot_d = None
        if raw is not None and an is not None:
            el = (now_ns - an["anchor_ns"]) * 1e-9 + (self.v3.imu_to_fk_lead_s if self.v3.use_time_sync else 0.0)
            p = an["p0"] + el * an["v0"]
            R = Rotation.from_rotvec(el * an["nu0"]).as_matrix() @ an["R0"]
            self._live_state = endpoint_from_mechanical(p, R, an["v0"], raw, self.calib)
            self._live_rot_d = R
        self._live_raw = raw
        self._live_raw_until_ns = (
            min(self._imu_latest[s][0] for s in ("B", "P")) + self.imu_max_age_ns
            if raw is not None else -1
        )

    def _step_live(self, stop_ns: int, new_raw: dict | None) -> None:
        if self._anchor is None or (stop_ns - self._anchor["oldest_rx_ns"]) > self.max_encoder_hold_ns or self._anchor_ik_failed:
            new_raw = None
        if new_raw is None or self._live_state is None or self._live_raw is None or stop_ns > self._live_raw_until_ns:
            self._reset_live(stop_ns, new_raw)
            return
        dt = (stop_ns - self._live_cur_ns) * 1e-9
        if dt > 0:
            self._live_rot_d = self._propagate(self._live_state, self._live_rot_d, self._live_raw, dt)
        self._live_cur_ns = stop_ns
        self._live_raw = new_raw
        self._live_raw_until_ns = min(self._imu_latest[s][0] for s in ("B", "P")) + self.imu_max_age_ns

    def _emit_state(self, now_ns: int, raw: dict | None) -> dict | None:
        if not self.v3.use_closed_chain:
            if self._open_state is None or self._open_rot_d is None:
                return None
            p_op, R_op = pose(self._open_state, self.cal)
            q_op = self._safe_ik(p_op, R_op)
            if q_op is None:
                return None
            self.output_seq += 1
            return dict(sequence=self.output_seq, stamp_ns=int(now_ns), q_pred_m=q_op.tolist(), alpha_B=self._alpha_B)

        an = self._anchor
        if an is None or self._anchor_ik_failed or raw is None or self._live_state is None or self._live_rot_d is None:
            return None
        el = (now_ns - an["anchor_ns"]) * 1e-9 + (self.v3.imu_to_fk_lead_s if self.v3.use_time_sync else 0.0)
        p_cv = an["p0"] + el * an["v0"]
        R_cv = Rotation.from_rotvec(el * an["nu0"]).as_matrix() @ an["R0"]
        q_cv = self._safe_ik(p_cv, R_cv)
        if q_cv is None:
            return None
        d_cv_rms = float(np.sqrt(np.mean((q_cv - an["q_hold"]) ** 2)))
        s2 = d_cv_rms ** 2
        w_cv = max(an["vel_conf"], s2 / (s2 + (self.ccsv_cfg.cv_snr_k * self.ccsv_cfg.quant_std_m) ** 2))

        p_acc, _ = pose(self._live_state, self.cal)
        R_gyro = self._live_rot_d

        if self.v3.accel_mode == "gyro_only":
            cred = ChannelCredibilityV2(w_cv, 1.0, 0.0, 0, 0, 0, 1.0, 0, "gyro_only")
        elif not self.v3.use_ccsv_gate:
            cred = ChannelCredibilityV2(1.0, 1.0, 1.0, 0, 0, 0, 1.0, 0, "ungated")
        else:
            c = self._cred
            cred = ChannelCredibilityV2(w_cv, c.w_rot, c.w_trans, c.f_cv, c.f_rot, c.f_trans_orth, c.separability, c.eff_samples, c.mode)

        p_ver, R_ver = se3_synthesize_pose(an["p0"], an["R0"], p_cv, R_cv, R_gyro, p_acc, cred)
        q_ver = self._safe_ik(p_ver, R_ver)
        if q_ver is None:
            return None
        self.output_seq += 1
        return dict(
            sequence=self.output_seq,
            stamp_ns=int(now_ns),
            q_pred_m=q_ver.tolist(),
            w_cv=cred.w_cv,
            w_rot=cred.w_rot,
            w_trans=cred.w_trans,
            alpha_B=self._alpha_B,
            res_ba_P_norm=float(np.linalg.norm(self._res_ba_P)),
        )

    def on_imu(self, side: str, stamp_ns: int, gyro, accel, *, available_ns: int, source_id_ns: int) -> dict | None:
        g, a = np.asarray(gyro, float), np.asarray(accel, float)
        if source_id_ns <= self._last_imu_source[side] or available_ns < self._event_ns:
            return None
        if not (0 <= available_ns - stamp_ns <= self.imu_max_age_ns):
            return None
        self._imu_latest[side] = (available_ns, stamp_ns, g, a)
        self._imu_hist[side].append((stamp_ns, g, a))
        self._last_imu_source[side] = source_id_ns
        self._event_ns = available_ns

        raw, _, s_health = self._sensor_health(available_ns)
        if raw is not None:
            self._update_online_bias_and_base_motion(raw["gB"], raw["aB"], raw["gP"], raw["aP"])
            b_ns, p_ns = self._imu_latest["B"][0], self._imu_latest["P"][0]
            if self._imu_ring and self._imu_ring[-1][0] == available_ns:
                self._imu_ring[-1] = (available_ns, raw, b_ns, p_ns)
            else:
                self._imu_ring.append((available_ns, raw, b_ns, p_ns))

            # Propagate open-loop branch if closed-chain OFF
            if not self.v3.use_closed_chain and self._open_state is not None:
                dt_op = (available_ns - self._open_last_ns) * 1e-9
                if 0 < dt_op <= 0.025:
                    self._open_rot_d = self._propagate(self._open_state, self._open_rot_d, raw, dt_op)
                self._open_last_ns = available_ns

        if self._anchor is not None and self.v3.use_closed_chain:
            self._step_live(available_ns, raw)

        if side == "B" and available_ns - self._last_emit_ns >= self.emit_min_dt_ns:
            self._last_emit_ns = available_ns
            return self._emit_state(available_ns, raw)
        return None

    def _verify_interval(self, prev: dict, ready_ns: int, rx_ns: np.ndarray, q_meas: np.ndarray) -> None:
        ring = list(self._imu_ring)
        if not ring:
            return
        stamps = [r[0] for r in ring]
        t0 = prev["anchor_ns"]
        em = int(np.searchsorted(stamps, t0, side="right") - 1)
        if em < 0:
            return
        raw0 = ring[em][1]
        state = endpoint_from_mechanical(prev["p0"], prev["R0"], prev["v0"], raw0, self.calib)
        rot_d, cur = prev["R0"].copy(), t0

        by_ts: dict[int, list[int]] = {}
        for ax in range(6):
            ts = int(rx_ns[ax])
            if t0 < ts <= min(ready_ns, t0 + self.max_verify_gap_ns):
                by_ts.setdefault(ts, []).append(ax)
        if not by_ts:
            return

        for ts in sorted(by_ts):
            while em + 1 < len(stamps) and stamps[em + 1] <= ts:
                stop = stamps[em + 1]
                rot_d = self._propagate(state, rot_d, ring[em][1], (stop - cur) * 1e-9)
                cur = stop
                em += 1
            query_state, query_rot = state, rot_d
            if ts > cur:
                query_state = state.copy()
                query_rot = self._propagate(query_state, rot_d, ring[em][1], (ts - cur) * 1e-9)
            el = (ts - t0) * 1e-9
            pcv = prev["p0"] + el * prev["v0"]
            rcv = Rotation.from_rotvec(el * prev["nu0"]).as_matrix() @ prev["R0"]
            pacc, _ = pose(query_state, self.cal)
            qcv_all = self._safe_ik(pcv, rcv)
            qgy_all = self._safe_ik(pcv, query_rot)
            qin_all = self._safe_ik(pacc, query_rot)
            if any(q is None for q in (qcv_all, qgy_all, qin_all)):
                continue
            for ax in by_ts[ts]:
                self.verifier.observe(ready_ns, float(q_meas[ax]), float(prev["q_hold"][ax]), float(qcv_all[ax]), float(qgy_all[ax]), float(qin_all[ax]), axis=ax)

    def on_joint_feedback(self, joint_event: dict) -> None:
        ready_ns = int(joint_event["monotonic_ns"])
        raw = joint_event["raw"]
        steps = np.asarray(raw["raw_steps"], dtype=float)
        rx = np.asarray(raw["per_axis_rx_done_monotonic_ns"], dtype=np.int64)
        faults = [int(f) for f in raw.get("fault_codes", [0] * 6)]
        if any(f != 0 for f in faults) or ready_ns < self._event_ns or ready_ns <= self._last_joint_ns:
            return
        self._event_ns = self._last_joint_ns = ready_ns
        if self._origin_ns is None:
            self._origin_ns = ready_ns

        ev = dict(monotonic_ns=ready_ns, raw=dict(raw_steps=steps, per_axis_rx_done_monotonic_ns=rx, fault_codes=faults))
        try:
            anchor = self.geo.ingest(ev, self._origin_ns)
        except Exception:
            return
        if anchor is None:
            return
        p0, R0 = np.asarray(anchor["p"], float), np.asarray(anchor["R"], float)
        v0, nu0 = np.asarray(anchor["v"], float), np.asarray(anchor["omega"], float)
        self._last_R_est = R0
        q_hold = self._safe_ik(p0, R0)
        p_nom = p0 + self.nominal_horizon_s * v0
        R_nom = Rotation.from_rotvec(self.nominal_horizon_s * nu0).as_matrix() @ R0
        q_nom = self._safe_ik(p_nom, R_nom) if q_hold is not None else None
        self._anchor_ik_failed = q_hold is None or q_nom is None
        if self._anchor_ik_failed:
            return

        # Seed open-loop state once on first valid anchor
        if not self.v3.use_closed_chain and self._open_state is None:
            raw_cur, _, _ = self._sensor_health(ready_ns)
            if raw_cur is not None:
                self._open_state = endpoint_from_mechanical(p0, R0, v0, raw_cur, self.calib)
                self._open_rot_d = R0.copy()
                self._open_last_ns = ready_ns

        oldest_rx = int(np.min(rx))
        if self._anchor_ring and self.v3.use_closed_chain:
            q_meas = (
                np.asarray(self.actuator["operating_home_stroke_m"], float)
                + (steps - np.asarray(self.actuator["operating_home_raw_steps"], float)) * float(self.actuator["meters_per_step"])
            )
            prev = next((a for a in reversed(self._anchor_ring) if a["anchor_ns"] < oldest_rx and a["anchor_ns"] > self._last_verified_anchor_ns), None)
            if prev is not None:
                self._verify_interval(prev, ready_ns, rx, q_meas)
                self._last_verified_anchor_ns = prev["anchor_ns"]

        d_cv_rms_nom = float(np.sqrt(np.mean((q_nom - q_hold) ** 2)))
        self._cred = self.verifier.verify_at(ready_ns, cur_d_cv_rms=d_cv_rms_nom)
        variances = [ax.slope_variance for ax in self.geo.axes]
        vel_conf = 0.0
        if not any(v is None or not math.isfinite(v) or v <= 0.0 for v in variances):
            sig = float(np.mean(anchor["qd"] ** 2))
            vel_conf = sig / (sig + (self.ccsv_cfg.cv_snr_k ** 2) * float(np.mean(variances)))

        snap = dict(anchor_ns=ready_ns, p0=p0, R0=R0, v0=v0, nu0=nu0, q_hold=q_hold, d_cv_rms_nom=d_cv_rms_nom, oldest_rx_ns=oldest_rx, vel_conf=vel_conf)
        self._anchor = snap
        self._anchor_ring.append(snap)
        raw_cur, _, _ = self._sensor_health(ready_ns)
        self._reset_live(ready_ns, raw_cur)
        self._joint_seq += 1
