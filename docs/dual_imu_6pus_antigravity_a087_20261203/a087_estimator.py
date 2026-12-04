"""A08.7 Frozen Estimator (V3.2 Clean): Dual Gyro + 6PUS Closed-Chain + Bandpass Alpha_B + Causal state_age.

Frozen parameters (no per-session tuning allowed on A08.7 data):
- No online Bias Comp (removed per V3.1 audit: <0.015% non-significant contribution).
- No fixed +12 ms lookahead (removed per V3.1 audit: static noise amplification).
- Uses causal state_age = consume_ns - state_ns extrapolation at Force entry when w_cv >= 0.2.
- Uses 0.5 s high-pass base linear accel detector (low=0.35, high=0.85 m/s^2) for alpha_B.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
from pathlib import Path
import sys

import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path("/home/lyapunov/6pus_bone_drill_force_control_state_estimation")
STAGES = ROOT / "agent_docs/stages/dual_imu_6pus_state_estimation"
for _p in (
    STAGES / "ccsv_online_v2_1_a072",
    STAGES / "state_feedback_research",
    STAGES / "stage_c",
    STAGES / "eskf_v1",
    ROOT / "bone_ws/src/pus6_kinematics",
):
    s = str(_p)
    if s not in sys.path:
        sys.path.insert(0, s)

from ccsv_fusion import se3_synthesize_pose  # noqa: E402
from ccsv_verifier_v2 import CcsvConfigV2, ChannelCredibilityV2, HardenedClosedChainVerifier  # noqa: E402
from estimation import GeometryStream  # noqa: E402
from fast_line import FastCausalLine  # noqa: E402
from initialization import endpoint_from_mechanical  # noqa: E402
from model import State, inputs, pose  # noqa: E402
from pus6_kinematics.kinematics_interface import KinematicsError  # noqa: E402
from reuse import hat  # noqa: E402
from reuse_c import extrinsics  # noqa: E402


@dataclass(frozen=True)
class A087FrozenConfig:
    imu_max_age_ns: int = 25_000_000
    max_verify_gap_ns: int = 120_000_000
    max_encoder_hold_ns: int = 150_000_000
    nominal_horizon_s: float = 0.0165
    emit_min_dt_ns: int = 2_500_000
    quiet_gyro_thresh_rad_s: float = 0.035
    quiet_g_ema_alpha: float = 0.015
    hp_lp_alpha: float = 0.01  # ~0.5 s time constant at 200 Hz
    base_hp_low_mps2: float = 0.35
    base_hp_high_mps2: float = 0.85
    static_w_cv_gate: float = 0.20


class A087FrozenEstimator:
    """Strictly causal A08.7 estimator producing all 4 comparable states at state_ns."""

    def __init__(self, calibration: dict, geometry_cfg: dict, cfg: A087FrozenConfig | None = None) -> None:
        self.calib = calibration
        self.cal = extrinsics(calibration)
        self.cfg = cfg or A087FrozenConfig()
        self.geo = GeometryStream(geometry_cfg, window=0.10)
        self.geo.axes = [FastCausalLine(0.10) for _ in self.geo.axes]
        self.kin = self.geo.baseline.kin
        self.actuator = geometry_cfg["actuator"]
        self.ccsv_cfg = CcsvConfigV2()
        self.verifier = HardenedClosedChainVerifier(self.ccsv_cfg)

        self._imu_latest: dict[str, tuple[int, int, np.ndarray, np.ndarray] | None] = {"B": None, "P": None}
        self._imu_ring: deque[tuple[int, dict, int, int]] = deque(maxlen=512)
        self._anchor_ring: deque = deque(maxlen=48)
        self._origin_ns: int | None = None
        self._anchor = None
        self._live_cur_ns, self._last_emit_ns = 0, 0
        self._last_joint_ns, self._last_verified_anchor_ns = -1, -1
        self._event_ns = -1
        self._last_imu_source = {"B": -1, "P": -1}
        self._live_raw_until_ns = -1
        self._anchor_ik_failed = False

        # Separate propagation states for Dual Gyro, Platform Acc, and V3.2 Adaptive
        self._live_rot_d: np.ndarray | None = None
        self._state_plat: State | None = None
        self._state_adap: State | None = None
        self._live_raw: dict | None = None
        self._cred = ChannelCredibilityV2(0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, "warmup_gyro_prior")
        self._joint_seq, self.output_seq = 0, 0

        self._quiet_g_B: np.ndarray | None = None
        self._fB_lp: np.ndarray | None = None
        self._hp_win: deque[float] = deque(maxlen=40)
        self._alpha_B: float = 0.0

    def _safe_ik(self, p: np.ndarray, R: np.ndarray) -> np.ndarray | None:
        try:
            if np.isfinite(p).all() and np.isfinite(R).all():
                q = np.asarray(self.kin.inverse_kinematics(np.r_[p, Rotation.from_matrix(R).as_euler("xyz")]), dtype=float)
                if q.shape == (6,) and np.isfinite(q).all():
                    return q
        except (KinematicsError, ValueError, ArithmeticError, np.linalg.LinAlgError):
            pass
        return None

    def _update_base_detector(self, gB_raw: np.ndarray, aB_raw: np.ndarray, gP_raw: np.ndarray) -> None:
        C_B, C_P = self.cal.C_B_IB, self.cal.C_P_IP
        bgB = np.asarray(self.calib["biases"]["gyro_bias_B"], float)
        bgP = np.asarray(self.calib["biases"]["gyro_bias_P"], float)
        baB = np.asarray(self.calib["biases"]["accel_bias_B"], float)
        wB = C_B @ (gB_raw - bgB)
        wP = C_P @ (gP_raw - bgP)
        fB = C_B @ (aB_raw - baB)

        if self._quiet_g_B is None:
            self._quiet_g_B = fB.copy()
        if self._fB_lp is None:
            self._fB_lp = fB.copy()

        if np.linalg.norm(wB) < self.cfg.quiet_gyro_thresh_rad_s and np.linalg.norm(wP) < self.cfg.quiet_gyro_thresh_rad_s:
            a = self.cfg.quiet_g_ema_alpha
            self._quiet_g_B = (1.0 - a) * self._quiet_g_B + a * fB

        alp = self.cfg.hp_lp_alpha
        self._fB_lp = (1.0 - alp) * self._fB_lp + alp * fB
        self._hp_win.append(float(np.linalg.norm(fB - self._fB_lp)))
        if len(self._hp_win) >= 5:
            a_hp_rms = math.sqrt(float(np.mean([x * x for x in self._hp_win])))
            self._alpha_B = float(np.clip(
                (a_hp_rms - self.cfg.base_hp_low_mps2) / max(self.cfg.base_hp_high_mps2 - self.cfg.base_hp_low_mps2, 1e-6),
                0.0, 1.0,
            ))

    def _step_state(self, state: State, raw: dict, dt: float) -> np.ndarray:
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
        return b_step, p_step

    def _sensor_health(self, now_ns: int) -> dict | None:
        b, p = self._imu_latest["B"], self._imu_latest["P"]
        if b is not None and p is not None and 0 <= now_ns - b[0] <= self.cfg.imu_max_age_ns and 0 <= now_ns - p[0] <= self.cfg.imu_max_age_ns:
            return dict(gB=b[2], aB=b[3], gP=p[2], aP=p[3])
        return None

    def _reset_live(self, now_ns: int, raw: dict | None) -> None:
        an = self._anchor
        self._live_cur_ns = now_ns
        self._state_plat = self._state_adap = self._live_rot_d = None
        if raw is not None and an is not None:
            el = (now_ns - an["anchor_ns"]) * 1e-9
            p = an["p0"] + el * an["v0"]
            R = Rotation.from_rotvec(el * an["nu0"]).as_matrix() @ an["R0"]
            self._state_plat = endpoint_from_mechanical(p, R, an["v0"], raw, self.calib)
            self._state_adap = self._state_plat.copy()
            self._live_rot_d = R.copy()
        self._live_raw = raw
        self._live_raw_until_ns = min(self._imu_latest[s][0] for s in ("B", "P")) + self.cfg.imu_max_age_ns if raw is not None else -1

    def _step_live(self, stop_ns: int, new_raw: dict | None) -> None:
        if self._anchor is None or (stop_ns - self._anchor["oldest_rx_ns"]) > self.cfg.max_encoder_hold_ns or self._anchor_ik_failed:
            new_raw = None
        if new_raw is None or self._state_plat is None or self._live_raw is None or stop_ns > self._live_raw_until_ns:
            self._reset_live(stop_ns, new_raw)
            return
        dt = (stop_ns - self._live_cur_ns) * 1e-9
        if dt > 0:
            baB = np.asarray(self.calib["biases"]["accel_bias_B"], float)
            g_ref = self._quiet_g_B if self._quiet_g_B is not None else np.array([0.0, 0.0, 9.80665])
            aB_static = baB + self.cal.C_B_IB.T @ g_ref
            raw_plat = dict(self._live_raw, aB=aB_static)
            raw_adap = dict(self._live_raw, aB=self._alpha_B * self._live_raw["aB"] + (1.0 - self._alpha_B) * aB_static)
            b_step, p_step = self._step_state(self._state_plat, raw_plat, dt)
            self._step_state(self._state_adap, raw_adap, dt)
            self._live_rot_d = b_step @ self._live_rot_d @ p_step
        self._live_cur_ns = stop_ns
        self._live_raw = new_raw
        self._live_raw_until_ns = min(self._imu_latest[s][0] for s in ("B", "P")) + self.cfg.imu_max_age_ns

    def _emit_state(self, now_ns: int, raw: dict | None) -> dict | None:
        an = self._anchor
        if an is None or self._anchor_ik_failed or raw is None or self._state_plat is None or self._live_rot_d is None:
            return None
        el = (now_ns - an["anchor_ns"]) * 1e-9
        p_cv = an["p0"] + el * an["v0"]
        R_cv = Rotation.from_rotvec(el * an["nu0"]).as_matrix() @ an["R0"]
        q_cv = self._safe_ik(p_cv, R_cv)
        if q_cv is None:
            return None

        d_cv_rms = float(np.sqrt(np.mean((q_cv - an["q_hold"]) ** 2)))
        s2 = d_cv_rms ** 2
        w_cv = max(an["vel_conf"], s2 / (s2 + (self.ccsv_cfg.cv_snr_k * self.ccsv_cfg.quant_std_m) ** 2))

        p_plat, _ = pose(self._state_plat, self.cal)
        p_adap, _ = pose(self._state_adap, self.cal)
        R_gyro = self._live_rot_d

        # Static gating for V3.2 Adaptive: when w_cv < static_w_cv_gate, use CCSV static shrinkage
        if w_cv < self.cfg.static_w_cv_gate:
            c = self._cred
            cred_st = ChannelCredibilityV2(w_cv, c.w_rot, 0.0, c.f_cv, c.f_rot, c.f_trans_orth, c.separability, c.eff_samples, "static_gated")
            p_v32, R_v32 = se3_synthesize_pose(an["p0"], an["R0"], p_cv, R_cv, R_gyro, p_adap, cred_st)
        else:
            p_v32, R_v32 = p_adap, R_gyro

        self.output_seq += 1
        return dict(
            sequence=self.output_seq,
            stamp_ns=int(now_ns),
            anchor_ns=int(an["anchor_ns"]),
            p0=an["p0"].copy(),
            R0=an["R0"].copy(),
            v0=an["v0"].copy(),
            nu0=an["nu0"].copy(),
            w_cv=float(w_cv),
            alpha_B=float(self._alpha_B),
            p_cv=p_cv,
            R_cv=R_cv,
            p_gyro=p_cv,
            R_gyro=R_gyro,
            p_plat=p_plat,
            R_plat=R_gyro,
            p_v32=p_v32,
            R_v32=R_v32,
        )

    def on_imu(self, side: str, stamp_ns: int, gyro, accel, *, available_ns: int, source_id_ns: int) -> dict | None:
        g, a = np.asarray(gyro, float), np.asarray(accel, float)
        if source_id_ns <= self._last_imu_source[side] or available_ns < self._event_ns:
            return None
        if not (0 <= available_ns - stamp_ns <= self.cfg.imu_max_age_ns):
            return None
        self._imu_latest[side] = (available_ns, stamp_ns, g, a)
        self._last_imu_source[side] = source_id_ns
        self._event_ns = available_ns

        raw = self._sensor_health(available_ns)
        if raw is not None:
            self._update_base_detector(raw["gB"], raw["aB"], raw["gP"])
            b_ns, p_ns = self._imu_latest["B"][0], self._imu_latest["P"][0]
            if self._imu_ring and self._imu_ring[-1][0] == available_ns:
                self._imu_ring[-1] = (available_ns, raw, b_ns, p_ns)
            else:
                self._imu_ring.append((available_ns, raw, b_ns, p_ns))

        if self._anchor is not None:
            self._step_live(available_ns, raw)

        if side == "B" and available_ns - self._last_emit_ns >= self.cfg.emit_min_dt_ns:
            self._last_emit_ns = available_ns
            return self._emit_state(available_ns, raw)
        return None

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
        q_hold = self._safe_ik(p0, R0)
        p_nom = p0 + self.cfg.nominal_horizon_s * v0
        R_nom = Rotation.from_rotvec(self.cfg.nominal_horizon_s * nu0).as_matrix() @ R0
        q_nom = self._safe_ik(p_nom, R_nom) if q_hold is not None else None
        self._anchor_ik_failed = q_hold is None or q_nom is None
        if self._anchor_ik_failed:
            return

        d_cv_rms_nom = float(np.sqrt(np.mean((q_nom - q_hold) ** 2)))
        self._cred = self.verifier.verify_at(ready_ns, cur_d_cv_rms=d_cv_rms_nom)
        variances = [ax.slope_variance for ax in self.geo.axes]
        vel_conf = 0.0
        if not any(v is None or not math.isfinite(v) or v <= 0.0 for v in variances):
            sig = float(np.mean(anchor["qd"] ** 2))
            vel_conf = sig / (sig + (self.ccsv_cfg.cv_snr_k ** 2) * float(np.mean(variances)))

        oldest_rx = int(np.min(rx))
        snap = dict(anchor_ns=ready_ns, p0=p0, R0=R0, v0=v0, nu0=nu0, q_hold=q_hold, oldest_rx_ns=oldest_rx, vel_conf=vel_conf)
        self._anchor = snap
        self._anchor_ring.append(snap)
        self._reset_live(ready_ns, self._sensor_health(ready_ns))
        self._joint_seq += 1
