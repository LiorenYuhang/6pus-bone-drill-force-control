"""Stage Sim-3: Shared Deployment Control Core (Hardware-Agnostic).

Identical code runs in BOTH:
  - Stage Sim-3 SIL (virtual PTY + simulated 6PUS plant + ROS2)
  - Future NUC13 real hardware deployment (physical UART + H30 IMUs + ROS2)

Zero simulation ground truth is ever referenced or accepted.
Inputs come strictly from causal ROS2 /pus6/stage_d/task_state packets:
  - a_B_W: Base mechanical origin world acceleration (from Base IMU + extrinsics)
  - a_P_W: Platform mechanical origin world acceleration (from Platform IMU + extrinsics)
  - R_WB:  Base orientation in world frame (from Base IMU)

Control Law (Broadband Phase-Lead Bandlimited Feedforward + Platform Skyhook Damping):
  1. 1st-order highpass (f_hp) removes any residual DC gravity/bias -> strictly zero DC gain.
  2. 2nd-order damped resonator (f_n, zeta) reconstructs finite-band Base displacement (x1)
     and velocity (x2) without unbounded double-integration drift.
  3. Phase-lead inverse-lag pre-compensator p_ff = -k_ff * (x1 + tau_lead * x2) cancels the
     measured closed-loop actuator lag (tau_m ~ 0.25 s from execution_model.json) + ROS2/IPC delay.
  4. Platform IMU Skyhook damping p_fb = -kd_skyhook * v_P_bp dissipates reaction energy.
  5. Soft acceleration deadband guarantees strictly zero autonomous motion at rest.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass
import numpy as np


@dataclass(frozen=True)
class VibrationControlConfig:
    """Validated per-axis active vibration suppression parameters."""
    active_axes: tuple[int, ...] = (0, 1, 2)
    f_hp_hz: float = 0.35
    f_n_hz: tuple[float, float, float] = (0.65, 0.65, 0.65)
    zeta: float = 0.70
    k_ff: tuple[float, float, float] = (0.55, 0.55, 0.35)
    tau_lead_s: tuple[float, float, float] = (0.08, 0.08, 0.06)
    kd_skyhook: tuple[float, float, float] = (0.012, 0.012, 0.008)
    skyhook_hp_hz: float = 0.50
    p_limit_m: tuple[float, float, float] = (0.010, 0.010, 0.005)
    acc_deadband_m_s2: float = 0.025
    shadow_mode: bool = False


class DecoupledXYZController:
    """Causal broadband phase-lead Base-IMU feedforward + Platform-IMU Skyhook damping."""

    def __init__(
        self,
        config: VibrationControlConfig | None = None,
        *,
        a_b_static_ref: np.ndarray | None = None,
        a_p_static_ref: np.ndarray | None = None,
    ) -> None:
        self.cfg = config or VibrationControlConfig()
        self.wn = 2.0 * np.pi * np.asarray(self.cfg.f_n_hz, dtype=float)
        self.zeta = float(self.cfg.zeta)
        self.k_ff = np.asarray(self.cfg.k_ff, dtype=float)
        self.tau_lead = np.asarray(self.cfg.tau_lead_s, dtype=float)
        self.kd = np.asarray(self.cfg.kd_skyhook, dtype=float)
        self.p_limit = np.asarray(self.cfg.p_limit_m, dtype=float)
        self.acc_deadband = float(self.cfg.acc_deadband_m_s2)

        self.hp_rc_b = 1.0 / (2.0 * np.pi * max(float(self.cfg.f_hp_hz), 0.1))
        self.hp_rc_p = 1.0 / (2.0 * np.pi * max(float(self.cfg.skyhook_hp_hz), 0.1))

        self.a_b_ref = np.zeros(3) if a_b_static_ref is None else np.asarray(a_b_static_ref, dtype=float).copy()
        self.a_p_ref = np.zeros(3) if a_p_static_ref is None else np.asarray(a_p_static_ref, dtype=float).copy()

        self.axis_mask = np.array([1.0 if i in self.cfg.active_axes else 0.0 for i in range(3)], dtype=float)
        self.reset()

    def reset(self) -> None:
        self.prev_ab = np.zeros(3)
        self.prev_hp_ab = np.zeros(3)
        self.ff_x1 = np.zeros(3)
        self.ff_x2 = np.zeros(3)

        self.prev_ap = np.zeros(3)
        self.prev_hp_ap = np.zeros(3)
        self.fb_v = np.zeros(3)

        self.p_offset_W = np.zeros(3)
        self.last_diagnostics: dict = {}

    @staticmethod
    def _soft_deadband(x: np.ndarray, threshold: float) -> np.ndarray:
        if threshold <= 0.0:
            return x
        return np.sign(x) * np.maximum(0.0, np.abs(x) - threshold)

    def step(
        self,
        *,
        a_b_W: np.ndarray,
        a_p_W: np.ndarray,
        R_WB: np.ndarray,
        dt: float,
    ) -> tuple[np.ndarray, dict]:
        """Compute bounded translation offset in Base mechanical frame [m]."""
        dt = float(np.clip(dt, 0.001, 0.05))
        ab_raw = np.asarray(a_b_W, dtype=float) - self.a_b_ref
        ap_raw = np.asarray(a_p_W, dtype=float) - self.a_p_ref
        if not (np.isfinite(ab_raw).all() and np.isfinite(ap_raw).all()):
            ab_raw = np.zeros(3)
            ap_raw = np.zeros(3)

        # Soft noise deadband prevents autonomous crawling at zero disturbance
        u_b_db = self._soft_deadband(ab_raw, self.acc_deadband)
        u_p_db = self._soft_deadband(ap_raw, self.acc_deadband)

        # 1. Strictly zero-DC 1st-order highpass on Base acceleration
        alpha_b = self.hp_rc_b / (self.hp_rc_b + dt)
        hp_ab = alpha_b * (self.prev_hp_ab + u_b_db - self.prev_ab)
        self.prev_ab = u_b_db.copy()
        self.prev_hp_ab = hp_ab.copy()

        # 2. 2nd-order damped resonator (4 substeps for crisp accuracy at 50 Hz)
        # x1 ≈ bandlimited p_B, x2 ≈ bandlimited v_B
        sub_dt = 0.25 * dt
        for _ in range(4):
            dx1 = self.ff_x2
            dx2 = -(self.wn ** 2) * self.ff_x1 - (2.0 * self.zeta * self.wn) * self.ff_x2 + hp_ab
            self.ff_x1 = self.ff_x1 + dx1 * sub_dt
            self.ff_x2 = self.ff_x2 + dx2 * sub_dt

        # Phase-lead inverse-lag feedforward (cancels actuator lag + IPC/ROS delay)
        p_ff_W = -self.k_ff * (self.ff_x1 + self.tau_lead * self.ff_x2)

        # 3. Platform IMU Skyhook damping (leaky velocity estimate of Platform acceleration)
        alpha_p = self.hp_rc_p / (self.hp_rc_p + dt)
        hp_ap = alpha_p * (self.prev_hp_ap + u_p_db - self.prev_ap)
        self.prev_ap = u_p_db.copy()
        self.prev_hp_ap = hp_ap.copy()
        # Leaky integrator with pole at skyhook_hp_hz -> bounded velocity estimate
        w_leak = 2.0 * np.pi * float(self.cfg.skyhook_hp_hz)
        self.fb_v = (self.fb_v + hp_ap * dt) / (1.0 + w_leak * dt)
        p_fb_W = -self.kd * self.fb_v

        # Combine, mask inactive axes, hard clamp per-axis stroke envelope
        self.p_offset_W = np.clip((p_ff_W + p_fb_W) * self.axis_mask, -self.p_limit, self.p_limit)

        # Express commanded translation offset in Base mechanical frame
        R_WB_mat = np.asarray(R_WB, dtype=float)
        p_offset_B = R_WB_mat.T @ self.p_offset_W

        diag = {
            "shadow_mode": self.cfg.shadow_mode,
            "a_b_dyn_W": ab_raw.tolist(),
            "a_p_dyn_W": ap_raw.tolist(),
            "p_ff_W": p_ff_W.tolist(),
            "p_fb_W": p_fb_W.tolist(),
            "p_offset_W": self.p_offset_W.tolist(),
            "p_offset_B": p_offset_B.tolist(),
            "active_axes": list(self.cfg.active_axes),
        }
        self.last_diagnostics = diag
        return p_offset_B, diag

    def config_dict(self) -> dict:
        return asdict(self.cfg)
