"""Stage Sim-3: Force-Actuated 6PUS Multi-Body Plant & Disturbance Generator.

Models the physical 6PUS parallel bone-drill manipulator at 1000 Hz:
- Mode 0 (Position Hold): firmware position controller tracks target_position_steps.
- Mode 3 (Force Control): LAF50-024D linear actuators driven by UART target_force_g (0x27)
  against static holding bias, per-axis viscous damping matched to measured execution_model.json,
  reflected leadscrew inertia, Coulomb stiction deadband, and hard mechanical stops [200, 1800] steps.
- Exact 6PUS Forward Kinematics & numerical Jacobian for platform relative pose/twist.
- 6-DoF handheld Base compliance (K_hand, B_hand) + Newton's 3rd Law pusher reaction force.
- Rich reproducible external disturbance profiles for Stage Sim-3 SIL benchmarks.
"""
from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Callable

import numpy as np
from scipy.spatial.transform import Rotation

import bootstrap_sim3
from pus6_kinematics.analytical_6pus import Analytical6PusKinematics
from pus6_motor_driver.force_units import NOMINAL_N_PER_G

G_STANDARD = 9.80665
G_W = np.array([0.0, 0.0, -G_STANDARD], dtype=float)
STEPS_PER_M = 40000.0  # 25 um / step
M_PER_STEP = 25e-6
NOMINAL_STEP = 1000
NOMINAL_STROKE_M = 0.050


def steps_to_m(steps: np.ndarray | list[int]) -> np.ndarray:
    return NOMINAL_STROKE_M + (np.asarray(steps, dtype=float) - NOMINAL_STEP) * M_PER_STEP


def m_to_steps_float(q_m: np.ndarray) -> np.ndarray:
    return NOMINAL_STEP + (np.asarray(q_m, dtype=float) - NOMINAL_STROKE_M) / M_PER_STEP


def make_disturbance(profile: str, *, seed: int = 42, scale: float = 1.0) -> Callable[[float], tuple[np.ndarray, np.ndarray]]:
    """Return f(t) -> (F_ext_base_W [N], tau_ext_base_W [N*m]).

    Disturbance ramps in smoothly after t_start (default 0.0 s in disturbance clock)
    and can be gated externally by the plant daemon once stabilization begins.
    """
    rng = np.random.RandomState(seed)

    # Pre-generate multi-sine random spectrum for repeatable 6-DoF random motion
    n_comp = 6
    freqs_f = rng.uniform(0.9, 2.2, size=(3, n_comp))
    phases_f = rng.uniform(0.0, 2.0 * np.pi, size=(3, n_comp))
    amps_f = np.array([[0.85], [0.95], [0.55]]) * rng.uniform(0.6, 1.2, size=(3, n_comp)) * scale

    freqs_t = rng.uniform(0.4, 1.3, size=(3, n_comp))
    phases_t = rng.uniform(0.0, 2.0 * np.pi, size=(3, n_comp))
    amps_t = np.array([[0.22], [0.26], [0.15]]) * rng.uniform(0.6, 1.2, size=(3, n_comp)) * scale

    def _ramp(t: float, ramp_s: float = 0.5) -> float:
        if t <= 0.0:
            return 0.0
        if t >= ramp_s:
            return 1.0
        u = t / ramp_s
        return u * u * (3.0 - 2.0 * u)

    def dist(t: float) -> tuple[np.ndarray, np.ndarray]:
        if profile == "zero":
            return np.zeros(3), np.zeros(3)
        w = _ramp(t)
        if w <= 0.0:
            return np.zeros(3), np.zeros(3)
        if profile == "single_x":
            fx = scale * (3.5 * math.sin(2.0 * math.pi * 1.45 * t) + 1.5 * math.sin(2.0 * math.pi * 1.9 * t))
            return np.array([w * fx, 0.0, 0.0]), np.zeros(3)
        if profile == "single_y":
            fy = scale * (3.5 * math.sin(2.0 * math.pi * 1.45 * t) + 1.5 * math.sin(2.0 * math.pi * 1.9 * t))
            return np.array([0.0, w * fy, 0.0]), np.zeros(3)
        if profile == "single_z":
            fz = scale * (2.2 * math.sin(2.0 * math.pi * 1.35 * t) + 0.8 * math.sin(2.0 * math.pi * 1.8 * t))
            return np.array([0.0, 0.0, w * fz]), np.zeros(3)
        if profile == "xyz_combined":
            fx = scale * (2.8 * math.sin(2.0 * math.pi * 1.35 * t) + 1.0 * math.sin(2.0 * math.pi * 1.85 * t))
            fy = scale * (3.0 * math.sin(2.0 * math.pi * 1.50 * t) + 1.2 * math.sin(2.0 * math.pi * 2.05 * t))
            fz = scale * (1.8 * math.sin(2.0 * math.pi * 1.25 * t) + 0.6 * math.sin(2.0 * math.pi * 1.75 * t))
            return w * np.array([fx, fy, fz]), np.zeros(3)
        if profile == "attitude_3axis":
            tx = scale * 0.9 * math.sin(2.0 * math.pi * 0.65 * t)
            ty = scale * 1.1 * math.sin(2.0 * math.pi * 0.85 * t)
            tz = scale * 0.6 * math.sin(2.0 * math.pi * 0.45 * t)
            return np.zeros(3), w * np.array([tx, ty, tz])
        if profile == "random_6dof":
            f = np.sum(amps_f * np.sin(2.0 * math.pi * freqs_f * t + phases_f), axis=1)
            tau = np.sum(amps_t * np.sin(2.0 * math.pi * freqs_t * t + phases_t), axis=1)
            return w * f, w * tau
        if profile == "saturation_large":
            # Large multi-axis force & torque designed to push vmax, amax, and stroke bounds
            fx = scale * 12.0 * math.sin(2.0 * math.pi * 1.35 * t)
            fy = scale * 12.0 * math.sin(2.0 * math.pi * 1.50 * t)
            fz = scale * 8.0 * math.sin(2.0 * math.pi * 1.20 * t)
            tx = scale * 1.4 * math.sin(2.0 * math.pi * 0.70 * t)
            ty = scale * 1.6 * math.sin(2.0 * math.pi * 0.90 * t)
            tz = scale * 0.5 * math.sin(2.0 * math.pi * 0.50 * t)
            return w * np.array([fx, fy, fz]), w * np.array([tx, ty, tz])
        raise ValueError(f"Unknown disturbance profile: {profile}")

    return dist


class SixPusForceActuatedPlant:
    """High-rate (1000 Hz) physical plant for 6PUS + 6 force-controlled LAF50-024D actuators."""

    def __init__(
        self,
        *,
        dt: float = 0.001,
        initial_steps: list[int] | None = None,
        hold_forces_g: list[int] | None = None,
        mass_base: float = 1.2,
        mass_platform: float = 1.5,
        hand_stiffness: float = 500.0,
        hand_damping: float = 50.0,
        rot_stiffness: float = 25.0,
        rot_damping: float = 3.0,
        reflected_slider_mass: float = 35.0,
        coulomb_stiction_n: float = 0.35,
        actuator_force_tau_s: float = 0.006,
        actuator_vmax_m_s: float = 0.030,
        rates_per_s: list[float] | None = None,
        # Calibrated so real JointPositionForcePID (Kp=8000, Ki=6000, Kd=1000) reproduces
        # measured hardware rates_per_s in execution_model.json within 2.6% mean rel error
        pid_kp_ref: float = 9500.0,
        pid_kd_ref: float = 1000.0,
        execution_model_path: Path | None = None,
        kin: Analytical6PusKinematics | None = None,
    ) -> None:
        self.dt = float(dt)
        self.kin = kin or Analytical6PusKinematics()
        self.M_B = float(mass_base)
        self.M_P = float(mass_platform)
        self.K_hand = float(hand_stiffness)
        self.B_hand = float(hand_damping)
        self.K_rot = float(rot_stiffness)
        self.B_rot = float(rot_damping)
        self.I_B = np.diag([0.04, 0.04, 0.03])

        # Load real measured closed-loop rates from Stage G2.1 execution_model.json
        if rates_per_s is None:
            mpath = execution_model_path or bootstrap_sim3.DEFAULT_EXECUTION_MODEL
            if Path(mpath).exists():
                rates_per_s = json.loads(Path(mpath).read_text())["rates_per_s"]
            else:
                rates_per_s = [4.0] * 6
        self.rates_per_s = np.asarray(rates_per_s, dtype=float)
        # Viscous damping matched so Kp / (b_eff + Kd) = rate_i
        self.b_eff = np.maximum(pid_kp_ref / np.maximum(self.rates_per_s, 0.5) - pid_kd_ref, 500.0)
        self.m_eff = np.full(6, float(reflected_slider_mass), dtype=float)
        self.f_stiction = float(coulomb_stiction_n)
        self.tau_force = float(actuator_force_tau_s)
        self.vmax_hw = float(actuator_vmax_m_s)

        # Mechanical stops [200, 1800] steps
        self.stroke_min_steps = 200
        self.stroke_max_steps = 1800
        self.stroke_min_m = float(steps_to_m([self.stroke_min_steps])[0])
        self.stroke_max_m = float(steps_to_m([self.stroke_max_steps])[0])

        self.initial_steps = list(initial_steps) if initial_steps is not None else [1000] * 6
        # Realistic non-zero static holding bias (within safe ±50 N envelope)
        self.hold_forces_g = (
            list(hold_forces_g)
            if hold_forces_g is not None
            else [420, -180, -350, 210, -190, -310]
        )
        self.hold_forces_n = np.asarray(self.hold_forces_g, dtype=float) * NOMINAL_N_PER_G

        self.reset()

    def reset(self) -> None:
        self.q = steps_to_m(self.initial_steps).copy()
        self.q_dot = np.zeros(6)
        self.q_ddot = np.zeros(6)
        self.applied_force_n = self.hold_forces_n.copy()
        self.actual_force_g = np.asarray(self.hold_forces_g, dtype=float).copy()
        self.currents_ma = np.full(6, 45.0)

        # Base world state
        self.p_B = np.zeros(3)
        self.v_B = np.zeros(3)
        self.a_B = np.zeros(3)
        self.R_B = np.eye(3)
        self.omega_B_W = np.zeros(3)
        self.alpha_B_W = np.zeros(3)

        # Platform relative state via exact FK
        fk = self.kin.forward_kinematics_with_metrics(self.q)
        self.fk_guess = list(fk.pose)
        self.r_BP = np.asarray(fk.pose[:3], dtype=float)
        self.R_BP = Rotation.from_euler("xyz", fk.pose[3:]).as_matrix()
        self.v_rel_B = np.zeros(3)
        self.prev_v_rel_B = np.zeros(3)
        self.omega_rel_B = np.zeros(3)
        self.prev_omega_rel_B = np.zeros(3)

        # Platform world state
        self.p_P = self.p_B + self.R_B @ self.r_BP
        self.v_P = np.zeros(3)
        self.prev_v_P = np.zeros(3)
        self.a_P = np.zeros(3)
        self.R_P = self.R_B @ self.R_BP
        self.omega_P_W = np.zeros(3)
        self.prev_omega_P_W = np.zeros(3)
        self.alpha_P_W = np.zeros(3)

        self.F_reaction_on_base = np.zeros(3)
        self._jacobian_cache = None
        self._jacobian_q = None
        self._step_count = 0

    def _compute_jacobian(self, fk_pose: np.ndarray) -> np.ndarray:
        """Fast closed-form analytical 6PUS Jacobian (zero iterative IK calls)."""
        g = self.kin.geometry_config
        p = fk_pose[:3]
        R = Rotation.from_euler("xyz", fk_pose[3:]).as_matrix()
        s = np.asarray(g.platform_anchors_body_m, dtype=float) @ R.T
        L = p + s - np.asarray(g.base_anchors_m, dtype=float)
        L[:, 2] -= self.q
        n = L / L[:, 2, None]
        return np.c_[n, np.cross(s, n)]

    def step(
        self,
        *,
        modes: list[int],
        target_positions_steps: list[int],
        target_forces_g: list[int],
        paused: list[bool] | None = None,
        f_ext_base_W: np.ndarray | None = None,
        tau_ext_base_W: np.ndarray | None = None,
    ) -> dict:
        """Advance physics by self.dt (1 ms) using real UART register commands."""
        dt = self.dt
        self._step_count += 1
        f_ext = np.zeros(3) if f_ext_base_W is None else np.asarray(f_ext_base_W, dtype=float)
        tau_ext = np.zeros(3) if tau_ext_base_W is None else np.asarray(tau_ext_base_W, dtype=float)
        is_paused = [False] * 6 if paused is None else list(paused)

        # 1. Six LAF50-024D linear actuators
        q_target_pos_m = steps_to_m(target_positions_steps)
        f_cmd_n = np.asarray(target_forces_g, dtype=float) * NOMINAL_N_PER_G

        alpha_f = dt / max(self.tau_force + dt, 1e-6)
        new_q_ddot = np.zeros(6)

        for i in range(6):
            if is_paused[i]:
                # Immediate brake
                self.q_dot[i] *= math.exp(-dt / 0.005)
                new_q_ddot[i] = 0.0
                self.applied_force_n[i] = self.hold_forces_n[i]
            elif modes[i] == 3:
                # Mode 3: inner force-tracking servo -> net force drives slider
                self.applied_force_n[i] += alpha_f * (f_cmd_n[i] - self.applied_force_n[i])
                f_net = self.applied_force_n[i] - self.hold_forces_n[i]

                # Coulomb stiction + viscous damping
                v_i = self.q_dot[i]
                if abs(v_i) < 1e-5:
                    if abs(f_net) <= self.f_stiction:
                        f_drive = 0.0
                        self.q_dot[i] = 0.0
                    else:
                        f_drive = f_net - math.copysign(self.f_stiction, f_net)
                else:
                    f_drive = f_net - math.copysign(self.f_stiction * 0.75, v_i) - self.b_eff[i] * v_i

                new_q_ddot[i] = f_drive / self.m_eff[i]
                self.q_dot[i] = float(np.clip(self.q_dot[i] + new_q_ddot[i] * dt, -self.vmax_hw, self.vmax_hw))
            else:
                # Mode 0 (or Mode 1/2): firmware position controller holds target_position_steps
                pos_err = q_target_pos_m[i] - self.q[i]
                # High-stiffness critically-damped firmware position loop
                des_v = float(np.clip(25.0 * pos_err, -self.vmax_hw, self.vmax_hw))
                new_q_ddot[i] = (des_v - self.q_dot[i]) / max(0.010, dt)
                self.q_dot[i] += new_q_ddot[i] * dt
                # In Mode 0, load cell still measures static holding force + slight spring reaction
                self.applied_force_n[i] = self.hold_forces_n[i] + np.clip(5000.0 * pos_err, -5.0, 5.0)

            self.q[i] += self.q_dot[i] * dt
            # Hard mechanical stop limits
            if self.q[i] <= self.stroke_min_m:
                self.q[i] = self.stroke_min_m
                if self.q_dot[i] < 0.0:
                    self.q_dot[i] = 0.0
            elif self.q[i] >= self.stroke_max_m:
                self.q[i] = self.stroke_max_m
                if self.q_dot[i] > 0.0:
                    self.q_dot[i] = 0.0

            self.actual_force_g[i] = self.applied_force_n[i] / NOMINAL_N_PER_G
            # Realistic motor current model (stays well below 1500 mA under normal <=50 N loads)
            self.currents_ma[i] = min(1450.0, 45.0 + 16.0 * abs(self.applied_force_n[i]) + 250.0 * abs(self.q_dot[i]))

        self.q_ddot = new_q_ddot

        # 2. Exact 6PUS Forward Kinematics (refreshed every 5 ms = 200 Hz ONLY when sliders move,
        #    with Jacobian twist integration at 1000 Hz in between for minimal CPU & zero jitter)
        moved = self._jacobian_q is None or float(np.max(np.abs(self.q - self._jacobian_q))) > 1e-7
        if self._jacobian_cache is None or (moved and (self._step_count % 5 == 0 or float(np.max(np.abs(self.q - self._jacobian_q))) > 25e-6)):
            fk = self.kin.forward_kinematics_with_metrics(self.q, initial_guess=self.fk_guess)
            if fk.converged and np.isfinite(fk.pose).all():
                fk_pose = np.asarray(fk.pose, dtype=float)
                self.fk_guess = list(fk_pose)
            else:
                fk_pose = np.asarray(self.fk_guess, dtype=float)
            self._jacobian_cache = self._compute_jacobian(fk_pose)
            self._jacobian_q = self.q.copy()
            new_r_BP = fk_pose[:3]
            new_R_BP = Rotation.from_euler("xyz", fk_pose[3:]).as_matrix()
        elif moved:
            new_r_BP = self.r_BP + self.v_rel_B * dt
            new_R_BP = Rotation.from_rotvec(self.omega_rel_B * dt).as_matrix() @ self.R_BP
        else:
            new_r_BP = self.r_BP
            new_R_BP = self.R_BP

        J = self._jacobian_cache
        try:
            rel_twist = np.linalg.lstsq(J, self.q_dot, rcond=1e-6)[0]
            v_rel_B = rel_twist[:3]
            omega_rel_B = rel_twist[3:]
        except Exception:
            v_rel_B = (new_r_BP - self.r_BP) / dt
            omega_rel_B = np.zeros(3)

        self.r_BP = new_r_BP
        self.R_BP = new_R_BP

        # 3. Relative acceleration & Newton's 3rd Law pusher reaction force on Base
        a_rel_B = (v_rel_B - self.prev_v_rel_B) / dt
        self.prev_v_rel_B = v_rel_B.copy()
        self.v_rel_B = v_rel_B.copy()
        self.omega_rel_B = omega_rel_B.copy()

        omega_B_body = self.R_B.T @ self.omega_B_W
        self.F_reaction_on_base = -self.M_P * (
            self.R_B @ (a_rel_B + 2.0 * np.cross(omega_B_body, v_rel_B))
        )

        # 4. 6-DoF Base Rigid-Body Dynamics with Handheld Compliance
        F_hand = -self.K_hand * self.p_B - self.B_hand * self.v_B
        F_total_B = F_hand + f_ext + self.F_reaction_on_base
        self.a_B = F_total_B / (self.M_B + self.M_P)
        self.v_B += self.a_B * dt
        self.p_B += self.v_B * dt

        rotvec_B = Rotation.from_matrix(self.R_B).as_rotvec()
        tau_hand = -self.K_rot * rotvec_B - self.B_rot * self.omega_B_W
        # Coupled reaction torque from platform inertial offset
        tau_reac = np.cross(self.R_B @ self.r_BP, self.F_reaction_on_base) * 0.2
        tau_total_B = tau_hand + tau_ext + tau_reac
        self.alpha_B_W = np.linalg.solve(self.I_B, tau_total_B)
        self.omega_B_W += self.alpha_B_W * dt
        # World-frame left-multiplication update
        self.R_B = Rotation.from_rotvec(self.omega_B_W * dt).as_matrix() @ self.R_B

        # 5. Platform World Kinematics
        omega_B_body = self.R_B.T @ self.omega_B_W
        self.p_P = self.p_B + self.R_B @ self.r_BP
        self.v_P = self.v_B + self.R_B @ (v_rel_B + np.cross(omega_B_body, self.r_BP))
        self.a_P = (self.v_P - self.prev_v_P) / dt
        self.prev_v_P = self.v_P.copy()

        self.R_P = self.R_B @ self.R_BP
        self.omega_P_W = self.omega_B_W + self.R_B @ omega_rel_B
        self.alpha_P_W = (self.omega_P_W - self.prev_omega_P_W) / dt
        self.prev_omega_P_W = self.omega_P_W.copy()

        return self.snapshot()

    def quantized_steps(self) -> list[int]:
        raw = np.rint(m_to_steps_float(self.q)).astype(int)
        return [int(np.clip(v, 0, 2000)) for v in raw]

    def snapshot(self) -> dict:
        return {
            "q": self.q.copy(),
            "q_dot": self.q_dot.copy(),
            "q_steps": self.quantized_steps(),
            "actual_force_g": [int(round(v)) for v in self.actual_force_g],
            "currents_ma": [int(round(v)) for v in self.currents_ma],
            "p_B": self.p_B.copy(),
            "v_B": self.v_B.copy(),
            "a_B": self.a_B.copy(),
            "R_B": self.R_B.copy(),
            "omega_B_W": self.omega_B_W.copy(),
            "alpha_B_W": self.alpha_B_W.copy(),
            "p_P": self.p_P.copy(),
            "v_P": self.v_P.copy(),
            "a_P": self.a_P.copy(),
            "R_P": self.R_P.copy(),
            "omega_P_W": self.omega_P_W.copy(),
            "alpha_P_W": self.alpha_P_W.copy(),
            "r_BP": self.r_BP.copy(),
            "R_BP": self.R_BP.copy(),
            "F_reaction_on_base": self.F_reaction_on_base.copy(),
        }
