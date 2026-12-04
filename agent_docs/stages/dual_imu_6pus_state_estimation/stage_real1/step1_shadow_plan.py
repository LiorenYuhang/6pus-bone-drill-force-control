"""Stage Real-1 Step 1: Hard-Locked XYZ Shadow Mode Plan.

Preserves original Force LADRC attitude control untouched while computing and logging
full XYZ compensation requests, coordinator constraints, and expected shadow motor
positions in an isolated shadow coordinator. Strictly forbids any XYZ offset from
entering actual dispatched motor commands.
"""
from __future__ import annotations

import sys
import time
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation

_STAGE_REAL0 = Path(__file__).resolve().parent.parent / "stage_real0"
if str(_STAGE_REAL0) not in sys.path:
    sys.path.insert(0, str(_STAGE_REAL0))

import bootstrap_real0
from deploy_plan import SafeDeployCoordinator, StageSim3DeployPlan
from pus6_force_control.z_position_motion import slider_to_steps


class Real1Step1ShadowPlan(StageSim3DeployPlan):
    """Step 1 Plan: Hard-locked shadow_mode=True with isolated shadow motor-position audit."""

    def __init__(self, *args, **kwargs) -> None:
        vib_cfg = kwargs.get("vibration_config")
        if vib_cfg is None or not vib_cfg.shadow_mode:
            raise RuntimeError("HARD SAFETY BLOCK: Real1Step1ShadowPlan requires vibration_config.shadow_mode=True")
        super().__init__(*args, **kwargs)
        if not self.governor.shadow_mode:
            raise RuntimeError("HARD SAFETY BLOCK: Actual governor must have shadow_mode=True")
        self._shadow_coord = SafeDeployCoordinator(
            self.initial_q,
            self.kinematics,
            self.governor.vmax,
            self.governor.amax,
            rates=self.execution_model["rates_per_s"],
            shadow_mode=False,
        )
        self._shadow_coord.low = self.governor.low.copy()
        self._shadow_coord.high = self.governor.high.copy()
        self._shadow_prev_clock_ns: int | None = None

    def target(self, phase: str, elapsed_s: float):
        pose, q = super().target(phase, elapsed_s)
        # Hard runtime interlock: ZERO XYZ translation offset may enter actual motor commands!
        p_err = float(np.max(np.abs(np.asarray(pose[:3], dtype=float) - self.initial_pose[:3])))
        if phase in ("initial_hold", "stabilize") and p_err > 1e-12:
            raise RuntimeError(
                f"HARD SHADOW VIOLATION: dispatched translation deviated from p0 by {p_err:.3e} m"
            )

        now_ns = int(self.target_request["ns"])
        mode = self.control_diagnostics.get("stage_sim3_mode")
        if phase == "stabilize" and mode in ("legacy_attitude", "six_dof"):
            dt_s = (
                0.020
                if self._shadow_prev_clock_ns is None
                else float(np.clip((now_ns - self._shadow_prev_clock_ns) * 1e-9, 0.002, 0.08))
            )
            self._shadow_prev_clock_ns = now_ns
            req_pose = np.asarray(self.target_request["requested_pose_m_rad"], dtype=float)
            req_p = req_pose[:3] if mode == "six_dof" else self.initial_pose[:3]
            req_R = Rotation.from_euler("xyz", req_pose[3:]).as_matrix()

            t0 = time.perf_counter_ns()
            sh = self._shadow_coord.update(req_p, req_R, dt_s)
            sh_ns = time.perf_counter_ns() - t0
            sh_q = np.asarray(sh["q"], dtype=float)
            sh_steps = slider_to_steps(sh_q, self.geometry)
            disp_steps = slider_to_steps(q, self.geometry)
            within_bounds = bool(
                np.all(sh_steps >= self.target_min_steps) and np.all(sh_steps <= self.target_max_steps)
            )
            self.control_diagnostics["real1_shadow"] = {
                "shadow_mode_locked": True,
                "dispatched_p_error_from_p0_m": p_err,
                "shadow_requested_p_m": req_p.tolist(),
                "shadow_coordinated_pose_m_rad": np.asarray(sh["coordinated_pose"]).tolist(),
                "shadow_q_m": sh_q.tolist(),
                "shadow_steps": sh_steps.tolist(),
                "shadow_delta_steps_vs_dispatched": (sh_steps - disp_steps).tolist(),
                "shadow_qd_m_s": np.asarray(sh["qd"]).tolist(),
                "shadow_qdd_m_s2": np.asarray(sh["qdd"]).tolist(),
                "shadow_saturated": bool(sh["saturated"]),
                "shadow_policy": sh["policy"],
                "shadow_within_stroke_bounds": within_bounds,
                "shadow_compute_ns": int(sh_ns),
            }
        return pose, q

    def summary(self) -> dict:
        d = super().summary()
        d.update(
            trajectory="stage_real1_step1_shadow_mode",
            stage_real1_step="Step 1: Original Force Attitude + Hard-Locked XYZ Shadow Mode",
            xyz_dispatched_to_motors=False,
            shadow_motor_positions_logged=True,
        )
        return d

    def console_plan(self) -> str:
        return (
            f"STAGE_REAL1_STEP1 source={self.source.kind} HARD_LOCKED_SHADOW_MODE "
            f"(ZERO XYZ dispatched; full shadow constraints & motor steps logged) "
            f"vmax={self.governor.vmax:.4f} amax={self.governor.amax:.4f}; no HOME\n"
            f"INITIAL_POSITIONS_STEPS: {slider_to_steps(self.initial_q, self.geometry).tolist()}"
        )
