"""Stage G2.2 Plan: Decoupled Dual-IMU Estimator and Translation Shadow Mode."""
import bootstrap22
from bootstrap22 import STAGE, ROOT
from adapter21 import StageG21Plan
from shadow_coordinator import ShadowCoordinator
from estimator22 import DecoupledTranslationOrigin
from execution_model import load as load_execution_model
from pus6_force_control.z_position_motion import slider_to_steps
import numpy as np

class StageG22Plan(StageG21Plan):
    def __init__(self, *args, shadow_mode=True, weight_b_override=None,
                 deadband_vel_m_s=None, deadband_acc_m_s2=None,
                 vmax_m_s=None, amax_m_s2=None,
                 model_path=STAGE.parent / "stage_g21/execution_model.json",
                 return_to_start=False, phase_match=False, **kwargs):
        self.shadow_mode = bool(shadow_mode)
        self.weight_b_override = weight_b_override
        self.deadband_vel_m_s = deadband_vel_m_s
        self.deadband_acc_m_s2 = deadband_acc_m_s2
        self.vmax_m_s = vmax_m_s
        self.amax_m_s2 = amax_m_s2
        
        super().__init__(*args, model_path=model_path, return_to_start=return_to_start,
                         phase_match=phase_match, **kwargs)
        
        # Replace governor with ShadowCoordinator
        old = self.governor
        vmax = self.vmax_m_s if self.vmax_m_s is not None else old.vmax
        amax = self.amax_m_s2 if self.amax_m_s2 is not None else old.amax
        self.governor = ShadowCoordinator(
            self.initial_q, self.kinematics, vmax, amax,
            rates=self.execution_model['rates_per_s'],
            shadow_mode=self.shadow_mode
        )
        self.governor.low = old.low.copy()
        self.governor.high = old.high.copy()

    def make_origin(self, base, unused_legacy_reference):
        if len(self.static_samples) < 20:
            raise RuntimeError('declared static baseline has insufficient dual mechanical samples')
        values = np.array([r[1:] for r in self.static_samples])
        B = values[:, :3]
        P = values[:, 3:]
        return DecoupledTranslationOrigin(
            base, B.mean(axis=0), P.mean(axis=0),
            B.var(axis=0, ddof=1), P.var(axis=0, ddof=1), len(B),
            weight_b_override=self.weight_b_override,
            deadband_vel_m_s=self.deadband_vel_m_s,
            deadband_acc_m_s2=self.deadband_acc_m_s2
        )

    def target(self, phase, elapsed_s):
        pose, q = super().target(phase, elapsed_s)
        self.control_diagnostics['stage_g22'] = dict(
            shadow_mode=self.shadow_mode,
            weight_b_override=self.weight_b_override,
            deadband_vel_m_s=self.deadband_vel_m_s,
            deadband_acc_m_s2=self.deadband_acc_m_s2,
            governor_diagnostics=self.governor.diagnostics
        )
        return pose, q

    def summary(self):
        d = super().summary()
        d.update(
            trajectory='stage_g22_shadow_mode_and_decoupled_translation',
            stage_g22_shadow_mode=self.shadow_mode,
            stage_g22_weight_b_override=self.weight_b_override,
            stage_g22_deadband_vel=self.deadband_vel_m_s,
            stage_g22_deadband_acc=self.deadband_acc_m_s2,
            attitude_stabilization='native LADRC+Base SO3 feedforward; identical to original baseline',
            translation_mode='Shadow Mode (calculated and logged; zero actuator dispatch)' if self.shadow_mode else 'Active 6-DOF'
        )
        return d

    def console_plan(self):
        mode_str = "SHADOW_MODE (XYZ calculated but NOT dispatched)" if self.shadow_mode else "ACTIVE_MODE (XYZ dispatched)"
        w_str = f"weight_B={self.weight_b_override}" if self.weight_b_override is not None else "weight_B=dynamic_variance"
        return f"STAGE_G22 source={self.source.kind} {mode_str}; {w_str}; original LADRC/PID/UART/limits; no HOME\nINITIAL_POSITIONS_STEPS: {slider_to_steps(self.initial_q, self.geometry).tolist()}"

