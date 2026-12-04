"""A08.4 opt-in fixed-XYZ policy; keep the native Real-1 interlocks."""
import numpy as np
from step1_shadow_plan import Real1Step1ShadowPlan


class FixedShadowPlan(Real1Step1ShadowPlan):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.governor.fixed_shadow_translation = True

    def target(self, phase, elapsed_s):
        pose, q = super().target(phase, elapsed_s)
        if phase in ("runout", "final_hold"):
            error = float(np.max(np.abs(pose[:3] - self.initial_pose[:3])))
            if error > 1e-12:
                raise RuntimeError(f"HARD SHADOW VIOLATION: dispatched translation deviated from p0 by {error:.3e} m")
        return pose, q
