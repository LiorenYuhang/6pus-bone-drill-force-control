"""V4 relative-heading observer, isolated from all hardware entry points."""
from dataclasses import dataclass
import math

import numpy as np
from scipy.spatial.transform import Rotation

from feedback import DualGyro


@dataclass(frozen=True)
class HeadingParameters:
    anchor_time_s: float = 5.0
    offset_time_s: float = 2.0
    relative_motion_scale_rad_s: float = math.radians(2.0)


def correct_heading(predicted, raw_anchor, offset, dt, rate_norm, settings):
    """Split relative heading innovation between attitude and an FK offset."""
    tilt_anchor = Rotation.from_rotvec([0.,0.,-offset])*raw_anchor
    innovation = (tilt_anchor*predicted.inv()).as_rotvec()
    motion_weight = rate_norm**2/(rate_norm**2+settings.relative_motion_scale_rad_s**2)
    offset += -math.expm1(-dt/settings.offset_time_s)*motion_weight*innovation[2]
    corrected = Rotation.from_rotvec([0.,0.,-offset])*raw_anchor
    residual = (corrected*predicted.inv()).as_rotvec()
    # Keep the original strong roll/pitch geometry constraint and a finite,
    # bandwidth-limited heading constraint on the same SO(3) state.
    residual[2] *= -math.expm1(-dt/settings.anchor_time_s)
    return Rotation.from_rotvec(residual)*predicted, corrected, offset


class DualGyroV4(DualGyro):
    def __init__(self, calibration, geometry, settings=HeadingParameters()):
        super().__init__(calibration,geometry)
        self.settings=settings
        self.heading_offset=0.
        self.last_anchor_ns=None
        self.anchor_info=None

    def set_quiet_gyro_bias(self, measured):
        """Apply a completed stationary-session calibration prospectively."""
        for side in ('B','P'):
            old=self.bias[side]
            new=np.asarray(measured[side],dtype=float)
            if new.shape!=(3,) or not np.isfinite(new).all():
                raise ValueError('finite three-axis quiet gyro bias required')
            if side in self.gyros:
                stamp,body=self.gyros[side]
                self.gyros[side]=(stamp,body+self.mount[side]@(old-new))
            self.bias[side]=new

    def joint(self, now, cycle, steps, rx, faults):
        # Preview propagation without mutating rejected-input behavior in
        # DualGyro.joint. The two gyro actions are in different body frames.
        predicted=None
        if self.rotation is not None and now>=self.state_ns and self._gyro_ready(now):
            dt=(now-self.state_ns)*1e-9
            b,p=(self.gyros[s][1] for s in ('B','P'))
            predicted=Rotation.from_rotvec(-dt*b)*Rotation.from_matrix(self.rotation)*Rotation.from_rotvec(dt*p)
        super().joint(now,cycle,steps,rx,faults)
        if self.rotation is None:
            self.anchor_info=None
            self.last_anchor_ns=None
            return
        raw=Rotation.from_matrix(self.rotation)
        corrected=Rotation.from_rotvec([0.,0.,-self.heading_offset])*raw
        applied=corrected
        if predicted is not None and self.last_anchor_ns is not None:
            dt=(now-self.last_anchor_ns)*1e-9
            b,p=(self.gyros[s][1] for s in ('B','P'))
            rate=np.linalg.norm(predicted.apply(p)-b)
            applied,corrected,self.heading_offset=correct_heading(predicted,raw,self.heading_offset,dt,rate,self.settings)
        self.rotation=applied.as_matrix()
        self.last_anchor_ns=now
        self.anchor_info=dict(raw_r_bp=raw.as_matrix(),corrected_r_bp=corrected.as_matrix(),
            applied_r_bp=self.rotation,predicted_r_bp=predicted.as_matrix() if predicted is not None else None,
            yaw_anchor_offset_rad=self.heading_offset)
