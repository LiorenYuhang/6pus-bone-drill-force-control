"""Filter and independent visual-reference contracts. No camera or ROS runtime."""
from dataclasses import dataclass, field, asdict
from enum import Enum
from typing import Optional
import numpy as np


class StateQuality(str, Enum):
    NORMAL = 'normal'
    INITIALIZING = 'initializing'
    MISSING_PROPAGATION = 'missing_propagation'
    DEGRADED = 'degraded'
    FAILED = 'failed'


def rotation(value):
    r = np.asarray(value, dtype=float)
    if r.shape != (3, 3) or not np.isfinite(r).all() or not np.allclose(r.T@r, np.eye(3), atol=1e-7) or not np.isclose(np.linalg.det(r), 1., atol=1e-7):
        raise ValueError('proper SO(3) rotation required')
    return r


def transform(value):
    t = np.asarray(value, dtype=float)
    if t.shape != (4, 4) or not np.isfinite(t).all() or not np.allclose(t[3], [0, 0, 0, 1], atol=1e-10):
        raise ValueError('finite SE(3) transform required')
    rotation(t[:3, :3])
    return t


@dataclass
class UnifiedState:
    """T_AB maps B to A; r_BP is P origin in B; omega_rel is spatial in B.

    covariance order: [delta_r_B, delta_theta_B, delta_rdot_B, delta_omega_B].
    rdot is coordinate derivative of r in B, not transport/world velocity.
    Missing vectors/covariance are None, never zero-valued pseudo-observations.
    publish_stamp is actual offline computation host time, not estimated online latency.
    """
    state_stamp: int
    publish_stamp: int
    r_BP_m: Optional[np.ndarray]
    R_BP: Optional[np.ndarray]
    rdot_BP_m_s: Optional[np.ndarray] = None
    omega_rel_B_rad_s: Optional[np.ndarray] = None
    covariance: Optional[np.ndarray] = None
    data_age: dict = field(default_factory=dict)
    quality: StateQuality = StateQuality.INITIALIZING
    measurement_validity: dict = field(default_factory=dict)
    source: str = 'kinematic_derived_baseline_not_independent_measurement'
    timestamp_basis: str = 'host_monotonic_ns'

    def __post_init__(self):
        if not isinstance(self.state_stamp, int) or self.state_stamp < 0 or not isinstance(self.publish_stamp, int) or self.publish_stamp < 0:
            raise ValueError('nonnegative integer nanosecond stamps required')
        self.quality = StateQuality(self.quality)
        if self.R_BP is not None:
            self.R_BP = rotation(self.R_BP)
        for name in ('r_BP_m', 'rdot_BP_m_s', 'omega_rel_B_rad_s'):
            v = getattr(self, name)
            if v is not None:
                v = np.asarray(v, dtype=float)
                if v.shape != (3,) or not np.isfinite(v).all():
                    raise ValueError(name+' requires three finite values or None')
                setattr(self, name, v)
        if self.covariance is not None:
            c = np.asarray(self.covariance, dtype=float)
            if c.shape != (12, 12) or not np.isfinite(c).all() or not np.allclose(c, c.T) or np.linalg.eigvalsh(c).min() < -1e-12:
                raise ValueError('symmetric positive semidefinite 12x12 covariance required')
            self.covariance = c

    def to_dict(self):
        return serializable(asdict(self))


def serializable(value):
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.generic):
        return value.item()
    if isinstance(value, Enum):
        return value.value
    if isinstance(value, dict):
        return {k: serializable(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [serializable(v) for v in value]
    return value


@dataclass
class VisualReference:
    """D435i RGB/PnP reference, excluded from E0 fitting and fusion.

    T_CB and T_CP map mechanical B and P coordinates to optical camera C.
    T_BP = inv(T_CB) @ T_CP. Camera axes: +x right, +y down, +z forward.
    Separate tag-to-body extrinsics must already be applied by the future producer.
    camera_timestamp is seconds in the named device clock, not host monotonic time.
    Depth is auxiliary; RealSense IMU is not an input of this contract.
    """
    camera_timestamp: float
    host_monotonic_ns: int
    T_CB: Optional[np.ndarray]
    T_CP: Optional[np.ndarray]
    T_BP: Optional[np.ndarray] = None
    reprojection_error: dict = field(default_factory=dict)  # base/platform RGB pixels
    detection_quality: dict = field(default_factory=dict)  # tag IDs, corners, occlusion, ambiguity
    validity: bool = False
    calibration_id: str = 'unavailable'
    camera_clock: str = 'device_seconds_unmapped'
    reference_role: str = 'independent_evaluation_only'

    def __post_init__(self):
        if not np.isfinite(self.camera_timestamp) or self.host_monotonic_ns < 0:
            raise ValueError('valid camera and host timestamps required')
        if self.validity:
            if self.T_CB is None or self.T_CP is None:
                raise ValueError('both rigid bodies required for a valid relative reference')
            self.T_CB, self.T_CP = transform(self.T_CB), transform(self.T_CP)
            derived = np.linalg.inv(self.T_CB)@self.T_CP
            if self.T_BP is not None and not np.allclose(transform(self.T_BP), derived, atol=1e-8):
                raise ValueError('T_BP inconsistent with inv(T_CB) @ T_CP')
            self.T_BP = derived
        elif self.T_BP is not None:
            raise ValueError('invalid detection must not claim a valid relative pose')

    def to_dict(self):
        return serializable(asdict(self))
