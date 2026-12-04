"""Task-space reference augmentation. Output is a pose for the existing Force IK."""
from dataclasses import dataclass

import numpy as np
from scipy.spatial.transform import Rotation


@dataclass(frozen=True)
class Gains:
    position_ff: float
    position_p: float
    rotation_p: float
    linear_d_s: float = 0.
    angular_d_s: float = 0.
    rate_cutoff_hz: float = 6.


def limit(x, radius):
    return x * min(1., radius / max(1.e-15, np.linalg.norm(x)))


class TaskReference:
    """Hold a startup world-aligned Base-to-Platform vector and a world rotation."""

    def __init__(self, gains, position_world, rotation_world, dt):
        self.g = gains
        self.position0 = np.asarray(position_world).copy()
        self.rotation0 = rotation_world
        self.alpha = -np.expm1(-2*np.pi*gains.rate_cutoff_hz*dt)
        self.rate = np.zeros(6)

    def propose(self, baseline, base, platform, position_bp, velocity_bp, omega_base, omega_world):
        g = self.g
        position_world = base.apply(position_bp)
        linear_world = base.apply(velocity_bp + np.cross(omega_base, position_bp))
        self.rate += self.alpha * (np.r_[linear_world, omega_world] - self.rate)
        e_p = self.position0 - position_world
        e_r = (self.rotation0 * platform.inv()).as_rotvec()
        p_ff = base.inv().apply(self.position0)
        dp = g.position_ff*(p_ff-baseline[:3]) + base.inv().apply(g.position_p*e_p-g.linear_d_s*self.rate[:3])
        dr = g.rotation_p*e_r - g.angular_d_s*self.rate[3:]
        p = baseline[:3] + limit(dp, .025)
        rotation = base.inv()*Rotation.from_rotvec(limit(dr, np.deg2rad(6.)))*base*Rotation.from_euler('xyz', baseline[3:])
        return np.r_[p, rotation.as_euler('xyz')], np.r_[e_p, e_r], np.r_[linear_world, omega_world]


def project_to_stroke(kinematics, base_pose, desired, offset, low, high):
    """Admit full reference if feasible, otherwise shorten the pose increment."""
    def solution(pose):
        x = np.asarray(kinematics.inverse_kinematics(pose)) + offset
        return x if np.isfinite(x).all() and np.all((low <= x) & (x <= high)) else None

    from pus6_kinematics.kinematics_interface import KinematicsError
    try:
        target = solution(desired)
        if target is not None:
            return desired, target, 1.
    except KinematicsError:
        pass
    base_target = solution(base_pose)
    if base_target is None:
        raise ValueError('retained attitude reference outside configured slider stroke')
    left = Rotation.from_euler('xyz', base_pose[3:])
    increment = (Rotation.from_euler('xyz', desired[3:])*left.inv()).as_rotvec()
    lo, hi = 0., 1.
    pose, target = base_pose, base_target
    for _ in range(12):
        scale = (lo+hi)/2
        candidate = np.r_[base_pose[:3]+scale*(desired[:3]-base_pose[:3]),
                          (Rotation.from_rotvec(scale*increment)*left).as_euler('xyz')]
        try:
            value = solution(candidate)
        except KinematicsError:
            value = None
        if value is None:
            hi = scale
        else:
            lo, pose, target = scale, candidate, value
    return pose, target, lo
