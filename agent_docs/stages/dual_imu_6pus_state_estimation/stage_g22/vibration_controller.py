"""Stage G2.2 Active Vibration Suppression Controller (Offline & Shadow Mode).

Implements:
1. Band-limited Base IMU acceleration feedforward (no position double-integration drift).
2. Platform IMU inertial acceleration feedback (Skyhook damping / virtual mass).
3. 6PUS kinematic mapping from task acceleration/velocity to joint space.
4. Coordination with attitude-priority seed.
"""
import bootstrap22
import numpy as np
from pus6_kinematics import Analytical6PusKinematics

class BandlimitedInertialFeedforward:
    """Causal 2nd-order bandpass filter mapping acceleration to bounded velocity compensation.
    
    Transfer function: G(s) = - s / (s^2 + 2*zeta*wn*s + wn^2)
    DC gain: G(0) = 0 (strictly zero drift, no DC offset).
    High-frequency roll-off: ~ 1/s.
    """
    def __init__(self, f_center=1.5, bandwidth=1.0, dt=0.005):
        self.dt = dt
        self.wn = 2 * np.pi * f_center
        # zeta determined by Q = f_center / bandwidth = 1 / (2*zeta)
        Q = max(f_center / max(bandwidth, 0.1), 0.5)
        self.zeta = 1.0 / (2.0 * Q)
        
        # State-space realization:
        # \dot{x}_1 = x_2
        # \dot{x}_2 = -wn^2 x_1 - 2*zeta*wn x_2 + u
        # y = - x_2
        self.x1 = np.zeros(3)
        self.x2 = np.zeros(3)

    def update(self, a_base):
        """Update filter with Base mechanical origin acceleration (3D vector)."""
        u = np.asarray(a_base, dtype=float)
        dx1 = self.x2
        dx2 = - (self.wn ** 2) * self.x1 - (2.0 * self.zeta * self.wn) * self.x2 + u
        
        # Forward Euler integration for causality
        self.x1 += dx1 * self.dt
        self.x2 += dx2 * self.dt
        
        # Output is bounded compensation velocity
        v_comp = - self.x2
        return v_comp

    def reset(self):
        self.x1[:] = 0.0
        self.x2[:] = 0.0


class InertialSkyhookDamping:
    """Platform IMU acceleration feedback providing active damping without absolute world position.
    
    y = - K_d * HighPass(a_plat)
    """
    def __init__(self, kd=0.05, f_cutoff=0.5, dt=0.005):
        self.kd = kd
        self.dt = dt
        self.rc = 1.0 / (2.0 * np.pi * max(f_cutoff, 0.1))
        self.alpha = self.rc / (self.rc + self.dt)
        self.prev_in = np.zeros(3)
        self.prev_out = np.zeros(3)

    def update(self, a_platform):
        u = np.asarray(a_platform, dtype=float)
        # 1st-order highpass filter to remove DC gravity/sensor bias
        out = self.alpha * (self.prev_out + u - self.prev_in)
        self.prev_in = u.copy()
        self.prev_out = out.copy()
        
        # Damping corrective task force / velocity
        v_damp = - self.kd * out
        return v_damp

    def reset(self):
        self.prev_in[:] = 0.0
        self.prev_out[:] = 0.0


class DecoupledInertialController:
    """Unified Stage G2.2 active vibration suppression controller."""
    def __init__(self, kin=None, dt=0.005, f_center=1.5, bandwidth=1.0, kd_skyhook=0.02, vmax=0.015):
        self.kin = kin or Analytical6PusKinematics()
        self.dt = dt
        self.vmax = vmax
        self.ff = BandlimitedInertialFeedforward(f_center=f_center, bandwidth=bandwidth, dt=dt)
        self.fb = InertialSkyhookDamping(kd=kd_skyhook, f_cutoff=0.5, dt=dt)

    def compute(self, a_base_origin, a_plat_origin, current_pose, current_q):
        """Compute task-space velocity and mapped joint-space velocity adjustments."""
        # 1. Base disturbance feedforward
        v_ff = self.ff.update(a_base_origin)
        
        # 2. Platform inertial feedback
        v_fb = self.fb.update(a_plat_origin)
        
        # Combined task-space translational velocity command
        v_task_trans = v_ff + v_fb
        
        # Clamp task velocity norm
        speed = np.linalg.norm(v_task_trans)
        if speed > self.vmax:
            v_task_trans = (v_task_trans / speed) * self.vmax
            
        # 3. Kinematic mapping using analytical Jacobian
        # J_inv maps task twist [v, w] to actuator velocities dq
        task_twist = np.r_[v_task_trans, [0.0, 0.0, 0.0]]
        # Numerical Jacobian around current pose
        q0 = self.kin.inverse_kinematics(current_pose)
        eps = 1e-5
        J = np.zeros((6, 6))
        for i in range(6):
            pose_p = current_pose.copy()
            pose_p[i] += eps
            qp = self.kin.inverse_kinematics(pose_p)
            J[:, i] = (np.array(qp) - np.array(q0)) / eps
            
        dq_cmd = J @ task_twist
        
        # Clamp joint speed
        max_dq = np.max(np.abs(dq_cmd))
        if max_dq > self.vmax:
            dq_cmd = (dq_cmd / max_dq) * self.vmax
            
        return {
            "v_ff": v_ff,
            "v_fb": v_fb,
            "v_task_trans": v_task_trans,
            "dq_cmd": dq_cmd,
            "speed": speed
        }

    def reset(self):
        self.ff.reset()
        self.fb.reset()
