"""Stage Sim: Control Algorithms Library.

Contains:
1. ForceAttitudeController: Original Force LADRC 3-axis attitude baseline.
2. G21ReproductionController: Historical G2.1 scheme that reproduces the 0.20 Hz self-oscillation.
3. SingleAxisVibrationController: Bandlimited FF + Skyhook FB along a single axis.
4. XYZVibrationController: 3-axis decoupled vibration suppression.
5. Full6DofController: Integrated 6-DoF attitude + translation active stabilization.
"""
import bootstrap_sim
import numpy as np
from scipy.spatial.transform import Rotation
from pus6_kinematics import Analytical6PusKinematics
try:
    from j13_ladrc import FirstOrderLadrcChannel
except ImportError:
    FirstOrderLadrcChannel = None

G_STANDARD = 9.80665

class ThreeAxisLadrcSim:
    """Discrete Linear Active Disturbance Rejection Controller matching Force project."""
    def __init__(self, b0, omega_c, omega_o, u_limit_rad, dt=0.02):
        self.b0 = np.asarray(b0, dtype=float)
        self.wc = np.asarray(omega_c, dtype=float)
        self.wo = np.asarray(omega_o, dtype=float)
        self.u_limit = np.asarray(u_limit_rad, dtype=float)
        self.dt = dt
        self.channels = [
            FirstOrderLadrcChannel(
                b0=float(self.b0[i]),
                omega_c=float(self.wc[i]),
                omega_o=float(self.wo[i]),
                u_limit=float(self.u_limit[i]),
                nominal_dt=dt
            ) for i in range(3)
        ] if FirstOrderLadrcChannel else None
        self.reset()

    def reset(self):
        self.z1 = np.zeros(3) # estimated angle
        self.z2 = np.zeros(3) # estimated total disturbance
        self.prev_u = np.zeros(3)
        if hasattr(self, "channels") and self.channels:
            for ch in self.channels:
                ch.reset()

    def step(self, y_err, u_prior, dt=None):
        """Observer update and control law matching Force J13 LESO exactly."""
        if dt is None:
            dt = self.dt
            
        if self.channels:
            u_sat = np.zeros(3)
            for i in range(3):
                u_val, z1_val, z2_val, _, _ = self.channels[i].step(
                    measurement=float(y_err[i]),
                    actual_previous_input=float(u_prior[i]),
                    dt=float(dt)
                )
                u_sat[i] = u_val
                self.z1[i] = z1_val
                self.z2[i] = z2_val
            self.prev_u = u_sat.copy()
            return u_sat
            
        beta1 = 2.0 * self.wo
        beta2 = self.wo ** 2
        
        # Fallback continuous-approximation LESO update
        e = self.z1 - y_err
        dz1 = self.z2 - beta1 * e + self.b0 * u_prior
        dz2 = - beta2 * e
        
        self.z1 += dz1 * dt
        self.z2 += dz2 * dt
        
        u0 = - self.wc * y_err
        u_raw = (u0 - self.z2) / self.b0
        u_sat = np.clip(u_raw, -self.u_limit, self.u_limit)
        self.prev_u = u_sat.copy()
        return u_sat


class ForceAttitudeController:
    """Exact reproduction of the original Force Mode 3 attitude baseline."""
    def __init__(self, kin=None):
        self.kin = kin or Analytical6PusKinematics()
        # Original Force parameters from mode3_dual_imu.yaml
        b0 = [20.0, 10.0, 6.0]
        wc = [0.8, 1.0, 0.25]
        wo = [2.5, 4.0, 1.2]
        u_lim = np.deg2rad([0.5, 0.5, 0.5])
        self.ladrc = ThreeAxisLadrcSim(b0, wc, wo, u_lim, dt=0.02)
        
        # Mount rotation
        self.C = Rotation.from_euler('z', 90, degrees=True).as_matrix()
        self.p0 = np.array([0.0, 0.0, 0.13257]) # nominal neutral height
        self.R0 = np.eye(3)
        self.qb0 = None
        self.qp0 = None
        self.last_target_q = np.full(6, 0.050)
        self.last_cmd_rpy = np.zeros(3)

    def capture(self, q_base, q_plat):
        self.qb0 = np.asarray(q_base, dtype=float)
        self.qp0 = np.asarray(q_plat, dtype=float)
        self.ladrc.reset()

    def update(self, q_base, q_plat, dt=0.02):
        if self.qb0 is None:
            self.capture(q_base, q_plat)
            return self.last_target_q.copy()
            
        # 1. Base relative orientation in mechanical frame
        R_b_raw = Rotation.from_quat(q_base) * Rotation.from_quat(self.qb0).inv()
        R_b = self.C @ R_b_raw.as_matrix() @ self.C.T
        
        # 2. Platform relative orientation in mechanical frame
        R_p_raw = Rotation.from_quat(q_plat) * Rotation.from_quat(self.qp0).inv()
        R_p = self.R0 @ (self.C @ R_p_raw.as_matrix() @ self.C.T)
        
        # Platform error in World frame
        error_R = self.R0 @ R_p.T
        error_vec = Rotation.from_matrix(error_R).as_rotvec()
        
        # 3. LADRC step
        u_w = self.ladrc.step(error_vec, self.ladrc.prev_u, dt)
        
        # 4. Command rotation
        # R_cmd = R_b^T * Exp(u_w) * R0
        R_cmd = R_b.T @ Rotation.from_rotvec(u_w).as_matrix() @ self.R0
        cmd_rpy = Rotation.from_matrix(R_cmd).as_euler('xyz')
        self.last_cmd_rpy = cmd_rpy.copy()
        
        # 5. Pose reference (Attitude only, position held strictly at p0)
        target_pose = np.r_[self.p0, cmd_rpy]
        try:
            q_target = np.array(self.kin.inverse_kinematics(target_pose))
            self.last_target_q = q_target
        except Exception:
            q_target = self.last_target_q.copy()
            
        return q_target


class G21ReproductionController(ForceAttitudeController):
    """Historical G2.1 scheme: Attitude LADRC + Washout Double-Integration Translation + TaskPD.
    
    Reproduces the 0.20 Hz self-oscillation limit cycle caused by platform-base reaction coupling.
    """
    def __init__(self, kin=None, corner_hz=0.08, kp=0.25, kd=0.025):
        super().__init__(kin=kin)
        self.w_corner = 2 * np.pi * corner_hz
        self.kp = kp
        self.kd = kd
        
        # Washout filter state for Base acceleration (3rd order highpass s/(s+w)^3)
        self.x_B = np.zeros((3, 3))
        self.x_P = np.zeros((3, 3))
        self.est_p_WB = np.zeros(3)
        self.est_v_WB = np.zeros(3)
        self.current_rel_p = self.p0.copy()

    def update_with_translation(self, q_base, q_plat, a_base_raw, a_plat_raw, enc_steps, dt=0.02):
        # 1. Attitude base command
        q_att = super().update(q_base, q_plat, dt)
        
        # 2. Extract linear accelerations (naive body frame minus gravity)
        R_b = self.C @ Rotation.from_quat(q_base).as_matrix() @ self.C.T
        f_b = self.C @ a_base_raw
        a_b_W = R_b @ f_b + np.array([0, 0, -G_STANDARD])
        
        R_p = self.C @ Rotation.from_quat(q_plat).as_matrix() @ self.C.T
        f_p = self.C @ a_plat_raw
        a_p_W = R_p @ f_p + np.array([0, 0, -G_STANDARD])
        
        # 3. Washout double integration (continuous-time approximation)
        # \dot{x}_1 = x_2 - w*x_1
        # \dot{x}_2 = x_3 - 2*w*x_2
        # \dot{x}_3 = a - 3*w*x_3
        # output position p = x_1
        self.x_B[0] += (self.x_B[1] - self.w_corner * self.x_B[0]) * dt
        self.x_B[1] += (self.x_B[2] - 2.0 * self.w_corner * self.x_B[1]) * dt
        self.x_B[2] += (a_b_W - 3.0 * self.w_corner * self.x_B[2]) * dt
        b_p = self.x_B[0]
        
        self.x_P[0] += (self.x_P[1] - self.w_corner * self.x_P[0]) * dt
        self.x_P[1] += (self.x_P[2] - 2.0 * self.w_corner * self.x_P[1]) * dt
        self.x_P[2] += (a_p_W - 3.0 * self.w_corner * self.x_P[2]) * dt
        p_p = self.x_P[0]
        
        # Forward kinematics relative displacement from encoders
        q_m = 0.050 + (np.asarray(enc_steps) - 1000) * 25e-6
        fk = self.kin.forward_kinematics(q_m)
        h_d = np.array(fk[:3]) - self.p0
        
        # Dual IMU fused estimate (50% Base, 50% Platform minus FK)
        self.est_p_WB = 0.5 * b_p + 0.5 * (p_p - h_d)
        
        # 4. TaskPD command: translate platform to counteract estimated base movement
        p_target = self.p0 - self.est_p_WB
        
        # Combined pose target
        target_pose = np.r_[p_target, self.kin.forward_kinematics(q_att)[3:]]
        try:
            q_target = np.array(self.kin.inverse_kinematics(target_pose))
        except Exception:
            q_target = q_att
            
        return q_target, self.est_p_WB.copy()


class G22WashoutReboundController(ForceAttitudeController):
    """Historical G2.2 Active Mode: Pure Base IMU Washout Filter + Return Spring.
    
    Reproduces the 'compensate right then swing left and fail to hold world origin' rebound.
    """
    def __init__(self, kin=None, corner_hz=0.08, k_spring=0.5):
        super().__init__(kin=kin)
        self.w_corner = 2 * np.pi * corner_hz
        self.k_spring = k_spring
        self.x_B = np.zeros((3, 3))
        self.est_p_WB = np.zeros(3)
        self.p_offset = np.zeros(3)

    def update_with_washout(self, q_base, q_plat, a_base_raw, enc_steps, dt=0.02):
        q_att = super().update(q_base, q_plat, dt)
        
        # World acceleration of Base
        R_b = self.C @ Rotation.from_quat(q_base).as_matrix() @ self.C.T
        f_b = self.C @ a_base_raw
        a_b_W = R_b @ f_b + np.array([0, 0, -G_STANDARD])
        
        # 3rd-order highpass washout filter
        self.x_B[0] += (self.x_B[1] - self.w_corner * self.x_B[0]) * dt
        self.x_B[1] += (self.x_B[2] - 2.0 * self.w_corner * self.x_B[1]) * dt
        self.x_B[2] += (a_b_W - 3.0 * self.w_corner * self.x_B[2]) * dt
        b_p = self.x_B[0] # reconstructed base position
        
        # Washout translation command (oppose base displacement)
        self.p_offset = - b_p
        
        target_pose = np.r_[self.p0 + self.p_offset, self.kin.forward_kinematics(q_att)[3:]]
        try:
            q_target = np.array(self.kin.inverse_kinematics(target_pose))
        except Exception:
            q_target = q_att
            
        return q_target, self.p_offset.copy()


def allocate_attitude_priority(kin, p0, p_offset, cmd_rpy, q_min=0.030, q_max=0.070, max_iter=8):
    """Bisection-based stroke allocation guaranteeing strict attitude tracking priority.
    
    Finds the largest alpha in [0, 1] such that q = IK(p0 + alpha * p_offset, cmd_rpy)
    satisfies q_min <= q_i <= q_max for all 6 actuators.
    """
    # 1. Pure attitude check (alpha = 0)
    pose_att = np.r_[p0, cmd_rpy]
    try:
        q_att = np.array(kin.inverse_kinematics(pose_att), dtype=float)
        if np.any(np.isnan(q_att)):
            raise ValueError("NaN in attitude IK")
    except Exception:
        return np.full(6, 0.050), 0.0

    # If pure attitude already exceeds actuator limits, attitude gets 100% stroke budget
    if np.any(q_att < q_min) or np.any(q_att > q_max):
        return np.clip(q_att, q_min, q_max), 0.0

    if np.all(np.abs(p_offset) < 1e-6):
        return q_att, 1.0

    # 2. Check full translation offset (alpha = 1.0)
    pose_full = np.r_[p0 + p_offset, cmd_rpy]
    try:
        q_full = np.array(kin.inverse_kinematics(pose_full), dtype=float)
        if not np.any(np.isnan(q_full)) and np.all(q_full >= q_min) and np.all(q_full <= q_max):
            return q_full, 1.0
    except Exception:
        pass

    # 3. Bisection search for maximum feasible alpha in [0, 1]
    alpha_low = 0.0
    alpha_high = 1.0
    q_best = q_att.copy()

    for _ in range(max_iter):
        alpha_mid = 0.5 * (alpha_low + alpha_high)
        pose_mid = np.r_[p0 + alpha_mid * p_offset, cmd_rpy]
        feasible = False
        try:
            q_mid = np.array(kin.inverse_kinematics(pose_mid), dtype=float)
            if not np.any(np.isnan(q_mid)) and np.all(q_mid >= q_min) and np.all(q_mid <= q_max):
                feasible = True
        except Exception:
            feasible = False

        if feasible:
            alpha_low = alpha_mid
            q_best = q_mid
        else:
            alpha_high = alpha_mid

    return q_best, alpha_low


class DecoupledVibrationController(ForceAttitudeController):
    """Stage G2.2/G2.3 Novel Controller: Bandlimited Feedforward + Skyhook Damping + Centering."""
    def __init__(self, kin=None, f_center=1.5, bandwidth=1.0, k_ff=1.0, kd_skyhook=0.03, k_center=0.1, p_limit=0.015, active_axes=(1,), q_min=0.030, q_max=0.070):
        super().__init__(kin=kin)
        self.active_axes = tuple(active_axes) # e.g. (1,) for Y only, (0,1,2) for XYZ
        
        # Per-axis parameter broadcasting
        def _to_array(val, default):
            if val is None:
                val = default
            arr = np.asarray(val, dtype=float)
            if arr.ndim == 0:
                return np.full(3, float(arr))
            return arr.copy()

        self.f_center = _to_array(f_center, 1.5)
        self.bandwidth = _to_array(bandwidth, 1.0)
        self.k_ff = _to_array(k_ff, 1.0)
        self.kd = _to_array(kd_skyhook, 0.03)
        self.k_center = _to_array(k_center, 0.1)
        self.p_limit = _to_array(p_limit, 0.015)
        self.q_min = float(q_min)
        self.q_max = float(q_max)
        
        # Bandpass filter for Base feedforward per axis
        self.wn = 2.0 * np.pi * self.f_center
        Q = np.maximum(self.f_center / np.maximum(self.bandwidth, 0.1), 0.5)
        self.zeta = 1.0 / (2.0 * Q)
        self.ff_x1 = np.zeros(3)
        self.ff_x2 = np.zeros(3)
        
        # Skyhook damping parameters
        self.hp_rc = 1.0 / (2.0 * np.pi * 0.5)
        self.prev_ap = np.zeros(3)
        self.prev_hp = np.zeros(3)
        
        # Integrated relative task position offset
        self.p_offset = np.zeros(3)
        self.alpha_allocated = 1.0

    def update_vibration(self, q_base, q_plat, a_base_origin, a_plat_origin, enc_steps, dt=0.02):
        # 1. Base attitude command
        q_att = super().update(q_base, q_plat, dt)
        
        # 2. Bandlimited Feedforward from Base Acceleration
        u_b = np.asarray(a_base_origin, dtype=float)
        dx1 = self.ff_x2
        dx2 = - (self.wn ** 2) * self.ff_x1 - (2.0 * self.zeta * self.wn) * self.ff_x2 + u_b
        self.ff_x1 += dx1 * dt
        self.ff_x2 += dx2 * dt
        v_ff = - self.k_ff * self.ff_x2
        
        # 3. Skyhook Damping from Platform Acceleration
        u_p = np.asarray(a_plat_origin, dtype=float)
        alpha = self.hp_rc / (self.hp_rc + dt)
        hp_ap = alpha * (self.prev_hp + u_p - self.prev_ap)
        self.prev_ap = u_p.copy()
        self.prev_hp = hp_ap.copy()
        v_fb = - self.kd * hp_ap
        
        # 4. Weak Centering Return (Low-frequency spring returning offset to zero)
        v_center = - self.k_center * self.p_offset
        
        # Combined translation velocity
        v_trans = v_ff + v_fb + v_center
        
        # Mask out inactive axes
        for axis in range(3):
            if axis not in self.active_axes:
                v_trans[axis] = 0.0
                self.p_offset[axis] = 0.0
                
        # Integrate task offset with per-axis anti-windup clamp
        self.p_offset += v_trans * dt
        self.p_offset = np.clip(self.p_offset, -self.p_limit, self.p_limit)
        
        # 5. Coordinated target pose with strict Attitude Priority allocation
        cmd_rpy = self.last_cmd_rpy.copy()
        q_target, self.alpha_allocated = allocate_attitude_priority(
            self.kin, self.p0, self.p_offset, cmd_rpy, self.q_min, self.q_max
        )
        if self.alpha_allocated < 1.0:
            self.p_offset *= self.alpha_allocated
            
        return q_target, self.p_offset.copy(), v_trans.copy()
