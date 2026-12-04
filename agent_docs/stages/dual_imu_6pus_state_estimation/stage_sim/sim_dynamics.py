"""Stage Sim: 6PUS Realistic Multi-Body Dynamics and Actuator Model."""
import bootstrap_sim
import numpy as np
from scipy.spatial.transform import Rotation
from pus6_kinematics import Analytical6PusKinematics

G_W = np.array([0.0, 0.0, -9.80665])

class SixPusDynamics:
    """Physics model of the 6PUS parallel manipulator including Base compliance and pusher reaction forces."""
    def __init__(
        self,
        dt=0.001,
        mass_base=1.2,
        mass_platform=1.5,
        hand_stiffness=500.0,
        hand_damping=50.0,
        actuator_tau=0.25,
        actuator_deadband_steps=2.0,
        vmax=0.015,
        amax=0.050,
        kin=None
    ):
        self.dt = dt
        self.M_B = float(mass_base)
        self.M_P = float(mass_platform)
        self.K_hand = float(hand_stiffness)
        self.B_hand = float(hand_damping)
        self.tau_m = float(actuator_tau)
        self.deadband = float(actuator_deadband_steps) * 25e-6
        self.vmax = float(vmax)
        self.amax = float(amax)
        
        self.kin = kin or Analytical6PusKinematics()
        
        # Stroke bounds in meters (200..1800 steps, 25um/step, nominal 1000 steps = 0.050m)
        self.stroke_min = 0.050 + (200 - 1000) * 25e-6   # 0.030 m
        self.stroke_max = 0.050 + (1800 - 1000) * 25e-6  # 0.070 m
        self.nominal_q = np.full(6, 0.050)
        
        # State variables
        self.reset()

    def reset(self):
        # Base state in World
        self.p_B = np.zeros(3)
        self.v_B = np.zeros(3)
        self.a_B = np.zeros(3)
        self.R_B = np.eye(3)
        self.omega_B = np.zeros(3)
        self.alpha_B = np.zeros(3)
        
        # Actuator physical state
        self.q = self.nominal_q.copy()
        self.q_dot = np.zeros(6)
        self.q_ddot = np.zeros(6)
        self.q_cmd = self.nominal_q.copy()
        
        # Platform state in World
        fk_nom = self.kin.forward_kinematics(self.q)
        self.r_BP = np.array(fk_nom[:3])
        self.R_BP = Rotation.from_euler('xyz', fk_nom[3:]).as_matrix()
        
        self.p_P = self.p_B + self.R_B @ self.r_BP
        self.v_P = np.zeros(3)
        self.a_P = np.zeros(3)
        self.R_P = self.R_B @ self.R_BP
        self.omega_P = np.zeros(3)
        self.alpha_P = np.zeros(3)
        
        # Reaction forces
        self.F_reaction_on_base = np.zeros(3)
        self.v_rel_B = np.zeros(3)
        self.prev_v_rel_B = np.zeros(3)
        self.prev_v_P = np.zeros(3)
        self.time = 0.0

    def step(self, q_cmd, f_ext_base=None, torque_ext_base=None, prescribed_base=None):
        """Advance physical simulation by dt."""
        if f_ext_base is None:
            f_ext_base = np.zeros(3)
        if torque_ext_base is None:
            torque_ext_base = np.zeros(3)
            
        f_ext_base = np.asarray(f_ext_base, dtype=float)
        torque_ext_base = np.asarray(torque_ext_base, dtype=float)
        
        # 1. Actuator dynamics: 1st-order lag with rate and acceleration limits
        target_q = np.clip(np.asarray(q_cmd, dtype=float), self.stroke_min, self.stroke_max)
        q_err = target_q - self.q
        
        # Actuator friction / stiction deadband
        if self.deadband > 0.0:
            eff_err = np.where(np.abs(q_err) < self.deadband, 0.0, q_err - np.sign(q_err) * self.deadband)
        else:
            eff_err = q_err
            
        des_q_dot = eff_err / max(self.tau_m, 1e-4)
        des_q_dot = np.clip(des_q_dot, -self.vmax, self.vmax)
        
        des_q_ddot = (des_q_dot - self.q_dot) / self.dt
        des_q_ddot = np.clip(des_q_ddot, -self.amax, self.amax)
        
        self.q_ddot = des_q_ddot
        self.q_dot += self.q_ddot * self.dt
        self.q += self.q_dot * self.dt
        self.q = np.clip(self.q, self.stroke_min, self.stroke_max)
        
        # 2. Kinematics of platform relative to base
        fk = self.kin.forward_kinematics(self.q)
        new_r_BP = np.array(fk[:3])
        new_R_BP = Rotation.from_euler('xyz', fk[3:]).as_matrix()
        
        # Numerical Jacobian around current state
        eps = 1e-5
        J = np.zeros((6, 6))
        for j in range(6):
            pose_eps = np.array(fk).copy()
            pose_eps[j] += eps
            q_eps = np.array(self.kin.inverse_kinematics(pose_eps))
            J[:, j] = (q_eps - self.q) / eps
            
        # Task relative twist [v_rel, omega_rel] = J_inv @ q_dot
        try:
            J_inv = np.linalg.pinv(J)
            rel_twist = J_inv @ self.q_dot
            v_rel_B = rel_twist[:3]
            omega_rel_B = rel_twist[3:]
        except Exception:
            v_rel_B = (new_r_BP - self.r_BP) / self.dt
            omega_rel_B = np.zeros(3)
            
        self.r_BP = new_r_BP
        self.R_BP = new_R_BP
        
        # 3. Platform acceleration calculation & Reaction force on Base (Newton's 3rd Law)
        a_rel_B = (v_rel_B - self.prev_v_rel_B) / max(self.dt, 1e-4)
        self.prev_v_rel_B = v_rel_B.copy()
        self.v_rel_B = v_rel_B.copy()
        
        # Pusher reaction force pushing base when platform accelerates:
        # F_reac_on_B = - M_P * a_rel_W
        # When actuators push platform forward, base gets pushed backward
        self.F_reaction_on_base = - self.M_P * (self.R_B @ (a_rel_B + 2.0 * np.cross(self.omega_B, v_rel_B)))
        
        # 4. Base dynamics: Hand compliance + External disturbance + Reaction force (or Prescribed Motion)
        if prescribed_base is not None:
            if "p_B" in prescribed_base:
                self.p_B = np.asarray(prescribed_base["p_B"], dtype=float)
            if "v_B" in prescribed_base:
                self.v_B = np.asarray(prescribed_base["v_B"], dtype=float)
            if "a_B" in prescribed_base:
                self.a_B = np.asarray(prescribed_base["a_B"], dtype=float)
            if "R_B" in prescribed_base:
                self.R_B = np.asarray(prescribed_base["R_B"], dtype=float)
            if "omega_B" in prescribed_base:
                self.omega_B = np.asarray(prescribed_base["omega_B"], dtype=float)
            if "alpha_B" in prescribed_base:
                self.alpha_B = np.asarray(prescribed_base["alpha_B"], dtype=float)
        else:
            F_hand = - self.K_hand * self.p_B - self.B_hand * self.v_B
            F_total_B = f_ext_base + F_hand + self.F_reaction_on_base
            
            self.a_B = F_total_B / self.M_B
            self.v_B += self.a_B * self.dt
            self.p_B += self.v_B * self.dt
            
            # Base rotation dynamics
            tau_hand = - 0.2 * self.K_hand * Rotation.from_matrix(self.R_B).as_rotvec() - 0.2 * self.B_hand * self.omega_B
            self.alpha_B = (torque_ext_base + tau_hand) / (0.05 * self.M_B) # approx inertia
            self.omega_B += self.alpha_B * self.dt
            self.R_B = self.R_B @ Rotation.from_rotvec(self.omega_B * self.dt).as_matrix()
        
        # 5. Platform absolute motion
        self.p_P = self.p_B + self.R_B @ self.r_BP
        self.v_P = self.v_B + self.R_B @ (v_rel_B + np.cross(self.omega_B, self.r_BP))
        self.R_P = self.R_B @ self.R_BP
        self.omega_P = self.omega_B + self.R_B @ omega_rel_B
        
        # Numerical acceleration of platform
        self.a_P = (self.v_P - self.prev_v_P) / max(self.dt, 1e-4)
        self.prev_v_P = self.v_P.copy()
        
        self.time += self.dt
        
        return {
            "time": self.time,
            "p_B": self.p_B.copy(),
            "v_B": self.v_B.copy(),
            "a_B": self.a_B.copy(),
            "R_B": self.R_B.copy(),
            "omega_B": self.omega_B.copy(),
            "alpha_B": self.alpha_B.copy(),
            "p_P": self.p_P.copy(),
            "v_P": self.v_P.copy(),
            "a_P": self.a_P.copy(),
            "R_P": self.R_P.copy(),
            "omega_P": self.omega_P.copy(),
            "q": self.q.copy(),
            "q_dot": self.q_dot.copy(),
            "F_reaction": self.F_reaction_on_base.copy()
        }
