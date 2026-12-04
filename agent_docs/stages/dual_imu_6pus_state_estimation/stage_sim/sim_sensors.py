"""Stage Sim: Realistic Dual IMU (200Hz) and Encoder (50Hz) Sensor Simulation."""
import bootstrap_sim
import numpy as np
from scipy.spatial.transform import Rotation
from collections import deque

G_W = np.array([0.0, 0.0, -9.80665])

class SensorSuite:
    """Simulates Dual-IMU at 200Hz and 6-Axis Encoders at 50Hz with noise, delay, and quantization."""
    def __init__(
        self,
        dt_sim=0.001,
        rate_imu_hz=200.0,
        rate_encoder_hz=50.0,
        acc_noise_std=0.005,
        gyro_noise_std=0.0008,
        encoder_delay_s=0.015,
        seed=42
    ):
        self.dt_sim = dt_sim
        self.period_imu = 1.0 / rate_imu_hz
        self.period_encoder = 1.0 / rate_encoder_hz
        self.acc_std = float(acc_noise_std)
        self.gyro_std = float(gyro_noise_std)
        self.encoder_delay_s = float(encoder_delay_s)
        self.rng = np.random.RandomState(seed)
        
        # Real extrinsics from calibration file
        self.C_B = Rotation.from_euler('z', 90, degrees=True).as_matrix()
        self.l_B = np.array([0.0020, 0.0007, -0.0020])
        self.C_P = Rotation.from_euler('z', 90, degrees=True).as_matrix()
        self.l_P = np.array([-0.0004, 0.0024, 0.0207])
        
        # Biases (slow random walk or static)
        self.ba_B = np.array([0.010, -0.015, 0.005])
        self.bg_B = np.array([0.0002, -0.0001, 0.0003])
        self.ba_P = np.array([-0.008, 0.012, -0.006])
        self.bg_P = np.array([-0.0001, 0.0002, -0.0001])
        
        # Scheduling clocks
        self.t_last_imu = -1.0
        self.t_last_encoder = -1.0
        
        # Delay queues for encoders
        self.encoder_queue = deque()
        self.last_valid_encoder = {
            "steps": np.full(6, 1000, dtype=int),
            "q_m": np.full(6, 0.050)
        }

    def sample(self, t, sim_state):
        """Called at high physics rate (1000Hz). Returns new packets when ready."""
        new_imu = False
        new_encoder = False
        imu_packet = None
        encoder_packet = None
        
        # 1. IMU Sampling (200Hz)
        if t - self.t_last_imu >= self.period_imu - 1e-6:
            self.t_last_imu = t
            new_imu = True
            
            # Base IMU acceleration at sensor link
            a_IB_W = sim_state["a_B"] + sim_state["R_B"] @ (
                np.cross(sim_state["alpha_B"], self.l_B) +
                np.cross(sim_state["omega_B"], np.cross(sim_state["omega_B"], self.l_B))
            )
            # Specific force in sensor frame
            f_IB_sensor = self.C_B.T @ (sim_state["R_B"].T @ (a_IB_W - G_W)) + self.ba_B + self.rng.randn(3) * self.acc_std
            omega_IB_sensor = self.C_B.T @ sim_state["omega_B"] + self.bg_B + self.rng.randn(3) * self.gyro_std
            q_B = Rotation.from_matrix(sim_state["R_B"] @ self.C_B).as_quat()
            
            # Platform IMU acceleration at sensor link
            alpha_P = (sim_state["alpha_B"]) # approximate
            a_IP_W = sim_state["a_P"] + sim_state["R_P"] @ (
                np.cross(alpha_P, self.l_P) +
                np.cross(sim_state["omega_P"], np.cross(sim_state["omega_P"], self.l_P))
            )
            f_IP_sensor = self.C_P.T @ (sim_state["R_P"].T @ (a_IP_W - G_W)) + self.ba_P + self.rng.randn(3) * self.acc_std
            omega_IP_sensor = self.C_P.T @ sim_state["omega_P"] + self.bg_P + self.rng.randn(3) * self.gyro_std
            q_P = Rotation.from_matrix(sim_state["R_P"] @ self.C_P).as_quat()
            
            imu_packet = {
                "t": t,
                "base": {
                    "acc": f_IB_sensor,
                    "gyro": omega_IB_sensor,
                    "q_xyzw": q_B
                },
                "platform": {
                    "acc": f_IP_sensor,
                    "gyro": omega_IP_sensor,
                    "q_xyzw": q_P
                }
            }
            
        # 2. Encoder Sampling (50Hz) with 25um quantization and delay
        if t - self.t_last_encoder >= self.period_encoder - 1e-6:
            self.t_last_encoder = t
            raw_q = sim_state["q"].copy()
            # 25um quantization
            steps = np.rint(1000 + (raw_q - 0.050) / 25e-6).astype(int)
            q_quantized = 0.050 + (steps - 1000) * 25e-6
            
            # Push into delay queue
            deliver_time = t + self.encoder_delay_s
            self.encoder_queue.append((deliver_time, {
                "t_sampled": t,
                "steps": steps,
                "q_m": q_quantized
            }))
            
        # Deliver delayed encoder packets
        while self.encoder_queue and self.encoder_queue[0][0] <= t:
            _, delayed_enc = self.encoder_queue.popleft()
            self.last_valid_encoder = delayed_enc
            new_encoder = True
            encoder_packet = delayed_enc
            
        return {
            "has_new_imu": new_imu,
            "imu": imu_packet,
            "has_new_encoder": new_encoder,
            "encoder": encoder_packet,
            "latest_encoder": self.last_valid_encoder
        }
