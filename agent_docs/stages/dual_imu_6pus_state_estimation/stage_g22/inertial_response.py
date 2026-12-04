"""Stage G2.2 Dual IMU Inertial Response Pipeline and Frequency Domain Identification.

Computes:
1. IMU coordinate transformation and bias correction.
2. Rigid-body lever-arm compensation: a_orig = f - (alpha x l + omega x (omega x l)).
3. Gravity vector compensation in World frame.
4. Kinematic FK synchronization (200Hz IMU <-> 50Hz Joint).
5. Cross-spectral density, transfer function H_PB(f) = S_PB(f) / S_BB(f), and coherence gamma^2(f).
6. 3x3 Cross-axis coupling matrix.
"""
import bootstrap22
from bootstrap22 import ROOT, STAGE
import json
import numpy as np
import scipy.signal as signal
from scipy.spatial.transform import Rotation
from pathlib import Path
from pus6_kinematics import Analytical6PusKinematics

G_STANDARD = 9.80665

class InertialResponsePipeline:
    def __init__(self, calibration_path=None):
        if calibration_path is None:
            calibration_path = ROOT / "results/dual_imu_6pus_state_estimation/extrinsic_calibration/dual_imu_extrinsics_20261128_01.json"
        with open(calibration_path) as f:
            self.calib = json.load(f)
            
        self.C_B = np.array(self.calib["C_B_IB"], dtype=float)
        self.l_B = np.array(self.calib["l_B_m"], dtype=float)
        self.C_P = np.array(self.calib["C_P_IP"], dtype=float)
        self.l_P = np.array(self.calib["l_P_m"], dtype=float)
        
        self.bg_B = np.array(self.calib.get("biases", {}).get("gyro_bias_B", [0, 0, 0]), dtype=float)
        self.ba_B = np.array(self.calib.get("biases", {}).get("acc_bias_B", [0, 0, 0]), dtype=float)
        self.bg_P = np.array(self.calib.get("biases", {}).get("gyro_bias_P", [0, 0, 0]), dtype=float)
        self.ba_P = np.array(self.calib.get("biases", {}).get("acc_bias_P", [0, 0, 0]), dtype=float)
        
        self.kin = Analytical6PusKinematics()

    def compensate_imu(self, omega_raw, f_raw, C, l, bg, ba, dt=0.005, alpha=None):
        """Compensate raw IMU reading to body mechanical origin specific force / linear acceleration."""
        omega_body = C @ (np.asarray(omega_raw) - bg)
        f_body = C @ (np.asarray(f_raw) - ba)
        
        if alpha is None:
            alpha = np.zeros(3)
        else:
            alpha = np.asarray(alpha)
            
        # Lever-arm acceleration: alpha x l + omega x (omega x l)
        tangential = np.cross(alpha, l)
        centripetal = np.cross(omega_body, np.cross(omega_body, l))
        a_lever = tangential + centripetal
        
        # Origin specific force in body frame
        f_origin_body = f_body - a_lever
        return omega_body, f_origin_body, a_lever

    def load_dataset(self, dataset_dir):
        """Load and synchronize raw IMU, joint feedback, and tracking data from real run."""
        d_path = Path(dataset_dir)
        raw_dirs = list((d_path / "raw").glob("Stage_*"))
        if not raw_dirs:
            raise FileNotFoundError(f"No raw directory in {dataset_dir}")
        raw_dir = raw_dirs[0]
        
        # 1. Base IMU
        b_records = []
        with open(raw_dir / "base_imu.jsonl") as f:
            for line in f:
                d = json.loads(line)
                r = d.get("raw", {})
                b_records.append({
                    "mono_ns": d["monotonic_ns"],
                    "q_xyzw": [r["orientation"]["x"], r["orientation"]["y"], r["orientation"]["z"], r["orientation"]["w"]],
                    "gyro": [r["angular_velocity"]["x"], r["angular_velocity"]["y"], r["angular_velocity"]["z"]],
                    "acc": [r["linear_acceleration"]["x"], r["linear_acceleration"]["y"], r["linear_acceleration"]["z"]]
                })
                
        # 2. Platform IMU
        p_records = []
        with open(raw_dir / "platform_imu.jsonl") as f:
            for line in f:
                d = json.loads(line)
                r = d.get("raw", {})
                p_records.append({
                    "mono_ns": d["monotonic_ns"],
                    "q_xyzw": [r["orientation"]["x"], r["orientation"]["y"], r["orientation"]["z"], r["orientation"]["w"]],
                    "gyro": [r["angular_velocity"]["x"], r["angular_velocity"]["y"], r["angular_velocity"]["z"]],
                    "acc": [r["linear_acceleration"]["x"], r["linear_acceleration"]["y"], r["linear_acceleration"]["z"]]
                })
                
        # 3. Joint feedback
        j_records = []
        with open(raw_dir / "joint_feedback.jsonl") as f:
            for line in f:
                d = json.loads(line)
                r = d.get("raw", {})
                j_records.append({
                    "mono_ns": d["monotonic_ns"],
                    "q_m": r.get("positions_meters", [0.05]*6),
                    "steps": r.get("raw_steps", [1000]*6)
                })
                
        return self.process_streams(b_records, p_records, j_records)

    def process_streams(self, b_records, p_records, j_records):
        """Synchronize and compute full mechanical origin linear accelerations in World frame."""
        t_b = np.array([r["mono_ns"] for r in b_records], dtype=float) * 1e-9
        t_p = np.array([r["mono_ns"] for r in p_records], dtype=float) * 1e-9
        t_j = np.array([r["mono_ns"] for r in j_records], dtype=float) * 1e-9
        
        # Common time basis
        t_start = max(t_b[0], t_p[0], t_j[0])
        t_end = min(t_b[-1], t_p[-1], t_j[-1])
        dt_resample = 0.005 # 200 Hz uniform grid
        t_grid = np.arange(t_start, t_end, dt_resample)
        N = len(t_grid)
        
        # Interpolate Base IMU
        b_acc_raw = np.array([r["acc"] for r in b_records])
        b_gyro_raw = np.array([r["gyro"] for r in b_records])
        b_q_raw = np.array([r["q_xyzw"] for r in b_records])
        
        b_acc_interp = np.array([np.interp(t_grid, t_b, b_acc_raw[:, i]) for i in range(3)]).T
        b_gyro_interp = np.array([np.interp(t_grid, t_b, b_gyro_raw[:, i]) for i in range(3)]).T
        
        # Compute Base angular acceleration (d_omega / dt)
        b_alpha = np.gradient(b_gyro_interp, dt_resample, axis=0)
        # Smoothing filter on alpha to avoid high-frequency noise amplification
        b_alpha = signal.savgol_filter(b_alpha, window_length=15, polyorder=2, axis=0)
        
        # Interpolate Platform IMU
        p_acc_raw = np.array([r["acc"] for r in p_records])
        p_gyro_raw = np.array([r["gyro"] for r in p_records])
        
        p_acc_interp = np.array([np.interp(t_grid, t_p, p_acc_raw[:, i]) for i in range(3)]).T
        p_gyro_interp = np.array([np.interp(t_grid, t_p, p_gyro_raw[:, i]) for i in range(3)]).T
        p_alpha = signal.savgol_filter(np.gradient(p_gyro_interp, dt_resample, axis=0), window_length=15, polyorder=2, axis=0)
        
        # Interpolate Joint steps and calculate FK
        j_steps_raw = np.array([r["steps"] for r in j_records])
        j_steps_interp = np.array([np.interp(t_grid, t_j, j_steps_raw[:, i]) for i in range(6)]).T
        
        # Compute origin accelerations
        a_B_origin_body = []
        a_P_origin_body = []
        a_B_origin_W = []
        a_P_origin_W = []
        lever_B_list = []
        lever_P_list = []
        
        # Align initial quaternion for SLERP
        q_b0 = b_records[0]["q_xyzw"]
        q_p0 = p_records[0]["q_xyzw"]
        R_b0 = Rotation.from_quat(q_b0).as_matrix()
        R_p0 = Rotation.from_quat(q_p0).as_matrix()
        
        # Forward kinematics for relative pose
        fk_poses = []
        for steps in j_steps_interp[::4]: # downsample FK for speed
            q_m = 0.05 + (steps - 1000.0) * 25e-6
            fk = self.kin.forward_kinematics(q_m)
            fk_poses.append(fk)
        fk_poses = np.array(fk_poses)
        fk_interp = np.array([np.interp(t_grid, t_grid[::4], fk_poses[:, i]) for i in range(6)]).T
        
        g_W = np.array([0.0, 0.0, -G_STANDARD])
        
        for k in range(N):
            # Base compensation
            wb, fb, lb = self.compensate_imu(b_gyro_interp[k], b_acc_interp[k], self.C_B, self.l_B, self.bg_B, self.ba_B, dt_resample, b_alpha[k])
            # Platform compensation
            wp, fp, lp = self.compensate_imu(p_gyro_interp[k], p_acc_interp[k], self.C_P, self.l_P, self.bg_P, self.ba_P, dt_resample, p_alpha[k])
            
            # Approximate World orientation using fused quaternion
            # Map IMU quaternion to mechanical frame
            q_bk = np.interp(t_grid[k], t_b, b_q_raw[:, 0]), np.interp(t_grid[k], t_b, b_q_raw[:, 1]), np.interp(t_grid[k], t_b, b_q_raw[:, 2]), np.interp(t_grid[k], t_b, b_q_raw[:, 3])
            q_bk = q_bk / np.linalg.norm(q_bk)
            R_bk = self.C_B @ Rotation.from_quat(q_bk).as_matrix() @ self.C_B.T
            
            # Gravity compensation in World
            a_B_W = R_bk @ fb + g_W
            
            # Platform orientation from Base + FK
            R_rel = Rotation.from_euler('xyz', fk_interp[k, 3:]).as_matrix()
            R_pk = R_bk @ R_rel
            a_P_W = R_pk @ fp + g_W
            
            a_B_origin_body.append(fb)
            a_P_origin_body.append(fp)
            a_B_origin_W.append(a_B_W)
            a_P_origin_W.append(a_P_W)
            lever_B_list.append(lb)
            lever_P_list.append(lp)
            
        return {
            "time_s": t_grid - t_grid[0],
            "dt": dt_resample,
            "b_gyro": b_gyro_interp,
            "p_gyro": p_gyro_interp,
            "b_acc_raw": b_acc_interp,
            "p_acc_raw": p_acc_interp,
            "b_alpha": b_alpha,
            "p_alpha": p_alpha,
            "lever_B": np.array(lever_B_list),
            "lever_P": np.array(lever_P_list),
            "a_B_origin_body": np.array(a_B_origin_body),
            "a_P_origin_body": np.array(a_P_origin_body),
            "a_B_origin_W": np.array(a_B_origin_W),
            "a_P_origin_W": np.array(a_P_origin_W),
            "fk_pose": fk_interp
        }


class FrequencyResponseAnalyzer:
    """Computes spectral densities, empirical transfer function H_PB(f), and coherence."""
    def __init__(self, fs=200.0, nperseg=256, noverlap=128):
        self.fs = fs
        self.nperseg = nperseg
        self.noverlap = noverlap

    def analyze_axis(self, x, y):
        """Compute auto/cross spectra, H(f), and coherence for input x (Base) and output y (Platform)."""
        f, Sxx = signal.welch(x, fs=self.fs, nperseg=self.nperseg, noverlap=self.noverlap)
        f, Syy = signal.welch(y, fs=self.fs, nperseg=self.nperseg, noverlap=self.noverlap)
        f, Sxy = signal.csd(x, y, fs=self.fs, nperseg=self.nperseg, noverlap=self.noverlap)
        
        # Transfer function H(f) = Sxy / Sxx
        H = Sxy / np.maximum(Sxx, 1e-12)
        mag_H = np.abs(H)
        phase_H = np.angle(H) # rad
        
        # Coherence gamma^2 = |Sxy|^2 / (Sxx * Syy)
        f_coh, coh = signal.coherence(x, y, fs=self.fs, nperseg=self.nperseg, noverlap=self.noverlap)
        
        return {
            "freq": f,
            "Sxx": Sxx,
            "Syy": Syy,
            "Sxy": Sxy,
            "H": H,
            "mag": mag_H,
            "mag_db": 20 * np.log10(np.maximum(mag_H, 1e-6)),
            "phase_deg": np.rad2deg(phase_H),
            "coherence": coh
        }

    def compute_cross_axis_matrix(self, X, Y, target_band=(0.5, 3.0)):
        """Compute 3x3 average transfer gain and coherence matrix between 3-axis input X and 3-axis output Y.
        
        X: shape (N, 3) - Base [X, Y, Z]
        Y: shape (N, 3) - Platform [X, Y, Z]
        """
        gain_matrix = np.zeros((3, 3))
        coh_matrix = np.zeros((3, 3))
        
        for i in range(3): # output axis
            for j in range(3): # input axis
                res = self.analyze_axis(X[:, j], Y[:, i])
                freq = res["freq"]
                band_mask = (freq >= target_band[0]) & (freq <= target_band[1])
                if np.any(band_mask):
                    gain_matrix[i, j] = np.mean(res["mag"][band_mask])
                    coh_matrix[i, j] = np.mean(res["coherence"][band_mask])
                else:
                    gain_matrix[i, j] = 0.0
                    coh_matrix[i, j] = 0.0
                    
        return gain_matrix, coh_matrix
