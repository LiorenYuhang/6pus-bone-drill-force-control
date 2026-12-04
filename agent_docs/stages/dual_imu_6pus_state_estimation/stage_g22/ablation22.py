"""Comprehensive Offline Ablation and Replay for Stage G2.2."""
import bootstrap22
from bootstrap22 import STAGE, ROOT
import json, csv, argparse
from pathlib import Path
import numpy as np
from scipy import signal
from scipy.spatial.transform import Rotation
from estimator22 import DecoupledTranslationOrigin
from shadow_coordinator import ShadowCoordinator
from pus6_kinematics import Analytical6PusKinematics as Analytical6PusKinematicsBaseline

def run_ablation(run_dir, out_dir):
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "analysis").mkdir(parents=True, exist_ok=True)
    (out_dir / "plots").mkdir(parents=True, exist_ok=True)

    print(f"Loading data from {run_dir}...")
    run_dir = Path(run_dir)
    
    # Load metadata and config
    with open(run_dir / "control/motion_parent_configuration.json") as f:
        parent_cfg = json.load(f)
    initial_steps = parent_cfg['plan']['initial_steps']
    initial_pose = np.array(parent_cfg['plan']['initial_pose_m_rad'])
    
    kin = Analytical6PusKinematicsBaseline()
    geom = kin.geometry_config
    initial_q = 0.05 + (np.array(initial_steps) - 1000) * 25e-6
    
    # Load tracking records
    tr_records = []
    with open(run_dir / "control/tracking.jsonl") as f:
        for line in f:
            tr_records.append(json.loads(line))
            
    # Load parent reference details
    det_records = []
    with open(run_dir / "control/parent_reference_details.jsonl") as f:
        for line in f:
            det_records.append(json.loads(line))
            
    # Load estimator records
    est_records = []
    with open(run_dir / "estimator/estimator_state.jsonl") as f:
        for line in f:
            est_records.append(json.loads(line))
            
    det_by_seq = {d["command_seq"]: d for d in det_records}
    
    # Extract baseline static samples for TranslationOrigin
    static_B, static_P = [], []
    for d in det_records:
        tr = d["target_request"]
        if tr["phase"] == "stabilize" and tr["phase_elapsed_s"] < 8.0:
            att = d["attitude"]
            imu = att.get("imu", {})
            # Use stage_g_translation from estimator
    
    # Gather static acceleration samples from estimator
    t0_est = est_records[0]["state_stamp_ns"]
    for r in est_records:
        t = (r["state_stamp_ns"] - t0_est) * 1e-9
        g = r["base"].get("stage_g_translation")
        if g is not None and t < 8.5:
            if all(g.get("current_acceleration_valid", [False, False])):
                static_B.append(g["a_B_W"])
                static_P.append(g["a_P_W"])
                
    static_B = np.array(static_B)
    static_P = np.array(static_P)
    ref_B = np.mean(static_B, axis=0)
    ref_P = np.mean(static_P, axis=0)
    var_B = np.var(static_B, axis=0, ddof=1)
    var_P = np.var(static_P, axis=0, ddof=1)
    
    print(f"Extracted {len(static_B)} static baseline samples.")
    
    # Ablation configurations to test:
    configs = [
        {"name": "G21_actual_recorded", "shadow": False, "w_b": None, "deadband": 0.0, "source": "actual_log"},
        {"name": "G22_shadow_mode", "shadow": True, "w_b": None, "deadband": 0.0, "source": "coordinator"},
        {"name": "ablation_wB_1.0_base_only", "shadow": False, "w_b": 1.0, "deadband": 0.0, "source": "coordinator"},
        {"name": "ablation_wB_0.0_plat_only", "shadow": False, "w_b": 0.0, "deadband": 0.0, "source": "coordinator"},
        {"name": "ablation_wB_0.25", "shadow": False, "w_b": 0.25, "deadband": 0.0, "source": "coordinator"},
        {"name": "ablation_wB_0.75", "shadow": False, "w_b": 0.75, "deadband": 0.0, "source": "coordinator"},
        {"name": "ablation_deadband_2.5mm_s", "shadow": False, "w_b": None, "deadband": 0.0025, "source": "coordinator"},
        {"name": "attitude_only_baseline", "shadow": True, "w_b": None, "deadband": 0.0, "source": "seed_only"},
    ]
    
    # Filter active stabilize frames (8.0s to 33.0s)
    stab_tr = [r for r in tr_records if r["phase"] == "stabilize" and r["phase_elapsed_s"] >= 8.0]
    dt = 0.02 # 50 Hz
    fs = 50.0
    sos_02 = signal.butter(2, [0.12, 0.28], btype='bandpass', fs=fs, output='sos')
    
    # Execution model rates from G2.1
    rates = [4.6077, 1.9675, 3.4297, 3.2629, 3.5871, 5.2918]
    
    metrics = []
    
    for cfg in configs:
        c_name = cfg["name"]
        shadow = cfg["shadow"]
        w_b = cfg["w_b"]
        db = cfg["deadband"]
        src = cfg["source"]
        
        print(f"Running replay for: {c_name}...")
        
        # Initialize coordinator
        coord = ShadowCoordinator(
            initial_q, kin, 0.006283, 0.019928,
            rates=rates, shadow_mode=shadow
        )
        coord.low = np.array(geom.operating_home_stroke_m) + (200 - np.array(geom.operating_home_raw_steps)) * geom.meters_per_step
        coord.high = np.array(geom.operating_home_stroke_m) + (1800 - np.array(geom.operating_home_raw_steps)) * geom.meters_per_step
        
        # Initialize estimator
        # Grab first active estimator record for g0
        t0_active = stab_tr[0]["target_timestamp_ns"] if "target_timestamp_ns" in stab_tr[0] else stab_tr[0]["ns"]
        # Find matching estimator record
        g0 = None
        for r in est_records:
            g = r["base"].get("stage_g_translation")
            if g is not None and r["state_stamp_ns"] >= t0_active:
                g0 = g
                break
        if g0 is None:
            g0 = [r["base"]["stage_g_translation"] for r in est_records if r["base"].get("stage_g_translation")][-1]
            
        estimator = DecoupledTranslationOrigin(
            {"stage_g_translation": g0},
            ref_B, ref_P, var_B, var_P, len(static_B),
            weight_b_override=w_b, deadband_vel_m_s=db
        )
        
        dispatched_xyz = []
        dispatched_rpy = []
        dispatched_steps = []
        shadow_xyz = []
        attitude_seed_xyz = []
        
        for r in stab_tr:
            seq = r["command_seq"]
            det = det_by_seq.get(seq)
            if det is None:
                continue
                
            raw_req = np.array(det["target_request"]["requested_pose_m_rad"])
            req_p = raw_req[:3]
            req_R = Rotation.from_euler('xyz', raw_req[3:]).as_matrix()
            
            if src == "actual_log":
                pose = np.array(det["target_pose_m_rad"])
                q_steps = np.array(r["target_positions_steps"])
                sh_p = req_p - initial_pose[:3]
                seed_p = initial_pose[:3]
            elif src == "seed_only":
                # Pure attitude seed
                pose = np.r_[initial_pose[:3], raw_req[3:]]
                q_m = np.asarray(kin.inverse_kinematics(pose))
                q_steps = 1000 + (q_m - 0.05) / 25e-6
                sh_p = np.zeros(3)
                seed_p = initial_pose[:3]
            else:
                # Update coordinator
                res = coord.update(req_p, req_R, dt)
                pose = res['coordinated_pose']
                q_steps = 1000 + (res['q'] - 0.05) / 25e-6
                sh_p = np.array(res.get('shadow_translation_m', [0, 0, 0]))
                seed_p = initial_pose[:3]
                
            dispatched_xyz.append(pose[:3] * 1000) # mm
            dispatched_rpy.append(np.rad2deg(pose[3:])) # deg
            dispatched_steps.append(q_steps)
            shadow_xyz.append(sh_p * 1000)
            attitude_seed_xyz.append(seed_p * 1000)
            
        dispatched_xyz = np.array(dispatched_xyz)
        dispatched_rpy = np.array(dispatched_rpy)
        dispatched_steps = np.array(dispatched_steps)
        shadow_xyz = np.array(shadow_xyz)
        attitude_seed_xyz = np.array(attitude_seed_xyz)
        
        # 0.20 Hz bandpower for XYZ
        band_02_xyz_std = []
        for ax in range(3):
            s_filt = signal.sosfiltfilt(sos_02, dispatched_xyz[:, ax] - np.mean(dispatched_xyz[:, ax]))
            band_02_xyz_std.append(float(np.std(s_filt)))
            
        # Motor steps std and max swing
        steps_std = np.std(dispatched_steps, axis=0)
        steps_ptp = np.max(dispatched_steps, axis=0) - np.min(dispatched_steps, axis=0)
        
        # Deviation from pure attitude seed (mm)
        seed_diff = np.abs(dispatched_xyz - attitude_seed_xyz)
        max_trans_from_seed = float(np.max(seed_diff))
        
        metrics.append({
            "config": c_name,
            "shadow_mode": shadow,
            "weight_b": str(w_b) if w_b is not None else "dynamic",
            "deadband_vel_m_s": db,
            "dispatched_X_std_mm": float(np.std(dispatched_xyz[:, 0])),
            "dispatched_Y_std_mm": float(np.std(dispatched_xyz[:, 1])),
            "dispatched_Z_std_mm": float(np.std(dispatched_xyz[:, 2])),
            "dispatched_X_ptp_mm": float(np.ptp(dispatched_xyz[:, 0])),
            "dispatched_Y_ptp_mm": float(np.ptp(dispatched_xyz[:, 1])),
            "dispatched_Z_ptp_mm": float(np.ptp(dispatched_xyz[:, 2])),
            "band_02Hz_X_std_mm": band_02_xyz_std[0],
            "band_02Hz_Y_std_mm": band_02_xyz_std[1],
            "band_02Hz_Z_std_mm": band_02_xyz_std[2],
            "max_motor_steps_ptp": float(np.max(steps_ptp)),
            "mean_motor_steps_std": float(np.mean(steps_std)),
            "max_dispatched_translation_deviation_from_seed_mm": max_trans_from_seed,
            "shadow_X_ptp_mm": float(np.ptp(shadow_xyz[:, 0])) if shadow else 0.0,
            "shadow_Y_ptp_mm": float(np.ptp(shadow_xyz[:, 1])) if shadow else 0.0,
        })

    # Save metrics to CSV and JSON
    csv_file = out_dir / "analysis/ablation_summary.csv"
    with open(csv_file, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(metrics[0].keys()))
        writer.writeheader()
        writer.writerows(metrics)
        
    json_file = out_dir / "analysis/ablation_summary.json"
    with open(json_file, "w") as f:
        json.dump(metrics, f, indent=2)
        
    print(f"Ablation complete! Saved to {csv_file}")
    
    # Print formatted table
    print("\n" + "="*110)
    print(f"{'Config':<28} | {'Shadow':<6} | {'w_B':<7} | {'X PTP(mm)':<9} | {'Y PTP(mm)':<9} | {'0.2Hz Y(mm)':<11} | {'MaxStepPTP':<10} | {'SeedDiff(mm)':<12}")
    print("="*110)
    for m in metrics:
        print(f"{m['config']:<28} | {str(m['shadow_mode']):<6} | {m['weight_b']:<7} | {m['dispatched_X_ptp_mm']:9.3f} | {m['dispatched_Y_ptp_mm']:9.3f} | {m['band_02Hz_Y_std_mm']:11.4f} | {m['max_motor_steps_ptp']:10.1f} | {m['max_dispatched_translation_deviation_from_seed_mm']:12.6f}")
    print("="*110)

if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--run', default='results/dual_imu_6pus_state_estimation/Stage_G21_real_20261129_190615')
    parser.add_argument('--out', default='results/dual_imu_6pus_state_estimation/Stage_G22_offline_20261129')
    args = parser.parse_args()
    run_ablation(args.run, args.out)

