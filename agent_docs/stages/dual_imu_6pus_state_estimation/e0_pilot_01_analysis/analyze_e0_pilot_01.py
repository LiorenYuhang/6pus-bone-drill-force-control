#!/usr/bin/env python3
"""Offline Data Quality Analysis for E0-Pilot-01 Real Machine Static Data.

Dataset: results/dual_imu_6pus_state_estimation/e0_20261126_140308_600495/
"""
import csv
import json
import math
import os
from pathlib import Path
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

# Add kinematics module to sys.path
SCRIPT_DIR = Path(__file__).resolve().parent
REPO_ROOT = SCRIPT_DIR.parents[3]
sys.path.insert(0, str(REPO_ROOT / 'bone_ws/src/pus6_kinematics'))

from pus6_kinematics.analytical_6pus import Analytical6PusKinematics

# Matplotlib typography
plt.rcParams['font.sans-serif'] = ['Noto Sans CJK SC', 'WenQuanYi Zen Hei', 'DejaVu Sans']
plt.rcParams['axes.unicode_minus'] = False


def quat_to_rot_matrix(q):
    """q = [x, y, z, w]."""
    x, y, z, w = q
    norm = math.sqrt(x*x + y*y + z*z + w*w)
    if norm > 1e-12:
        x, y, z, w = x/norm, y/norm, z/norm, w/norm
    return np.array([
        [1 - 2*(y*y + z*z),     2*(x*y - z*w),     2*(x*z + y*w)],
        [    2*(x*y + z*w), 1 - 2*(x*x + z*z),     2*(y*z - x*w)],
        [    2*(x*z - y*w),     2*(y*z + x*w), 1 - 2*(x*x + y*y)]
    ], dtype=np.float64)


def rot_matrix_to_euler_zyx(R):
    """ZYX Euler angles: yaw, pitch, roll (in radians)."""
    sy = math.sqrt(R[0, 0]**2 + R[1, 0]**2)
    singular = sy < 1e-6
    if not singular:
        roll = math.atan2(R[2, 1], R[2, 2])
        pitch = math.atan2(-R[2, 0], sy)
        yaw = math.atan2(R[1, 0], R[0, 0])
    else:
        roll = math.atan2(-R[1, 2], R[1, 1])
        pitch = math.atan2(-R[2, 0], sy)
        yaw = 0.0
    return roll, pitch, yaw


def quat_angle_diff(q1, q2):
    """Angle in radians between two quaternions [x, y, z, w]."""
    dot = abs(q1[0]*q2[0] + q1[1]*q2[1] + q1[2]*q2[2] + q1[3]*q2[3])
    dot = min(1.0, max(-1.0, dot))
    return 2.0 * math.acos(dot)


def load_jsonl(path):
    records = []
    with open(path, 'r', encoding='utf-8') as f:
        for idx, line in enumerate(f):
            line = line.strip()
            if line:
                records.append(json.loads(line))
    return records


def main():
    data_dir = REPO_ROOT / 'results/dual_imu_6pus_state_estimation/e0_20261126_140308_600495'
    out_dir = SCRIPT_DIR
    csv_dir = out_dir / 'csv'
    plots_dir = out_dir / 'plots'
    csv_dir.mkdir(parents=True, exist_ok=True)
    plots_dir.mkdir(parents=True, exist_ok=True)

    print("=" * 80)
    print("E0-PILOT-01 OFFLINE DATA QUALITY ANALYSIS")
    print(f"Data directory: {data_dir}")
    print("=" * 80)

    # 1. Load Metadata and Reports
    meta = json.loads((data_dir / 'metadata.json').read_text(encoding='utf-8'))
    summary = json.loads((data_dir / 'summary.json').read_text(encoding='utf-8'))
    driver_rep = json.loads((data_dir / 'driver_report.json').read_text(encoding='utf-8'))

    print("\n[STEP 1] Loading JSONL streams...")
    base_imu_records = load_jsonl(data_dir / 'base_imu.jsonl')
    plat_imu_records = load_jsonl(data_dir / 'platform_imu.jsonl')
    joint_records = load_jsonl(data_dir / 'joint_feedback.jsonl')

    n_base = len(base_imu_records)
    n_plat = len(plat_imu_records)
    n_joint = len(joint_records)
    print(f"Loaded: Base IMU = {n_base}, Platform IMU = {n_plat}, Joint Feedback = {n_joint}")

    # =========================================================================
    # PART 1: DATA INTEGRITY AND TIMING ANALYSIS
    # =========================================================================
    print("\n[STEP 2] Analyzing timing, intervals, and data integrity...")

    def analyze_stream_timing(records, stream_name, nominal_freq_hz):
        mono_ns = np.array([r['monotonic_ns'] for r in records], dtype=np.int64)
        wall_ns = np.array([r['wall_time_ns'] for r in records], dtype=np.int64)
        header_ns = np.array([r['ros_header_ns'] for r in records], dtype=np.int64)
        seq = np.array([r['sequence'] for r in records], dtype=np.int64)

        # Check monotonic continuity
        d_mono = np.diff(mono_ns) / 1e6  # ms
        d_header = np.diff(header_ns) / 1e6  # ms
        d_seq = np.diff(seq)

        num_seq_drops = int(np.sum(d_seq != 1))
        num_mono_neg = int(np.sum(d_mono < 0))
        num_mono_zero = int(np.sum(d_mono == 0))
        num_header_neg = int(np.sum(d_header < 0))
        num_header_zero = int(np.sum(d_header == 0))

        duration_s = (mono_ns[-1] - mono_ns[0]) / 1e9
        actual_freq = (len(records) - 1) / duration_s if duration_s > 0 else 0.0

        return {
            'stream': stream_name,
            'count': len(records),
            'duration_s': duration_s,
            'nominal_freq_hz': nominal_freq_hz,
            'actual_freq_hz': actual_freq,
            'mono_dt_mean_ms': float(np.mean(d_mono)),
            'mono_dt_std_ms': float(np.std(d_mono)),
            'mono_dt_min_ms': float(np.min(d_mono)),
            'mono_dt_max_ms': float(np.max(d_mono)),
            'mono_dt_p95_ms': float(np.percentile(d_mono, 95)),
            'mono_dt_p99_ms': float(np.percentile(d_mono, 99)),
            'header_dt_mean_ms': float(np.mean(d_header)),
            'header_dt_std_ms': float(np.std(d_header)),
            'header_dt_min_ms': float(np.min(d_header)),
            'header_dt_max_ms': float(np.max(d_header)),
            'seq_drops': num_seq_drops,
            'mono_negative_jumps': num_mono_neg,
            'mono_duplicates': num_mono_zero,
            'header_negative_jumps': num_header_neg,
            'header_duplicates': num_header_zero,
        }

    timing_base = analyze_stream_timing(base_imu_records, 'Base IMU', 200.0)
    timing_plat = analyze_stream_timing(plat_imu_records, 'Platform IMU', 200.0)
    timing_joint = analyze_stream_timing(joint_records, 'Joint Feedback', 10.0)

    # Motor specific cycle seq
    motor_cycle_seq = np.array([r['raw']['uart_cycle_sequence'] for r in joint_records], dtype=np.int64)
    d_cycle = np.diff(motor_cycle_seq)
    motor_cycle_drops = int(np.sum(d_cycle != 1))

    # Save timing summary CSV
    with open(csv_dir / 'data_integrity_summary.csv', 'w', newline='', encoding='utf-8') as f:
        writer = csv.DictWriter(f, fieldnames=list(timing_base.keys()))
        writer.writeheader()
        writer.writerow(timing_base)
        writer.writerow(timing_plat)
        writer.writerow(timing_joint)

    print("Timing summary written to csv/data_integrity_summary.csv")

    # =========================================================================
    # PART 2: DUAL IMU STATIC CHARACTERISTICS
    # =========================================================================
    print("\n[STEP 3] Analyzing Dual IMU static noise, bias, specific force, and relative attitude...")

    def extract_imu_arrays(records):
        t_s = (np.array([r['monotonic_ns'] for r in records], dtype=np.float64) - records[0]['monotonic_ns']) / 1e9
        acc = np.array([[r['raw']['linear_acceleration']['x'],
                         r['raw']['linear_acceleration']['y'],
                         r['raw']['linear_acceleration']['z']] for r in records], dtype=np.float64)
        gyro = np.array([[r['raw']['angular_velocity']['x'],
                          r['raw']['angular_velocity']['y'],
                          r['raw']['angular_velocity']['z']] for r in records], dtype=np.float64)
        quat = np.array([[r['raw']['orientation']['x'],
                          r['raw']['orientation']['y'],
                          r['raw']['orientation']['z'],
                          r['raw']['orientation']['w']] for r in records], dtype=np.float64)
        return t_s, acc, gyro, quat

    t_base, acc_b, gyro_b, quat_b = extract_imu_arrays(base_imu_records)
    t_plat, acc_p, gyro_p, quat_p = extract_imu_arrays(plat_imu_records)

    # Accelerometer norms
    norm_acc_b = np.linalg.norm(acc_b, axis=1)
    norm_acc_p = np.linalg.norm(acc_p, axis=1)

    # Quaternion norm error
    norm_quat_b = np.linalg.norm(quat_b, axis=1)
    norm_quat_p = np.linalg.norm(quat_p, axis=1)
    quat_err_b = np.abs(norm_quat_b - 1.0)
    quat_err_p = np.abs(norm_quat_p - 1.0)

    # Attitude fluctuation relative to first sample
    q0_b = quat_b[0]
    q0_p = quat_p[0]
    att_fluct_b_deg = np.array([quat_angle_diff(q0_b, q) for q in quat_b]) * (180.0 / math.pi)
    att_fluct_p_deg = np.array([quat_angle_diff(q0_p, q) for q in quat_p]) * (180.0 / math.pi)

    # Relative attitude R_BP(t) = R_B(t)^T * R_P(t)
    n_common = min(len(quat_b), len(quat_p))
    rel_angles_deg = []
    rel_rpy_deg = []
    for i in range(n_common):
        RB = quat_to_rot_matrix(quat_b[i])
        RP = quat_to_rot_matrix(quat_p[i])
        R_BP = RB.T @ RP
        # Angle of R_BP
        tr = np.trace(R_BP)
        val = min(1.0, max(-1.0, (tr - 1.0) / 2.0))
        angle_rad = math.acos(val)
        rel_angles_deg.append(math.degrees(angle_rad))
        r, p, y = rot_matrix_to_euler_zyx(R_BP)
        rel_rpy_deg.append([math.degrees(r), math.degrees(p), math.degrees(y)])

    rel_angles_deg = np.array(rel_angles_deg)
    rel_rpy_deg = np.array(rel_rpy_deg)

    # Statistical summaries
    def stats_1d(arr):
        return {
            'mean': float(np.mean(arr)),
            'std': float(np.std(arr)),
            'min': float(np.min(arr)),
            'max': float(np.max(arr)),
            'span': float(np.max(arr) - np.min(arr))
        }

    imu_stats_rows = []
    for prefix, acc, gyro, norm_acc, q_err, att_fl in [
        ('Base IMU', acc_b, gyro_b, norm_acc_b, quat_err_b, att_fluct_b_deg),
        ('Platform IMU', acc_p, gyro_p, norm_acc_p, quat_err_p, att_fluct_p_deg)
    ]:
        for ax_idx, ax in enumerate(['x', 'y', 'z']):
            s = stats_1d(gyro[:, ax_idx])
            s_deg = stats_1d(np.degrees(gyro[:, ax_idx]))
            imu_stats_rows.append({
                'sensor': prefix, 'channel': f'gyro_{ax} (rad/s)',
                'mean': s['mean'], 'std': s['std'], 'min': s['min'], 'max': s['max'], 'span': s['span'],
                'mean_deg': s_deg['mean'], 'std_deg': s_deg['std']
            })
        for ax_idx, ax in enumerate(['x', 'y', 'z']):
            s = stats_1d(acc[:, ax_idx])
            imu_stats_rows.append({
                'sensor': prefix, 'channel': f'accel_{ax} (m/s²)',
                'mean': s['mean'], 'std': s['std'], 'min': s['min'], 'max': s['max'], 'span': s['span'],
                'mean_deg': '', 'std_deg': ''
            })
        s = stats_1d(norm_acc)
        imu_stats_rows.append({
            'sensor': prefix, 'channel': 'accel_norm (m/s²)',
            'mean': s['mean'], 'std': s['std'], 'min': s['min'], 'max': s['max'], 'span': s['span'],
            'mean_deg': '', 'std_deg': ''
        })
        s = stats_1d(q_err)
        imu_stats_rows.append({
            'sensor': prefix, 'channel': 'quat_norm_error',
            'mean': s['mean'], 'std': s['std'], 'min': s['min'], 'max': s['max'], 'span': s['span'],
            'mean_deg': '', 'std_deg': ''
        })
        s = stats_1d(att_fl)
        imu_stats_rows.append({
            'sensor': prefix, 'channel': 'attitude_fluctuation (deg)',
            'mean': s['mean'], 'std': s['std'], 'min': s['min'], 'max': s['max'], 'span': s['span'],
            'mean_deg': '', 'std_deg': ''
        })

    with open(csv_dir / 'imu_static_statistics.csv', 'w', newline='', encoding='utf-8') as f:
        writer = csv.DictWriter(f, fieldnames=['sensor', 'channel', 'mean', 'std', 'min', 'max', 'span', 'mean_deg', 'std_deg'])
        writer.writeheader()
        writer.writerows(imu_stats_rows)

    # =========================================================================
    # PART 3: MOTOR FEEDBACK & FORWARD KINEMATICS
    # =========================================================================
    print("\n[STEP 4] Analyzing 6PUS motor feedback and forward kinematics...")

    raw_steps = np.array([r['raw']['raw_steps'] for r in joint_records], dtype=np.int32)
    q_geom = np.array([r['derived']['q_geometry_m'] for r in joint_records], dtype=np.float64)
    forces_g = np.array([r['raw']['forces_g_raw'] for r in joint_records], dtype=np.int32)
    currents_ma = np.array([r['raw']['currents_ma'] for r in joint_records], dtype=np.int32)
    temps_c = np.array([r['raw']['temperatures_c'] for r in joint_records], dtype=np.int32)
    fault_codes = np.array([r['raw']['fault_codes'] for r in joint_records], dtype=np.int32)
    per_axis_time_ns = np.array([r['raw']['per_axis_rx_done_monotonic_ns'] for r in joint_records], dtype=np.int64)

    # Inter-axis timing differences
    d_axis_ms = np.diff(per_axis_time_ns, axis=1) / 1e6
    total_scan_spread_ms = (per_axis_time_ns[:, -1] - per_axis_time_ns[:, 0]) / 1e6

    motor_stats_rows = []
    for i in range(6):
        st_steps = stats_1d(raw_steps[:, i])
        st_q = stats_1d(q_geom[:, i] * 1000.0)  # mm
        st_force = stats_1d(forces_g[:, i])
        st_curr = stats_1d(currents_ma[:, i])
        st_temp = stats_1d(temps_c[:, i])
        st_fault = stats_1d(fault_codes[:, i])
        motor_stats_rows.append({
            'axis_id': i + 1,
            'raw_steps_mean': st_steps['mean'],
            'raw_steps_std': st_steps['std'],
            'raw_steps_min': st_steps['min'],
            'raw_steps_max': st_steps['max'],
            'raw_steps_span': st_steps['span'],
            'q_mm_mean': st_q['mean'],
            'q_mm_std': st_q['std'],
            'q_mm_min': st_q['min'],
            'q_mm_max': st_q['max'],
            'force_g_mean': st_force['mean'],
            'force_g_std': st_force['std'],
            'force_N_mean': st_force['mean'] * 0.00980665,
            'current_ma_max': st_curr['max'],
            'temp_c_mean': st_temp['mean'],
            'fault_code_max': int(st_fault['max'])
        })

    with open(csv_dir / 'motor_joint_statistics.csv', 'w', newline='', encoding='utf-8') as f:
        writer = csv.DictWriter(f, fieldnames=list(motor_stats_rows[0].keys()))
        writer.writeheader()
        writer.writerows(motor_stats_rows)

    # Timing dispersion CSV
    timing_disp_rows = []
    for i in range(5):
        s = stats_1d(d_axis_ms[:, i])
        timing_disp_rows.append({
            'pair': f'Axis {i+1} -> Axis {i+2}',
            'mean_dt_ms': s['mean'],
            'std_dt_ms': s['std'],
            'min_dt_ms': s['min'],
            'max_dt_ms': s['max'],
        })
    s_tot = stats_1d(total_scan_spread_ms)
    timing_disp_rows.append({
        'pair': 'Total 6-Axis Scan (ID1..ID6)',
        'mean_dt_ms': s_tot['mean'],
        'std_dt_ms': s_tot['std'],
        'min_dt_ms': s_tot['min'],
        'max_dt_ms': s_tot['max'],
    })
    with open(csv_dir / 'motor_timing_dispersion.csv', 'w', newline='', encoding='utf-8') as f:
        writer = csv.DictWriter(f, fieldnames=list(timing_disp_rows[0].keys()))
        writer.writeheader()
        writer.writerows(timing_disp_rows)

    # Forward Kinematics Computation
    print("Computing Forward Kinematics for 600 static frames...")
    geom_config_path = REPO_ROOT / 'bone_ws/src/pus6_kinematics/config/6pus_geometry.yaml'
    fk_solver = Analytical6PusKinematics(config_path=geom_config_path)

    fk_poses = []
    fk_res_norms = []
    fk_iters = []
    fk_converged = []

    for q_vec in q_geom:
        res = fk_solver.forward_kinematics_with_metrics(q_vec)
        fk_poses.append(res.pose)
        fk_res_norms.append(res.residual_norm)
        fk_iters.append(res.iterations)
        fk_converged.append(res.converged)

    fk_poses = np.array(fk_poses, dtype=np.float64)  # [x, y, z, roll, pitch, yaw]
    fk_res_norms = np.array(fk_res_norms, dtype=np.float64)

    fk_stats_rows = [
        {'metric': 'x (mm)', **stats_1d(fk_poses[:, 0] * 1000.0)},
        {'metric': 'y (mm)', **stats_1d(fk_poses[:, 1] * 1000.0)},
        {'metric': 'z (mm)', **stats_1d(fk_poses[:, 2] * 1000.0)},
        {'metric': 'roll (deg)', **stats_1d(np.degrees(fk_poses[:, 3]))},
        {'metric': 'pitch (deg)', **stats_1d(np.degrees(fk_poses[:, 4]))},
        {'metric': 'yaw (deg)', **stats_1d(np.degrees(fk_poses[:, 5]))},
        {'metric': 'residual_norm (m)', **stats_1d(fk_res_norms)},
        {'metric': 'iterations', **stats_1d(fk_iters)},
    ]
    with open(csv_dir / 'fk_pose_statistics.csv', 'w', newline='', encoding='utf-8') as f:
        writer = csv.DictWriter(f, fieldnames=['metric', 'mean', 'std', 'min', 'max', 'span'])
        writer.writeheader()
        writer.writerows(fk_stats_rows)

    # =========================================================================
    # PART 4: PLOT GENERATION
    # =========================================================================
    print("\n[STEP 5] Generating high-resolution analysis plots...")

    # Plot 1: Base IMU Gyro
    fig, ax = plt.subplots(figsize=(10, 4.5), dpi=200)
    ax.plot(t_base, np.degrees(gyro_b[:, 0]), label=r'$\omega_x$ (Roll rate)', lw=0.8, alpha=0.8)
    ax.plot(t_base, np.degrees(gyro_b[:, 1]), label=r'$\omega_y$ (Pitch rate)', lw=0.8, alpha=0.8)
    ax.plot(t_base, np.degrees(gyro_b[:, 2]), label=r'$\omega_z$ (Yaw rate)', lw=0.8, alpha=0.8)
    ax.set_title('Base IMU 静态三轴角速度时程 (Wheeltec H30 @ 200 Hz)', fontsize=12)
    ax.set_xlabel('时间 t (s)')
    ax.set_ylabel('角速度 (deg/s)')
    ax.grid(True, ls='--', alpha=0.5)
    ax.legend(loc='upper right')
    fig.tight_layout()
    fig.savefig(plots_dir / '01_base_imu_gyro.png')
    plt.close(fig)

    # Plot 2: Base IMU Accel
    fig, ax = plt.subplots(figsize=(10, 4.5), dpi=200)
    ax.plot(t_base, acc_b[:, 0], label=r'$a_x$', lw=0.8, alpha=0.8)
    ax.plot(t_base, acc_b[:, 1], label=r'$a_y$', lw=0.8, alpha=0.8)
    ax.plot(t_base, acc_b[:, 2], label=r'$a_z$', lw=0.8, alpha=0.8)
    ax.set_title('Base IMU 静态三轴比力/加速度时程 (Wheeltec H30 @ 200 Hz)', fontsize=12)
    ax.set_xlabel('时间 t (s)')
    ax.set_ylabel('比力加速度 (m/s²)')
    ax.grid(True, ls='--', alpha=0.5)
    ax.legend(loc='upper right')
    fig.tight_layout()
    fig.savefig(plots_dir / '02_base_imu_accel.png')
    plt.close(fig)

    # Plot 3: Platform IMU Gyro
    fig, ax = plt.subplots(figsize=(10, 4.5), dpi=200)
    ax.plot(t_plat, np.degrees(gyro_p[:, 0]), label=r'$\omega_x$ (Roll rate)', lw=0.8, alpha=0.8, color='crimson')
    ax.plot(t_plat, np.degrees(gyro_p[:, 1]), label=r'$\omega_y$ (Pitch rate)', lw=0.8, alpha=0.8, color='forestgreen')
    ax.plot(t_plat, np.degrees(gyro_p[:, 2]), label=r'$\omega_z$ (Yaw rate)', lw=0.8, alpha=0.8, color='royalblue')
    ax.set_title('Platform IMU 静态三轴角速度时程 (Wheeltec H30 @ 200 Hz)', fontsize=12)
    ax.set_xlabel('时间 t (s)')
    ax.set_ylabel('角速度 (deg/s)')
    ax.grid(True, ls='--', alpha=0.5)
    ax.legend(loc='upper right')
    fig.tight_layout()
    fig.savefig(plots_dir / '03_platform_imu_gyro.png')
    plt.close(fig)

    # Plot 4: Platform IMU Accel
    fig, ax = plt.subplots(figsize=(10, 4.5), dpi=200)
    ax.plot(t_plat, acc_p[:, 0], label=r'$a_x$', lw=0.8, alpha=0.8, color='crimson')
    ax.plot(t_plat, acc_p[:, 1], label=r'$a_y$', lw=0.8, alpha=0.8, color='forestgreen')
    ax.plot(t_plat, acc_p[:, 2], label=r'$a_z$', lw=0.8, alpha=0.8, color='royalblue')
    ax.set_title('Platform IMU 静态三轴比力/加速度时程 (Wheeltec H30 @ 200 Hz)', fontsize=12)
    ax.set_xlabel('时间 t (s)')
    ax.set_ylabel('比力加速度 (m/s²)')
    ax.grid(True, ls='--', alpha=0.5)
    ax.legend(loc='upper right')
    fig.tight_layout()
    fig.savefig(plots_dir / '04_platform_imu_accel.png')
    plt.close(fig)

    # Plot 5: IMU Accel Norm Comparison
    fig, ax = plt.subplots(figsize=(10, 4.5), dpi=200)
    ax.plot(t_base, norm_acc_b, label=f'Base IMU ||a|| (均值: {np.mean(norm_acc_b):.4f} m/s²)', lw=0.8, alpha=0.8, color='blue')
    ax.plot(t_plat, norm_acc_p, label=f'Platform IMU ||a|| (均值: {np.mean(norm_acc_p):.4f} m/s²)', lw=0.8, alpha=0.8, color='red')
    ax.axhline(9.80665, color='black', ls='--', lw=1.2, label='标准重力 g0 = 9.80665 m/s²')
    ax.set_title('双 IMU 静态比力模长与重力基准线对比 (区分静态重力比力与零加速度)', fontsize=12)
    ax.set_xlabel('时间 t (s)')
    ax.set_ylabel('加速度模长 ||a|| (m/s²)')
    ax.set_ylim([9.70, 9.92])
    ax.grid(True, ls='--', alpha=0.5)
    ax.legend(loc='lower right')
    fig.tight_layout()
    fig.savefig(plots_dir / '05_imu_accel_norm_comparison.png')
    plt.close(fig)

    # Plot 6: Quaternion and Attitude Fluctuation
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10, 6.5), sharex=True, dpi=200)
    ax1.plot(t_base, att_fluct_b_deg, label='Base IMU 姿态相对漂移', lw=0.8, color='blue')
    ax1.plot(t_plat, att_fluct_p_deg, label='Platform IMU 姿态相对漂移', lw=0.8, color='red')
    ax1.set_ylabel('相对初始角偏差 (deg)')
    ax1.set_title('双 IMU 姿态波动与相对初始漂移量 (60 秒静止段)', fontsize=12)
    ax1.grid(True, ls='--', alpha=0.5)
    ax1.legend(loc='upper left')

    ax2.plot(t_base, quat_err_b, label='Base 四元数归一化误差 | ||q|| - 1 |', lw=0.8, color='purple')
    ax2.plot(t_plat, quat_err_p, label='Platform 四元数归一化误差 | ||q|| - 1 |', lw=0.8, color='darkorange')
    ax2.set_xlabel('时间 t (s)')
    ax2.set_ylabel('归一化残差')
    ax2.set_yscale('log')
    ax2.grid(True, ls='--', alpha=0.5)
    ax2.legend(loc='upper right')
    fig.tight_layout()
    fig.savefig(plots_dir / '06_imu_attitude_fluctuation.png')
    plt.close(fig)

    # Plot 7: Dual IMU Relative Attitude
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10, 6.5), sharex=True, dpi=200)
    t_com = t_base[:n_common]
    ax1.plot(t_com, rel_angles_deg, label=r'相对姿态夹角 $\theta_{BP}$', color='darkgreen', lw=1.0)
    ax1.set_title(r'双 IMU 相对姿态 $R_{BP} = R_B^T R_P$ 变化 (均值: ' + f'{np.mean(rel_angles_deg):.4f}°, 极差: {np.ptp(rel_angles_deg):.4f}°)', fontsize=12)
    ax1.set_ylabel('相对夹角 (deg)')
    ax1.grid(True, ls='--', alpha=0.5)
    ax1.legend(loc='upper right')

    ax2.plot(t_com, rel_rpy_deg[:, 0], label='Relative Roll (X)', lw=0.8)
    ax2.plot(t_com, rel_rpy_deg[:, 1], label='Relative Pitch (Y)', lw=0.8)
    ax2.plot(t_com, rel_rpy_deg[:, 2], label='Relative Yaw (Z)', lw=0.8)
    ax2.set_xlabel('时间 t (s)')
    ax2.set_ylabel('相对欧拉角 (deg)')
    ax2.grid(True, ls='--', alpha=0.5)
    ax2.legend(loc='upper right')
    fig.tight_layout()
    fig.savefig(plots_dir / '07_dual_imu_relative_attitude.png')
    plt.close(fig)

    # Plot 8: Motor Raw Steps and q
    t_joint = (np.array([r['monotonic_ns'] for r in joint_records], dtype=np.float64) - joint_records[0]['monotonic_ns']) / 1e9
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10, 6.5), sharex=True, dpi=200)
    for i in range(6):
        ax1.plot(t_joint, raw_steps[:, i], label=f'Axis {i+1}', lw=1.0)
    ax1.set_title('六轴驱动副直线编码器原始读数 (raw_steps)', fontsize=12)
    ax1.set_ylabel('步数 (steps)')
    ax1.grid(True, ls='--', alpha=0.5)
    ax1.legend(loc='upper right', ncol=3)

    for i in range(6):
        ax2.plot(t_joint, q_geom[:, i] * 1000.0, label=f'Axis {i+1} q', lw=1.0)
    ax2.set_title('六轴运动学滑块坐标 q (解耦 25 mm 坐标偏置后, q = s + 0.025 m)', fontsize=12)
    ax2.set_xlabel('时间 t (s)')
    ax2.set_ylabel('滑块高度 q (mm)')
    ax2.grid(True, ls='--', alpha=0.5)
    ax2.legend(loc='upper right', ncol=3)
    fig.tight_layout()
    fig.savefig(plots_dir / '08_motor_raw_steps_and_q.png')
    plt.close(fig)

    # Plot 9: Motor Timing Dispersion
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10, 6.0), dpi=200)
    ax1.hist(total_scan_spread_ms, bins=25, color='teal', edgecolor='black', alpha=0.7)
    ax1.set_title(f'六轴完整轮询耗时分布 (t_ID6 - t_ID1, 均值: {np.mean(total_scan_spread_ms):.2f} ms, std: {np.std(total_scan_spread_ms):.2f} ms)', fontsize=12)
    ax1.set_xlabel('6 轴扫描总跨度 (ms)')
    ax1.set_ylabel('频数 (样本数)')
    ax1.grid(True, ls='--', alpha=0.5)

    for i in range(5):
        ax2.plot(t_joint, d_axis_ms[:, i], label=f'ID{i+1}->ID{i+2} (均值: {np.mean(d_axis_ms[:, i]):.2f} ms)', lw=0.8, alpha=0.7)
    ax2.set_title('逐轴接收完成时间差 (per_axis_rx_done_monotonic_ns 间隙)', fontsize=12)
    ax2.set_xlabel('时间 t (s)')
    ax2.set_ylabel('相继两轴时间差 (ms)')
    ax2.grid(True, ls='--', alpha=0.5)
    ax2.legend(loc='upper right', ncol=3)
    fig.tight_layout()
    fig.savefig(plots_dir / '09_motor_timing_dispersion.png')
    plt.close(fig)

    # Plot 10: FK Pose Timeseries
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10, 6.5), sharex=True, dpi=200)
    ax1.plot(t_joint, fk_poses[:, 0] * 1000.0, label=f'X (均值: {np.mean(fk_poses[:, 0]*1000):.3f} mm)', lw=1.0)
    ax1.plot(t_joint, fk_poses[:, 1] * 1000.0, label=f'Y (均值: {np.mean(fk_poses[:, 1]*1000):.3f} mm)', lw=1.0)
    ax1.plot(t_joint, fk_poses[:, 2] * 1000.0, label=f'Z (均值: {np.mean(fk_poses[:, 2]*1000):.3f} mm)', lw=1.0)
    ax1.set_title('6PUS 闭链正运动学 (FK) 末端位置时程 [x, y, z]', fontsize=12)
    ax1.set_ylabel('位置 (mm)')
    ax1.grid(True, ls='--', alpha=0.5)
    ax1.legend(loc='upper right')

    ax2.plot(t_joint, np.degrees(fk_poses[:, 3]), label=f'Roll (均值: {np.mean(np.degrees(fk_poses[:, 3])):.3f}°)', lw=1.0)
    ax2.plot(t_joint, np.degrees(fk_poses[:, 4]), label=f'Pitch (均值: {np.mean(np.degrees(fk_poses[:, 4])):.3f}°)', lw=1.0)
    ax2.plot(t_joint, np.degrees(fk_poses[:, 5]), label=f'Yaw (均值: {np.mean(np.degrees(fk_poses[:, 5])):.3f}°)', lw=1.0)
    ax2.set_title('6PUS 闭链正运动学 (FK) 末端姿态时程 [Roll, Pitch, Yaw]', fontsize=12)
    ax2.set_xlabel('时间 t (s)')
    ax2.set_ylabel('姿态角 (deg)')
    ax2.grid(True, ls='--', alpha=0.5)
    ax2.legend(loc='upper right')
    fig.tight_layout()
    fig.savefig(plots_dir / '10_fk_pose_timeseries.png')
    plt.close(fig)

    print("All 10 plots successfully saved to plots/")
    print("\n[COMPLETE] Analysis script finished successfully.")


if __name__ == '__main__':
    main()
