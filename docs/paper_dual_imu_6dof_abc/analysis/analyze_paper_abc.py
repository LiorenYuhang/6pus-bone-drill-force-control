"""Unified offline analysis for Paper Experiments A, B, and C.

- Experiment A: Original Force (native dual IMU + 3-DoF attitude, locked XYZ)
- Experiment B: Original Force + M closed-chain kinematic fusion only (3-DoF attitude, locked XYZ)
- Experiment C: M closed-chain kinematic fusion + 6-DoF task-space pose & velocity-damping Force
"""
import json
from pathlib import Path
import sys

import numpy as np
from scipy import signal
from scipy.spatial.transform import Rotation

PKG_DIR = Path(__file__).resolve().parents[1]
REPO_ROOT = PKG_DIR.parents[1]
sys.path.insert(0, str(REPO_ROOT / 'bone_ws/src/pus6_force_control'))

from pus6_force_control.active_stabilization import valid_quaternion
from pus6_force_control.position_attitude_math import (
    apply_z90_transform,
    compute_so3_platform_error,
    quat_to_rot_matrix,
    relative_quat,
)

DATA_DIR = PKG_DIR / 'data'
DIR_A = DATA_DIR / 'paper_exp_A_native_force_20261208'
DIR_B = DATA_DIR / 'paper_exp_B_m_fusion_20261210'
DIR_C = DATA_DIR / 'paper_exp_C_m_6dof_force_20261208'
OUT_JSON = Path(__file__).resolve().parent / 'paper_abc_summary.json'


def load_jsonl(path):
    with open(path) as f:
        return [json.loads(line) for line in f if line.strip()]


def h1_transfer(x, y, fs=50.0, nperseg=256):
    n = min(len(x), len(y))
    nperseg = min(nperseg, n)
    f, pxx = signal.welch(x, fs=fs, nperseg=nperseg)
    _, pyy = signal.welch(y, fs=fs, nperseg=nperseg)
    _, pyx = signal.csd(x, y, fs=fs, nperseg=nperseg)
    with np.errstate(divide='ignore', invalid='ignore'):
        h1 = np.where(pxx > 1e-12, np.abs(pyx) / pxx, np.nan)
        phase_deg = np.rad2deg(np.angle(pyx))
        coh = np.where((pxx * pyy) > 1e-24, (np.abs(pyx) ** 2) / (pxx * pyy), 0.0)
    return f, h1, phase_deg, coh, pxx


def extract_unified_native(d, has_m=False):
    rows = load_jsonl(d / 'tracking.jsonl')
    op = {e['event']: e['ns'] for e in load_jsonl(d / 'operator_events.jsonl')}
    child = json.loads((d / 'motion_child_report.json').read_text())
    parent_cfg = json.loads((d / 'motion_parent_configuration.json').read_text())
    hold_n = np.asarray(child['hold_forces_g'], dtype=float) * 9.80665 / 1000.0

    ref_map = {}
    if has_m and (d / 'parent_reference_details.jsonl').exists():
        for r in load_jsonl(d / 'parent_reference_details.jsonl'):
            ref_map[r['command_seq']] = r['attitude']

    imu_ref = parent_cfg['plan']['imu_reference']
    r0 = Rotation.from_euler('xyz', imu_ref['pose_m_rad'][3:]).as_matrix()
    qb0 = valid_quaternion(imu_ref['sample']['base_q_xyzw'])
    qp0 = valid_quaternion(imu_ref['sample']['platform_q_xyzw'])

    t0 = rows[0]['ns']
    t_s = np.array([(r['ns'] - t0) * 1e-9 for r in rows])
    seqs = np.array([r['uart_cycle_sequence'] for r in rows])

    native_base_rot_deg = []
    native_plat_err_deg = []
    fused_plat_err_deg = []
    m_valid = []
    p_bp_mm = []
    v_bp_mm_s = []

    for r in rows:
        att = ref_map.get(r['command_seq'], r['attitude']) if has_m else r['attitude']
        native_imu = att.get('native_imu', att.get('imu', {}))
        bq = native_imu.get('base_q_xyzw')
        pq = native_imu.get('platform_q_xyzw')
        if bq is not None and pq is not None:
            rb = quat_to_rot_matrix(apply_z90_transform(relative_quat(qb0, bq)))
            relp = quat_to_rot_matrix(apply_z90_transform(relative_quat(qp0, pq)))
            rp = r0 @ relp
            _, err_rad = compute_so3_platform_error(r0, rp)
            native_base_rot_deg.append(np.rad2deg(Rotation.from_matrix(rb).as_rotvec()))
            native_plat_err_deg.append(np.rad2deg(err_rad))
        else:
            native_base_rot_deg.append([np.nan] * 3)
            native_plat_err_deg.append([np.nan] * 3)

        pe_fused = att.get('platform_error_world_rad')
        fused_plat_err_deg.append(np.rad2deg(pe_fused) if pe_fused is not None else [np.nan] * 3)

        if has_m and 'm_valid' in att:
            m_valid.append(bool(att['m_valid']))
            if att['m_valid']:
                p_bp_mm.append(np.asarray(att['p_bp_m']) * 1e3)
                v_bp_mm_s.append(np.asarray(att['v_bp_m_s']) * 1e3)

    native_base_rot_deg = np.array(native_base_rot_deg)
    native_plat_err_deg = np.array(native_plat_err_deg)
    fused_plat_err_deg = np.array(fused_plat_err_deg)
    base_norm = np.linalg.norm(native_base_rot_deg, axis=1)
    plat_norm = np.linalg.norm(native_plat_err_deg, axis=1)

    steps = np.array([r['actual_positions_steps'] for r in rows])
    min_margin_steps = float(min(np.min(steps - 200.0), np.min(1800.0 - steps)))
    currents = np.abs(np.array([r['currents_ma'] for r in rows]))
    faults = np.array([r['fault_codes'] for r in rows])
    force_lim = np.any(np.array([r['absolute_force_limited_axes'] for r in rows], dtype=bool), axis=1)
    target_n = np.array([r['target_force_g'] for r in rows]) * 9.80665 / 1000.0
    inc_force_n = target_n - hold_n[None, :]
    wake_ms = np.array([r['wake_lateness_ns'] * 1e-6 for r in rows])
    cycle_ms = np.array([r['cycle_ms'] for r in rows])

    t_dist_start = (op['disturbance_prompt'] - t0) * 1e-9
    t_dist_stop = (op['disturbance_stop_prompt'] - t0) * 1e-9

    mask_dist = (t_s >= t_dist_start) & (t_s <= t_dist_stop) & np.isfinite(base_norm) & np.isfinite(plat_norm)
    mask_rec30 = (t_s >= t_dist_stop) & (t_s <= min(t_s[-1], t_dist_stop + 30.0)) & np.isfinite(plat_norm)

    base_rms = float(np.sqrt(np.mean(base_norm[mask_dist] ** 2)))
    plat_rms = float(np.sqrt(np.mean(plat_norm[mask_dist] ** 2)))
    base_peak = float(np.max(base_norm[mask_dist]))
    plat_peak = float(np.max(plat_norm[mask_dist]))

    dt = np.diff(t_s[mask_dist])
    vel = np.diff(native_base_rot_deg[mask_dist], axis=0) / dt[:, None]
    base_vel_rms = float(np.sqrt(np.mean(np.sum(vel ** 2, axis=1))))

    per_axis_base_rms = np.sqrt(np.mean(native_base_rot_deg[mask_dist] ** 2, axis=0))
    per_axis_plat_rms = np.sqrt(np.mean(native_plat_err_deg[mask_dist] ** 2, axis=0))
    per_axis_gain = per_axis_plat_rms / per_axis_base_rms

    dist_idx = np.flatnonzero(mask_dist)
    block_gains = []
    for start in range(0, len(dist_idx) - 99, 100):
        bi = dist_idx[start:start + 100]
        br = float(np.sqrt(np.mean(base_norm[bi] ** 2)))
        pr = float(np.sqrt(np.mean(plat_norm[bi] ** 2)))
        if br > 1.0:
            block_gains.append(pr / br)

    rec_t = t_s[mask_rec30] - t_dist_stop
    rec_e = plat_norm[mask_rec30]
    rec_times = {}
    for thr in (0.5, 1.0):
        rec_times[thr] = None
        ok = rec_e <= thr
        for i in range(len(ok) - 50):
            if np.all(ok[i:i + 50]):
                rec_times[thr] = float(rec_t[i])
                break

    def tail_rms(a, b):
        m = (t_s >= t_dist_stop + a) & (t_s <= min(t_s[-1], t_dist_stop + b)) & np.isfinite(plat_norm)
        return float(np.sqrt(np.mean(plat_norm[m] ** 2))) if np.any(m) else None

    h1_axes = []
    for ax in range(3):
        f, h1, ph, coh, pxx = h1_transfer(native_base_rot_deg[mask_dist, ax], native_plat_err_deg[mask_dist, ax])
        h1_axes.append(dict(f=f, h1=h1, phase_deg=ph, coh=coh, pxx=pxx))

    m_vs_native_deg = None
    if has_m:
        diff = native_plat_err_deg[mask_dist] - fused_plat_err_deg[mask_dist]
        valid_d = np.isfinite(diff).all(axis=1)
        if np.any(valid_d):
            m_vs_native_deg = float(np.sqrt(np.mean(np.sum(diff[valid_d] ** 2, axis=1))))

    target_poses = np.array([r['target_pose_m_rad'] for r in rows])
    target_xyz_range_mm = (np.ptp(target_poses[mask_dist, :3], axis=0) * 1e3).tolist()

    return dict(
        dataset=d.name,
        trajectory=parent_cfg['plan'].get('trajectory'),
        outcome=child['outcome'],
        mode3_confirmed=child['all_mode3_confirmed'],
        mode0_exit_confirmed=child['all_mode0_exit_confirmed'],
        total_frames=len(rows),
        dist_duration_s=float(t_dist_stop - t_dist_start),
        rec_window_s=float(min(30.0, t_s[-1] - t_dist_stop)),
        seq_gaps=int(np.sum(np.diff(seqs) != 1)),
        wake_p95_ms=float(np.percentile(wake_ms, 95)),
        cycle_p95_ms=float(np.percentile(cycle_ms, 95)),
        fault_nonzero=int(np.sum(faults != 0)),
        max_current_ma=int(np.max(currents)),
        min_stroke_margin_mm=min_margin_steps * 0.025,
        peak_force_n=float(np.max(np.abs(target_n))),
        inc_force_rms_n=float(np.sqrt(np.mean(inc_force_n[mask_dist] ** 2))),
        force_limited_frames=int(np.sum(force_lim)),
        base_rms_deg=base_rms,
        base_peak_deg=base_peak,
        base_vel_rms_deg_s=base_vel_rms,
        plat_rms_deg=plat_rms,
        plat_peak_deg=plat_peak,
        norm_gain_rms=plat_rms / base_rms,
        norm_gain_peak=plat_peak / base_peak,
        vel_norm_lag_s=plat_rms / base_vel_rms,
        block_gain_mean=float(np.mean(block_gains)) if block_gains else None,
        block_gain_std=float(np.std(block_gains)) if block_gains else None,
        per_axis_base_rms=per_axis_base_rms.tolist(),
        per_axis_plat_rms=per_axis_plat_rms.tolist(),
        per_axis_gain=per_axis_gain.tolist(),
        rec_time_05deg_s=rec_times[0.5],
        rec_time_10deg_s=rec_times[1.0],
        rec_rms_10_30s=tail_rms(10.0, 30.0),
        rec_rms_25_30s=tail_rms(25.0, 30.0),
        m_valid_frames=int(sum(m_valid)) if m_valid else None,
        m_total_stabilize=len(m_valid) if m_valid else None,
        m_fallback_frames=int(len(m_valid) - sum(m_valid)) if m_valid else None,
        m_vs_native_rms_deg=m_vs_native_deg,
        target_xyz_range_mm=target_xyz_range_mm,
        _h1=h1_axes,
    )


def main():
    ra = extract_unified_native(DIR_A, has_m=False)
    rb = extract_unified_native(DIR_B, has_m=True)
    rc = extract_unified_native(DIR_C, has_m=True)

    common_h1 = []
    for ax, ax_name in enumerate(('Roll', 'Pitch', 'Yaw')):
        ha, hb, hc = ra['_h1'][ax], rb['_h1'][ax], rc['_h1'][ax]
        thr_a = 0.02 * np.nanmax(ha['pxx'])
        thr_b = 0.02 * np.nanmax(hb['pxx'])
        thr_c = 0.02 * np.nanmax(hc['pxx'])
        valid = (
            (ha['f'] > 0) & (ha['f'] <= 5.0)
            & (ha['coh'] >= 0.6) & (hb['coh'] >= 0.6) & (hc['coh'] >= 0.6)
            & (ha['pxx'] >= thr_a) & (hb['pxx'] >= thr_b) & (hc['pxx'] >= thr_c)
        )
        pts = [
            dict(
                freq_hz=float(ha['f'][i]),
                A_h1=float(ha['h1'][i]), A_coh=float(ha['coh'][i]),
                B_h1=float(hb['h1'][i]), B_coh=float(hb['coh'][i]),
                C_h1=float(hc['h1'][i]), C_coh=float(hc['coh'][i]),
            )
            for i in np.flatnonzero(valid)
        ]
        common_h1.append(dict(axis=ax_name, count=len(pts), points=pts))

    summary = dict(
        A={k: v for k, v in ra.items() if not k.startswith('_')},
        B={k: v for k, v in rb.items() if not k.startswith('_')},
        C={k: v for k, v in rc.items() if not k.startswith('_')},
        common_h1_3way=common_h1,
    )
    OUT_JSON.write_text(json.dumps(summary, indent=2, ensure_ascii=False) + '\n')
    print(f'Wrote {OUT_JSON}')


if __name__ == '__main__':
    main()
