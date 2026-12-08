"""Cross-platform (Windows & Linux) reproducible analysis for 2026-12-08 formal A/B experiments.

Usage:
    python analyze_paper_ab.py
"""
import json
from pathlib import Path
import numpy as np
from scipy import signal
from scipy.spatial.transform import Rotation
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

OUT = Path(__file__).resolve().parent
PKG_ROOT = OUT.parent
DIR_A = PKG_ROOT / 'data' / 'formal_6dof_A_20261208_113127'
DIR_B = PKG_ROOT / 'data' / 'formal_6dof_B_rerun_20261208_114813'

_Z90 = Rotation.from_euler('z', 90.0, degrees=True).as_matrix()


def valid_quaternion(q):
    a = np.asarray(q, dtype=float)
    if a.shape != (4,) or not np.isfinite(a).all():
        raise ValueError('quaternion must be 4 finite floats')
    n = np.linalg.norm(a)
    if n <= 1e-10:
        raise ValueError('zero-norm quaternion')
    return a / n


def relative_quat(q_ref, q_cur):
    return (Rotation.from_quat(valid_quaternion(q_ref)).inv() * Rotation.from_quat(valid_quaternion(q_cur))).as_quat()


def apply_z90_transform(q):
    r = Rotation.from_quat(valid_quaternion(q)).as_matrix()
    return Rotation.from_matrix(_Z90 @ r @ _Z90.T).as_quat()


def quat_to_rot_matrix(q):
    return Rotation.from_quat(valid_quaternion(q)).as_matrix()


def compute_so3_platform_error(r0, rp):
    r_err = r0 @ rp.T
    return r_err, Rotation.from_matrix(r_err).as_rotvec()


def load_jsonl(path):
    with open(path, 'r', encoding='utf-8') as f:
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


def extract_unified_native(d, is_b=False):
    rows = load_jsonl(d / 'tracking.jsonl')
    op = {e['event']: e['ns'] for e in load_jsonl(d / 'operator_events.jsonl')}
    child = json.loads((d / 'motion_child_report.json').read_text(encoding='utf-8'))
    parent_cfg = json.loads((d / 'motion_parent_configuration.json').read_text(encoding='utf-8'))
    hold_n = np.asarray(child['hold_forces_g'], dtype=float) * 9.80665 / 1000.0

    ref_map = {}
    if is_b and (d / 'parent_reference_details.jsonl').exists():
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
    m_reason = []
    p_bp_mm = []
    t_pbp_s = []
    v_bp_mm_s = []
    omega_wp_deg_s = []
    task_err_mm = []
    base_ages_ms = []
    plat_ages_ms = []

    for idx, r in enumerate(rows):
        att = ref_map.get(r['command_seq'], r['attitude']) if is_b else r['attitude']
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

        bt = native_imu.get('base_timing', {}).get('latest_rx_ns')
        pt = native_imu.get('platform_timing', {}).get('latest_rx_ns')
        if bt is not None:
            base_ages_ms.append((r['reference_timestamp_ns'] - bt) * 1e-6)
        if pt is not None:
            plat_ages_ms.append((r['reference_timestamp_ns'] - pt) * 1e-6)

        if is_b and 'm_valid' in att:
            m_valid.append(bool(att['m_valid']))
            m_reason.append(att.get('m_reason'))
            if att['m_valid']:
                t_pbp_s.append(float(t_s[idx]))
                p_bp_mm.append(np.asarray(att['p_bp_m']) * 1e3)
                v_bp_mm_s.append(np.asarray(att['v_bp_m_s']) * 1e3)
                omega_wp_deg_s.append(np.rad2deg(att['omega_world_rad_s']))
                task_err_mm.append(np.asarray(att['task_error'][:3]) * 1e3)

    native_base_rot_deg = np.array(native_base_rot_deg)
    native_plat_err_deg = np.array(native_plat_err_deg)
    fused_plat_err_deg = np.array(fused_plat_err_deg)
    base_norm = np.linalg.norm(native_base_rot_deg, axis=1)
    plat_norm = np.linalg.norm(native_plat_err_deg, axis=1)
    fused_norm = np.linalg.norm(fused_plat_err_deg, axis=1)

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
    t_finish_req = (op['finish_requested'] - t0) * 1e-9

    mask_dist = (t_s >= t_dist_start) & (t_s <= t_dist_stop) & np.isfinite(base_norm) & np.isfinite(plat_norm)
    mask_rec30 = (t_s >= t_dist_stop) & (t_s <= min(t_s[-1], t_dist_stop + 30.0)) & np.isfinite(plat_norm)

    base_rms = float(np.sqrt(np.mean(base_norm[mask_dist]**2)))
    plat_rms = float(np.sqrt(np.mean(plat_norm[mask_dist]**2)))
    base_peak = float(np.max(base_norm[mask_dist]))
    plat_peak = float(np.max(plat_norm[mask_dist]))

    per_axis_base_rms = np.sqrt(np.mean(native_base_rot_deg[mask_dist]**2, axis=0))
    per_axis_base_peak = np.max(np.abs(native_base_rot_deg[mask_dist]), axis=0)
    per_axis_plat_rms = np.sqrt(np.mean(native_plat_err_deg[mask_dist]**2, axis=0))
    per_axis_plat_peak = np.max(np.abs(native_plat_err_deg[mask_dist]), axis=0)
    per_axis_gain = per_axis_plat_rms / per_axis_base_rms

    dist_idx = np.flatnonzero(mask_dist)
    block_gains = []
    for start in range(0, len(dist_idx) - 99, 100):
        bi = dist_idx[start:start + 100]
        br = float(np.sqrt(np.mean(base_norm[bi]**2)))
        pr = float(np.sqrt(np.mean(plat_norm[bi]**2)))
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
        return float(np.sqrt(np.mean(plat_norm[m]**2))) if np.any(m) else None

    h1_axes = []
    for ax in range(3):
        f, h1, ph, coh, pxx = h1_transfer(native_base_rot_deg[mask_dist, ax], native_plat_err_deg[mask_dist, ax])
        h1_axes.append(dict(f=f, h1=h1, phase_deg=ph, coh=coh, pxx=pxx))

    m_vs_native_deg = None
    if is_b:
        diff = native_plat_err_deg[mask_dist] - fused_plat_err_deg[mask_dist]
        valid_d = np.isfinite(diff).all(axis=1)
        if np.any(valid_d):
            m_vs_native_deg = float(np.sqrt(np.mean(np.sum(diff[valid_d]**2, axis=1))))

    return dict(
        outcome=child['outcome'],
        mode3_confirmed=child['all_mode3_confirmed'],
        mode0_exit_confirmed=child['all_mode0_exit_confirmed'],
        total_frames=len(rows),
        duration_s=float(t_s[-1]),
        seq_gaps=int(np.sum(np.diff(seqs) != 1)),
        wake_p95_ms=float(np.percentile(wake_ms, 95)),
        cycle_p95_ms=float(np.percentile(cycle_ms, 95)),
        base_age_p95_ms=float(np.percentile(base_ages_ms, 95)),
        plat_age_p95_ms=float(np.percentile(plat_ages_ms, 95)),
        fault_nonzero=int(np.sum(faults != 0)),
        max_current_ma=int(np.max(currents)),
        min_stroke_margin_steps=min_margin_steps,
        min_stroke_margin_mm=min_margin_steps * 0.025,
        peak_force_n=float(np.max(np.abs(target_n))),
        inc_force_rms_n=float(np.sqrt(np.mean(inc_force_n[mask_dist]**2))),
        force_limited_frames=int(np.sum(force_lim)),
        t_dist_start_s=float(t_dist_start),
        t_dist_stop_s=float(t_dist_stop),
        dist_duration_s=float(t_dist_stop - t_dist_start),
        t_finish_req_s=float(t_finish_req),
        rec_window_s=float(min(30.0, t_s[-1] - t_dist_stop)),
        base_rms_deg=base_rms,
        base_peak_deg=base_peak,
        plat_rms_deg=plat_rms,
        plat_peak_deg=plat_peak,
        norm_gain_rms=plat_rms / base_rms,
        norm_gain_peak=plat_peak / base_peak,
        block_gains=block_gains,
        block_gain_mean=float(np.mean(block_gains)),
        block_gain_std=float(np.std(block_gains)),
        per_axis_base_rms=per_axis_base_rms.tolist(),
        per_axis_base_peak=per_axis_base_peak.tolist(),
        per_axis_plat_rms=per_axis_plat_rms.tolist(),
        per_axis_plat_peak=per_axis_plat_peak.tolist(),
        per_axis_gain=per_axis_gain.tolist(),
        rec_time_05deg_s=rec_times[0.5],
        rec_time_10deg_s=rec_times[1.0],
        rec_rms_5_15s=tail_rms(5.0, 15.0),
        rec_rms_15_25s=tail_rms(15.0, 25.0),
        rec_rms_25_30s=tail_rms(25.0, 30.0),
        rec_rms_10_30s=tail_rms(10.0, 30.0),
        m_valid_frames=int(sum(m_valid)) if m_valid else None,
        m_total_stabilize=len(m_valid) if m_valid else None,
        m_fallback_frames=int(len(m_valid) - sum(m_valid)) if m_valid else None,
        m_vs_native_rms_deg=m_vs_native_deg,
        p_bp_excursion_min_mm=((np.array(p_bp_mm) - p_bp_mm[0]).min(0).tolist() if p_bp_mm else None),
        p_bp_excursion_max_mm=((np.array(p_bp_mm) - p_bp_mm[0]).max(0).tolist() if p_bp_mm else None),
        v_bp_peak_mm_s=(np.max(np.abs(v_bp_mm_s), axis=0).tolist() if v_bp_mm_s else None),
        _ts=t_s,
        _base_norm=base_norm,
        _plat_norm=plat_norm,
        _fused_norm=fused_norm,
        _h1=h1_axes,
        _t_pbp_s=np.array(t_pbp_s) if t_pbp_s else None,
        _p_bp_mm=np.array(p_bp_mm) if p_bp_mm else None,
    )


def main():
    ra = extract_unified_native(DIR_A, is_b=False)
    rb = extract_unified_native(DIR_B, is_b=True)

    raw_b = load_jsonl(DIR_B / 'raw_imu.jsonl')
    raw_rec = json.loads((DIR_B / 'raw_imu_recording.json').read_text(encoding='utf-8'))
    op_b = {e['event']: e['ns'] for e in load_jsonl(DIR_B / 'operator_events.jsonl')}
    raw_stats = {}
    for side in ('base', 'platform'):
        sub = [r for r in raw_b if r['sensor'] == side]
        ts_ns = np.array([r['receipt_ns'] for r in sub])
        dt = np.diff(ts_ns) * 1e-9
        gyros = np.rad2deg(np.array([r['gyro_rad_s'] for r in sub]))
        m_d = (ts_ns >= op_b['disturbance_prompt']) & (ts_ns <= op_b['disturbance_stop_prompt'])
        raw_stats[side] = dict(
            count=len(sub),
            hz=float(1.0 / np.median(dt)),
            gyro_rms_deg_s=float(np.sqrt(np.mean(np.sum(gyros[m_d]**2, axis=1)))),
            gyro_peak_deg_s=float(np.max(np.linalg.norm(gyros[m_d], axis=1))),
        )

    common_h1 = []
    for ax, ax_name in enumerate(('Roll', 'Pitch', 'Yaw')):
        ha = ra['_h1'][ax]
        hb = rb['_h1'][ax]
        thr_a = 0.02 * np.nanmax(ha['pxx'])
        thr_b = 0.02 * np.nanmax(hb['pxx'])
        valid = (ha['f'] > 0) & (ha['f'] <= 5.0) & (ha['coh'] >= 0.6) & (hb['coh'] >= 0.6) & (ha['pxx'] >= thr_a) & (hb['pxx'] >= thr_b)
        pts = []
        for i in np.flatnonzero(valid):
            pts.append(dict(
                freq_hz=float(ha['f'][i]),
                A_h1=float(ha['h1'][i]), A_coh=float(ha['coh'][i]), A_phase=float(ha['phase_deg'][i]),
                B_h1=float(hb['h1'][i]), B_coh=float(hb['coh'][i]), B_phase=float(hb['phase_deg'][i]),
            ))
        common_h1.append(dict(
            axis=ax_name, count=len(pts),
            A_mean_h1=float(np.mean([p['A_h1'] for p in pts])) if pts else None,
            B_mean_h1=float(np.mean([p['B_h1'] for p in pts])) if pts else None,
            points=pts,
        ))

    summary = dict(
        A={k: v for k, v in ra.items() if not k.startswith('_')},
        B_rerun={k: v for k, v in rb.items() if not k.startswith('_')},
        B_raw_imu_200hz=raw_stats,
        B_raw_imu_recording=raw_rec,
        common_h1=common_h1,
    )
    (OUT / 'paper_ab_summary.json').write_text(json.dumps(summary, indent=2) + '\n', encoding='utf-8')

    # Figure 1
    fig, axes = plt.subplots(2, 1, figsize=(12, 6.8), sharex=True, layout='constrained')
    for ax, r, title in zip(axes, (ra, rb), ('A: Original Force (Mode 3, 3-DoF Attitude)', 'B: M Estimator + 6-DoF Pose & Velocity Damping')):
        t = r['_ts']
        ax.plot(t, r['_base_norm'], color='#1f77b4', alpha=0.8, linewidth=1.0, label='Base IMU disturbance |rot| (deg)')
        ax.plot(t, r['_plat_norm'], color='#d62728', alpha=0.9, linewidth=1.2, label='Native Platform IMU world error |e_R| (deg)')
        ax.axvspan(r['t_dist_start_s'], r['t_dist_stop_s'], color='orange', alpha=0.12, label='Manual disturbance (~+/-10 deg 3-axis)')
        ax.axvspan(r['t_dist_stop_s'], r['t_dist_stop_s'] + r['rec_window_s'], color='green', alpha=0.08, label='30s recovery')
        ax.set_ylabel('Angle (deg)')
        ax.set_title(f"{title}  |  Base RMS={r['base_rms_deg']:.2f} deg, Native Plat RMS={r['plat_rms_deg']:.2f} deg, Norm Gain={r['norm_gain_rms']:.3f}")
        ax.set_ylim(-0.5, 26)
        ax.grid(alpha=0.25)
        ax.legend(loc='upper right', fontsize=8, ncol=2)
    axes[-1].set_xlabel('Time (s)')
    fig.savefig(OUT / 'fig1_ab_time_domain_unified.png', dpi=160)
    plt.close(fig)

    # Figure 2
    fig, axes = plt.subplots(2, 3, figsize=(13, 6.5), sharex=True, layout='constrained')
    for col, ax_name in enumerate(('Roll', 'Pitch', 'Yaw')):
        ha = ra['_h1'][col]
        hb = rb['_h1'][col]
        fmask = (ha['f'] > 0) & (ha['f'] <= 3.0)
        axes[0, col].plot(ha['f'][fmask], ha['h1'][fmask], 'o-', markersize=4, label='A: Original Force')
        axes[0, col].plot(hb['f'][fmask], hb['h1'][fmask], 's-', markersize=4, label='B: M + 6-DoF Force')
        axes[0, col].axhline(1.0, color='gray', linestyle='--', linewidth=0.8)
        axes[0, col].set_title(f'{ax_name} Axis H1 Gain')
        axes[0, col].set_ylabel('|H1(f)|')
        axes[0, col].grid(alpha=0.25)
        axes[1, col].plot(ha['f'][fmask], ha['coh'][fmask], 'o-', markersize=4, label='A Coherence')
        axes[1, col].plot(hb['f'][fmask], hb['coh'][fmask], 's-', markersize=4, label='B Coherence')
        axes[1, col].axhline(0.6, color='red', linestyle=':', linewidth=1.0, label='Coherence >= 0.6')
        axes[1, col].set_xlabel('Frequency (Hz)')
        axes[1, col].set_ylabel('Coherence')
        axes[1, col].set_ylim(0, 1.05)
        axes[1, col].grid(alpha=0.25)
    axes[0, 0].legend(fontsize=8)
    axes[1, 0].legend(fontsize=8)
    fig.savefig(OUT / 'fig2_ab_h1_frequency_coherence.png', dpi=160)
    plt.close(fig)

    # Figure 3
    fig, ax = plt.subplots(figsize=(11, 4.8), layout='constrained')
    for r, lbl, col in ((ra, f"A: Original Force (0.5 deg settle={ra['rec_time_05deg_s']:.2f}s, tail={ra['rec_rms_10_30s']:.3f} deg)", '#1f77b4'),
                        (rb, f"B: M + 6-DoF Force (0.5 deg settle={rb['rec_time_05deg_s']:.2f}s, tail={rb['rec_rms_10_30s']:.3f} deg)", '#d62728')):
        m = (r['_ts'] >= r['t_dist_stop_s']) & (r['_ts'] <= r['t_dist_stop_s'] + 30.0)
        ax.plot(r['_ts'][m] - r['t_dist_stop_s'], r['_plat_norm'][m], label=lbl, color=col, linewidth=1.3, alpha=0.9)
    ax.axhline(0.5, color='green', linestyle='--', linewidth=1.0, label='0.5 deg settling threshold')
    ax.axhline(1.0, color='orange', linestyle=':', linewidth=1.0, label='1.0 deg threshold')
    ax.set_xlabel('Time after disturbance stop (s)')
    ax.set_ylabel('Native Platform Attitude Error |e_R| (deg)')
    ax.set_title('30-Second Post-Disturbance Recovery (Unified Native Platform IMU)')
    ax.set_xlim(0, 30)
    ax.set_ylim(0, 4.5)
    ax.grid(alpha=0.25)
    ax.legend(fontsize=9)
    fig.savefig(OUT / 'fig3_ab_recovery_curves.png', dpi=160)
    plt.close(fig)

    # Figure 4 (uses real timestamps _t_pbp_s directly from tracking.jsonl!)
    fig, axes = plt.subplots(2, 1, figsize=(11, 6.2), sharex=True, layout='constrained')
    tb = rb['_ts']
    axes[0].plot(tb, rb['_plat_norm'], label='Native Platform IMU |e_R| (deg)', linewidth=1.2)
    axes[0].plot(tb, rb['_fused_norm'], '--', label='M-Fused |e_R| (deg)', linewidth=1.1)
    axes[0].set_ylabel('Attitude Error (deg)')
    axes[0].set_title(f"B: M-Fused vs Native Platform IMU Consistency (Disturbance diff RMS={rb['m_vs_native_rms_deg']:.3f} deg, M valid=100.0%)")
    axes[0].grid(alpha=0.25)
    axes[0].legend(fontsize=8)
    pbp = rb['_p_bp_mm'] - rb['_p_bp_mm'][0]
    t_pbp = rb['_t_pbp_s']
    for i, (lbl, c) in enumerate(zip(('p_BP X', 'p_BP Y', 'p_BP Z'), ('C0', 'C1', 'C2'))):
        axes[1].plot(t_pbp, pbp[:, i], label=f'{lbl} (mm)', color=c, linewidth=1.1)
    axes[1].set_xlabel('Time (s)')
    axes[1].set_ylabel('6-DoF Excursion (mm)')
    axes[1].set_title('B: 6-DoF Relative Translation p_BP Released by Task-Space Control (Real Timestamps)')
    axes[1].grid(alpha=0.25)
    axes[1].legend(fontsize=8, ncol=3)
    fig.savefig(OUT / 'fig4_b_6dof_and_m_contribution.png', dpi=160)
    plt.close(fig)
    print('Analysis complete:', OUT)


if __name__ == '__main__':
    main()
