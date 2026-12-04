"""Offline reference/execution/hold review. Never opens ROS or hardware.

Positive correlation lag means the output follows the input. These lags are
descriptive for this nonstationary manual trial, not identified plant delays.
Tracking errors always use the original timestamps without lag compensation.
"""
import argparse
import csv
from collections import Counter
import json
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(ROOT/'bone_ws/src/pus6_kinematics'))
from pus6_kinematics.analytical_6pus import Analytical6PusKinematics


def read(path):
    with path.open() as f:
        return [json.loads(line) for line in f if line.strip()]


def rms(x):
    return np.sqrt(np.mean(np.asarray(x)**2, axis=0)).tolist()


def stats(x):
    x = np.asarray(x, float)
    return dict(mean=float(np.mean(x)), p50=float(np.percentile(x, 50)),
                p95=float(np.percentile(x, 95)), p99=float(np.percentile(x, 99)),
                maximum=float(np.max(x)))


def longest(mask, ns):
    runs = []
    start = None
    for i, value in enumerate(mask):
        if value and start is None:
            start = i
        if start is not None and (not value or i == len(mask)-1):
            end = i if value else i-1
            runs.append(dict(start_index=start, end_index=end,
                             duration_s=float((ns[end]-ns[start])*1e-9)))
            start = None
    return max(runs, key=lambda r: r['duration_s']) if runs else None


def lag(x, y, t):
    # Resample only within the original full-control window, two-sided OFFLINE.
    grid = np.arange(t[0], t[-1], .02)
    a, b = np.interp(grid, t, x), np.interp(grid, t, y)
    candidates = []
    for k in range(-40, 41):
        aa = a[:-k] if k > 0 else a[-k:]
        bb = b[k:] if k > 0 else b[:len(b)+k]
        if min(np.std(aa), np.std(bb)) < 1e-10:
            continue
        candidates.append((float(np.corrcoef(aa, bb)[0, 1]), k))
    if not candidates:
        return None
    correlation, k = max(candidates)
    return dict(lag_ms=k*20, correlation=correlation, boundary_hit=abs(k) == 40,
                input_std=float(np.std(a)), output_std=float(np.std(b)))


def csv_write(path, rows):
    with path.open('x', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(dict.fromkeys(k for r in rows for k in r)))
        w.writeheader()
        w.writerows(rows)


def review(session, out):
    out.mkdir(parents=True, exist_ok=False)
    control = session/'control'
    report = json.loads((session/'experiment_report.json').read_text())
    details = read(control/'parent_reference_details.jsonl')
    by_seq = {r['command_seq']: r for r in details}
    rows = read(control/'tracking.jsonl')
    ns = np.array([r['ns'] for r in rows], np.int64)
    epoch = next(r['ns'] for r in rows if r['phase'] == 'stabilize')
    t = (ns-epoch)*1e-9
    full = np.array([by_seq[r['command_seq']]['attitude'].get('stage_e_mode') == 'six_dof' for r in rows])
    req = np.array([by_seq[r['command_seq']]['target_request']['requested_pose_m_rad'] for r in rows])
    ref = np.array([r['target_pose_m_rad'] for r in rows])
    fk = np.array([r['actual_pose_m_rad'] for r in rows])
    qt = np.array([r['target_positions_steps'] for r in rows])
    qa = np.array([r['actual_positions_steps'] for r in rows])
    qraw = np.array([(np.array(by_seq[r['command_seq']]['attitude'].get('requested_q_m',
                   .05+(qt[i]-1000)*25e-6))-.05)/25e-6+1000 for i, r in enumerate(rows)])
    Rreq = Rotation.from_euler('xyz', req[:, 3:]).as_matrix()
    Rref = Rotation.from_euler('xyz', ref[:, 3:]).as_matrix()
    Rfk = Rotation.from_euler('xyz', fk[:, 3:]).as_matrix()
    shape_error = Rotation.from_matrix(Rref@Rreq.transpose(0, 2, 1)).as_rotvec()
    track_error = Rotation.from_matrix(Rfk@Rref.transpose(0, 2, 1)).as_rotvec()
    total_error = Rotation.from_matrix(Rfk@Rreq.transpose(0, 2, 1)).as_rotvec()
    axes = ['X', 'Y', 'Z', 'Roll', 'Pitch', 'Yaw']
    chain = {}
    for a, x, y in [('request_to_reference', req, ref), ('reference_to_FK', ref, fk),
                    ('request_to_FK', req, fk)]:
        chain[a] = {name: lag(x[full, i], y[full, i], t[full]) for i, name in enumerate(axes)}
    chain['joint_reference_to_actual'] = {str(i+1): lag(qt[full, i], qa[full, i], t[full]) for i in range(6)}
    pose_errors = dict(
        shape_xyz_rms_mm=rms((ref-req)[full, :3]*1000),
        shape_so3_rms_deg=rms(np.rad2deg(shape_error[full])),
        shape_so3_max_abs_deg=np.max(abs(np.rad2deg(shape_error[full])), axis=0).tolist(),
        tracking_xyz_rms_mm=rms((fk-ref)[full, :3]*1000),
        tracking_so3_rms_deg=rms(np.rad2deg(track_error[full])),
        total_xyz_rms_mm=rms((fk-req)[full, :3]*1000),
        total_so3_rms_deg=rms(np.rad2deg(total_error[full])))
    dfull = [r for r in details if r['attitude'].get('stage_e_mode') == 'six_dof']
    att = [r['attitude'] for r in dfull]
    velocities = np.array([a['reference_velocity_m_s'] for a in att])
    accelerations = np.array([a['reference_acceleration_m_s2'] for a in att])
    vlim, alim = .006283, .019928
    progress = np.array([[a['coordinated_progress'][k] for k in ['rotation', 'translation', 'coast', 'common_xyz']] for a in att])
    planned = dict(frames=len(att), original_vmax_mm_s=vlim*1000, original_amax_mm_s2=alim*1000,
        reference_velocity_max_abs_mm_s=(np.max(abs(velocities), axis=0)*1000).tolist(),
        reference_acceleration_max_abs_mm_s2=(np.max(abs(accelerations), axis=0)*1000).tolist(),
        frames_any_velocity_over_limit=int(np.sum(np.max(abs(velocities), axis=1) > vlim+1e-9)),
        frames_any_acceleration_over_limit=int(np.sum(np.max(abs(accelerations), axis=1) > alim+1e-7)),
        frames_any_velocity_at_95pct=int(np.sum(np.max(abs(velocities), axis=1) >= .95*vlim)),
        frames_any_acceleration_at_95pct=int(np.sum(np.max(abs(accelerations), axis=1) >= .95*alim)),
        saturated_frames=sum(a['reference_saturated'] for a in att),
        solver_budget_exit_frames=sum(a['coordinate_solver_budget_exits'] > 0 for a in att),
        solver_budget_exit_calls=sum(a['coordinate_solver_budget_exits'] for a in att),
        solver_work_ms=stats([a['coordinate_solver_work_ns']*1e-6 for a in att]),
        rotation_beta=stats(progress[:, 0]), translation_beta=stats(progress[:, 1]),
        translation_beta_below_001_frames=int(np.sum(progress[:, 1] < .01)),
        translation_beta_below_001_despite_rotation_beta_above_099_frames=int(np.sum((progress[:, 1] < .01)&(progress[:, 0] > .99))),
        state_age_ms=stats([a['state_age_ms'] for a in att]),
        joint_raw_request_p2p_steps=np.ptp(qraw[full], axis=0).tolist(),
        joint_accepted_reference_p2p_steps=np.ptp(qt[full], axis=0).tolist(),
        joint_actual_p2p_steps=np.ptp(qa[full], axis=0).tolist(),
        joint_reference_actual_rmse_steps=rms((qt-qa)[full]),
        joint_actual_min_steps=np.min(qa[full], axis=0).tolist(),
        joint_actual_max_steps=np.max(qa[full], axis=0).tolist())
    # Reconstruct the existing governor's time constants, without invoking it or
    # changing its state. An optimized beta=1 advances only dt/tr or dt/tp of
    # the original target error, not necessarily the entire original target.
    kin = Analytical6PusKinematics()
    prev_by_seq = {b['command_seq']: a for a, b in zip(details[:-1], details[1:])}
    tr, tp, closure = [], [], []
    for r in dfull:
        previous = prev_by_seq[r['command_seq']]
        p0 = previous['target_pose_m_rad'][:3]
        euler0 = previous['target_pose_m_rad'][3:]
        q0 = np.asarray(previous['target_m'])
        requested = r['target_request']['requested_pose_m_rad']
        dr = max(abs(np.asarray(kin.inverse_kinematics(np.r_[p0, requested[3:]]))-q0))
        dp = max(abs(np.asarray(kin.inverse_kinematics(np.r_[requested[:3], euler0]))-q0))
        delta = (r['target_request']['ns']-previous['target_request']['ns'])*1e-9
        tr.append(max(delta, dr/vlim, np.sqrt(2*dr/alim)))
        tp.append(max(delta, dp/vlim, np.sqrt(2*dp/alim)))
        closure.append(max(abs(np.asarray(kin.inverse_kinematics(r['target_pose_m_rad']))-np.asarray(r['target_m'])))/25e-6)
    rawq = np.asarray([a['requested_q_m'] for a in att])
    request_ns = np.array([r['target_request']['ns'] for r in dfull], np.int64)
    raw_velocity = np.diff(rawq, axis=0)/(np.diff(request_ns)*1e-9)[:, None]
    planned.update(rotation_step_time_s=stats(tr), translation_step_time_s=stats(tp),
        raw_requested_max_leg_speed_mm_s=stats(np.max(abs(raw_velocity), axis=1)*1000),
        raw_requested_speed_over_limit_frames=int(np.sum(np.max(abs(raw_velocity), axis=1) > vlim)),
        IK_accepted_pose_to_dispatched_reference_max_error_steps=float(max(closure)),
        beta_semantics='weight of already dt/tr or dt/tp scaled task step, not progress towards entire raw target')
    planned.update(actual_to_reference_range_ratio=(np.ptp(qa[full], axis=0)/np.ptp(qt[full], axis=0)).tolist(),
        PID_filtered_actual_velocity_max_abs_mm_s=(np.max(abs(np.array([
            r['pid']['joint_velocity_m_s'] for i, r in enumerate(rows) if full[i]])), axis=0)*1000).tolist(),
        actual_velocity_note='existing PID estimate, not independently measured continuous speed; reference limits are not actual velocity guarantees')
    fh = [r for r in rows if r['phase'] == 'final_hold']
    hn = np.array([r['ns'] for r in fh], np.int64)
    ht = (hn-hn[0])*1e-9
    he = np.array([r['position_error_steps'] for r in fh])
    hq = np.array([r['actual_positions_steps'] for r in fh])
    hz = np.array([r['actual_z_m']-r['target_z_m'] for r in fh])
    hv = np.array([r['experiment_hold_velocity']['valid'] for r in fh])
    hs = np.array([max(r['experiment_hold_velocity']['speed_bound_m_s'])
                   if r['experiment_hold_velocity']['valid'] else np.nan for r in fh])
    cfg = report['plan']['settings']
    position = np.max(abs(he), axis=1) <= cfg['tolerance_steps']+1e-9
    height = abs(hz) <= cfg['z_tolerance_m']
    speed = hv & (hs <= cfg['velocity_tolerance_m_s'])
    settled = position & height & speed
    assert settled.tolist() == [r['experiment_hold_settled'] for r in fh]
    best = longest(settled, hn)
    if best:
        best.update(start_s=float(ht[best['start_index']]), end_s=float(ht[best['end_index']]))
    hold = dict(frames=len(fh), duration_s=float(ht[-1]), required_continuous_s=cfg['hold_seconds']+cfg['settle_seconds'],
        position_fail_frames=int(np.sum(~position)), height_fail_frames=int(np.sum(~height)),
        speed_fail_frames=int(np.sum(~speed)), speed_model_invalid_frames=int(np.sum(~hv)),
        all_pass_frames=int(np.sum(settled)), longest_all_pass=best,
        position_fail_frames_by_axis=np.sum(abs(he) > cfg['tolerance_steps']+1e-9, axis=0).tolist(),
        first_position_pass_s=float(ht[np.flatnonzero(position)[0]]) if position.any() else None,
        first_all_pass_s=float(ht[np.flatnonzero(settled)[0]]) if settled.any() else None,
        last_error_steps=he[-1].tolist(), last_current_ma=fh[-1]['currents_ma'],
        last5s_position_p2p_steps=np.ptp(hq[ht >= ht[-1]-5], axis=0).tolist(),
        last5s_position_fail_frames=int(np.sum(~position[ht >= ht[-1]-5])),
        last5s_speed_fail_frames=int(np.sum(~speed[ht >= ht[-1]-5])),
        last5s_speed_invalid_frames=int(np.sum(~hv[ht >= ht[-1]-5])),
        last5s_speed_invalid_by_axis=[sum(not r['experiment_hold_velocity']['axes'][j]['valid']
            for i, r in enumerate(fh) if ht[i] >= ht[-1]-5) for j in range(6)])
    runout = [r for r in details if r['target_request']['phase'] == 'runout']
    runout_summary = dict(frames=len(runout), **runout[0]['attitude']['runout'],
        last_reference_speed_mm_s=1000*max(abs(np.array(runout[-1]['attitude']['reference_velocity_m_s']))),
        position_error_at_final_hold_start_steps=he[0].tolist(),
        runout_complete=runout[-1]['attitude']['runout_complete'])
    # Raw subscriber callback gaps are distinct from controller source freshness.
    gaps = []
    rawdir = next((session/'raw').glob('*/metadata.json')).parent
    for name in ['base_imu', 'platform_imu', 'joint_feedback']:
        raw = read(rawdir/(name+'.jsonl'))
        for a, b in zip(raw[:-1], raw[1:]):
            duration = (b['monotonic_ns']-a['monotonic_ns'])*1e-6
            if duration > 40:
                gaps.append(dict(stream=name, from_stabilize_s=(a['monotonic_ns']-epoch)*1e-9,
                    to_stabilize_s=(b['monotonic_ns']-epoch)*1e-9, gap_ms=duration,
                    header_interval_ms=(b.get('ros_header_ns', 0)-a.get('ros_header_ns', 0))*1e-6))
    # Unique command use and source freshness, with separate native time bases.
    parent = read(control/'parent_cycles.jsonl')
    child = read(control/'child_perf_cycles.jsonl')
    times = {r['command_seq']: r for r in parent}
    transport = dict(reference_publish_to_first_uart_tx_ms=stats([
        (r['tx_start_ns'][0]-times[r['command_seq']]['reference_publish_ns'])*1e-6
        for r in rows if r['command_seq'] in times]),
        repeated_reference_frames=sum(a['command_seq'] == b['command_seq'] for a, b in zip(rows[:-1], rows[1:])),
        skipped_command_intervals=sum(b['command_seq']-a['command_seq'] > 1 for a, b in zip(rows[:-1], rows[1:])),
        feedback_host_rx_batch_span_ms=stats([(max(r['feedback_rx_ns'])-min(r['feedback_rx_ns']))*1e-6 for r in rows]),
        missing_native_tracking_cycles=sorted(set(range(report['control_cycles']))-{r['uart_cycle_sequence'] for r in rows}),
        raw_subscriber_gaps_over40ms=gaps,
        interpretation='host receive/batch timestamps, not device sampling times; raw callback gaps do not establish source stoppage')
    states = read(session/'estimator/estimator_state.jsonl')
    full_start, full_end = dfull[0]['ns'], runout[0]['ns']
    quality_full = Counter(r['quality'] for r in states if full_start <= r['state_stamp_ns'] < full_end)
    non_normal = [r for r in states if r['quality'] != 'normal']
    estimator = dict(count=len(states), rate_hz=(len(states)-1)*1e9/(states[-1]['state_stamp_ns']-states[0]['state_stamp_ns']),
        methods=dict(Counter(r['method'] for r in states)), quality_all=dict(Counter(r['quality'] for r in states)),
        quality_six_dof=dict(quality_full), compute_ms=stats([r['compute_duration_ns']*1e-6 for r in states]),
        non_normal_start_stabilize_s=None if not non_normal else (non_normal[0]['state_stamp_ns']-epoch)*1e-9,
        native_fault_stabilize_s=None if report.get('fault_timestamp_ns') is None
            else (report['fault_timestamp_ns']-epoch)*1e-9)
    summary = dict(session=str(session.resolve()), hardware_write_count_this_analysis=0,
        native_outcome=report['outcome'], native_error=report['error'],
        errors_original_unshifted=pose_errors, correlation_lags=chain,
        lag_interpretation='positive output lag; +/-800ms search, 20ms grid; offline interpolation only, manual nonstationary excitation; no shifted error reported',
        reference=planned, final_hold=hold, runout=runout_summary, transport=transport, estimator=estimator)
    (out/'review.json').write_text(json.dumps(summary, indent=2)+'\n')
    csv_write(out/'hold_criteria.csv', [dict(ns=int(hn[i]), final_hold_s=ht[i],
        position_pass=bool(position[i]), height_pass=bool(height[i]), speed_valid=bool(hv[i]),
        speed_pass=bool(speed[i]), all_pass=bool(settled[i]), max_error_steps=float(max(abs(he[i]))),
        max_speed_bound_mm_s=None if not hv[i] else hs[i]*1000,
        **{f'error_ID{j+1}_steps': float(he[i, j]) for j in range(6)}) for i in range(len(fh))])
    csv_write(out/'reference_progress.csv', [dict(ns=r['ns'], stabilize_s=(r['ns']-epoch)*1e-9,
        rotation_beta=progress[i, 0], translation_beta=progress[i, 1], coast_beta=progress[i, 2],
        budget_exits=att[i]['coordinate_solver_budget_exits'],
        planned_max_speed_mm_s=float(max(abs(velocities[i]))*1000),
        planned_max_acceleration_mm_s2=float(max(abs(accelerations[i]))*1000)) for i, r in enumerate(dfull)])
    fig, ax = plt.subplots(3, 2, figsize=(14, 9), sharex=True)
    for i in range(6):
        a = ax[i % 3, i//3]
        scale = 1000 if i < 3 else 180/np.pi
        for label, x in [('raw task request', req), ('coordinated reference', ref), ('actual FK', fk)]:
            a.plot(t[full], x[full, i]*scale, label=label, linewidth=.9)
        a.set_ylabel(axes[i]+(' mm' if i < 3 else ' deg')); a.grid(alpha=.25)
    ax[0, 0].legend(fontsize=8)
    fig.suptitle('E1 run02: request / coordinated reference / real FK (original time)')
    fig.supxlabel('Seconds from stabilize start'); fig.tight_layout()
    fig.savefig(out/'reference_execution_chain.png', dpi=150); plt.close(fig)
    fig, ax = plt.subplots(3, 1, figsize=(12, 8), sharex=True)
    dt = (np.array([r['ns'] for r in dfull])-epoch)*1e-9
    ax[0].plot(dt, progress[:, 0], label='rotation beta'); ax[0].plot(dt, progress[:, 1], label='translation beta', alpha=.7)
    ax[0].set_ylabel('local step weight'); ax[0].legend()
    ax[1].plot(dt, np.max(abs(velocities), axis=1)*1000, label='planned reference')
    ax[1].axhline(vlim*1000, color='r', linestyle='--'); ax[1].set_ylabel('max leg speed mm/s')
    ax[2].plot(dt, np.max(abs(accelerations), axis=1)*1000, label='planned reference')
    ax[2].axhline(alim*1000, color='r', linestyle='--'); ax[2].set_ylabel('max leg acceleration mm/s2')
    for a in ax: a.grid(alpha=.25)
    ax[-1].set_xlabel('Seconds from stabilize start'); fig.tight_layout()
    fig.savefig(out/'coordination_limits.png', dpi=150); plt.close(fig)
    fig, ax = plt.subplots(3, 1, figsize=(12, 8), sharex=True)
    for j in range(6): ax[0].plot(ht, he[:, j], label=f'ID{j+1}', linewidth=.8)
    for sign in [-1, 1]: ax[0].axhline(sign*cfg['tolerance_steps'], color='k', linestyle='--')
    ax[0].set_ylabel('position error steps'); ax[0].legend(ncol=6)
    ax[1].plot(ht, hs*1000, label='valid interval speed bound (gaps = invalid)')
    ax[1].axhline(cfg['velocity_tolerance_m_s']*1000, color='r', linestyle='--')
    ax[1].set_ylim(0, .3); ax[1].set_ylabel('mm/s'); ax[1].legend(fontsize=8)
    for offset, (label, values) in enumerate([('position', position), ('speed', speed), ('all criteria', settled)]):
        ax[2].step(ht, values*.7+offset, where='post', label=label)
    ax[2].legend(); ax[2].set_ylabel('criteria pass'); ax[2].set_xlabel('Seconds from final_hold start')
    for a in ax: a.grid(alpha=.25)
    fig.suptitle('E1 run02: smooth reference stop succeeded, measured hold still timed out')
    fig.tight_layout(); fig.savefig(out/'final_hold.png', dpi=150); plt.close(fig)
    return summary


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--session', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    result = review(args.session, args.out)
    print(json.dumps(result, indent=2))
