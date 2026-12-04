#!/usr/bin/env python3
"""Reproducible offline E0 baseline; never imports ROS or accesses hardware."""
import argparse
import csv
from datetime import datetime
import json
from pathlib import Path
import time
import sys
import scipy

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial.transform import Rotation
import yaml

from alignment import SixAxisAsynchronousAligner
from data_io import load_jsonl, ImuTimeline, channel
from interfaces import UnifiedState, StateQuality, serializable
from offline_kinematics import (Analytical6PusKinematicsBaseline, SensorNoiseEstimator,
                                so3_log, so3_exp)

ROOT = Path(__file__).resolve().parents[4]
DEFAULT_DATA = ROOT/'results/dual_imu_6pus_state_estimation/e0_20261126_140308_600495'
DEFAULT_GEOMETRY = ROOT/'bone_ws/src/pus6_kinematics/config/6pus_geometry.yaml'


def clean(value):
    value = serializable(value)
    if isinstance(value, float) and not np.isfinite(value):
        return None
    if isinstance(value, dict):
        return {k: clean(v) for k, v in value.items()}
    if isinstance(value, list):
        return [clean(v) for v in value]
    return value


def save_json(path, value):
    path.write_text(json.dumps(clean(value), ensure_ascii=False, allow_nan=False, indent=2)+'\n')


def write_csv(path, rows):
    if not rows:
        return
    keys = list(dict.fromkeys(k for row in rows for k in row))
    with path.open('x', newline='') as f:
        writer = csv.DictWriter(f, keys)
        writer.writeheader()
        writer.writerows(rows)


def statistics(values):
    x = np.asarray(values, dtype=float)
    if x.ndim == 1:
        x = x[:, None]
    x = x[np.isfinite(x).all(axis=1)]
    if not len(x):
        return dict(n=0)
    return dict(n=len(x), mean=x.mean(axis=0), std=x.std(axis=0, ddof=1) if len(x)>1 else None,
                minimum=x.min(axis=0), maximum=x.max(axis=0), span=np.ptp(x, axis=0),
                rms=np.sqrt(np.mean(x*x, axis=0)))


def plot(path, x, ys, ylabel, labels=None):
    fig, ax = plt.subplots(figsize=(10, 4), constrained_layout=True)
    ax.plot(x, ys, linewidth=.7)
    if labels:
        ax.legend(labels, loc='best')
    ax.set(xlabel='Host monotonic elapsed time (s)', ylabel=ylabel)
    ax.grid(alpha=.25)
    fig.savefig(path, dpi=150)
    plt.close(fig)


def imu_analysis(timeline, name, output):
    stats = dict(invalid_channel_counts=timeline.invalid_counts)
    for ch, label in [('angular_velocity', 'gyro'), ('linear_acceleration', 'accel')]:
        stamps, values, _ = timeline.channels[ch]
        rate = (len(stamps)-1)*1e9/(int(stamps[-1])-int(stamps[0])) if len(stamps)>1 else 0
        noise = SensorNoiseEstimator.estimate_noise_statistics(values, rate) if len(values)>1 else {'num_samples': len(values)}
        stats[label] = noise
        if len(values):
            plot(output/f'{name}_{label}.png', (stamps-stamps[0])*1e-9, values,
                 'rad/s' if label == 'gyro' else 'Specific force (m/s^2)', ['x', 'y', 'z'])
    # Single static orientation cannot identify accelerometer bias independently.
    proxy = []
    for row in timeline.records:
        q, qok = channel(row, 'orientation')
        accel, aok = channel(row, 'linear_acceleration')
        if qok and aok:
            proxy.append(accel-Rotation.from_quat(q).as_matrix().T@np.array([0., 0., 9.80665]))
    stats['accel_bias_status'] = 'not_independently_identifiable_from_one_static_pose'
    stats['accel_apparent_bias_using_manufacturer_gravity'] = statistics(proxy)
    stats['gyro_bias_status'] = 'static mean, conditional on zero true angular velocity, no long-term calibration'
    stamps, values, _ = timeline.channels['orientation']
    if len(values):
        rotations = Rotation.from_quat(values)
        delta = (rotations[0].inv()*rotations).as_rotvec()
        stats['attitude_fluctuation_rad'] = statistics(delta)
        stats['raw_euler_deg'] = statistics(rotations.as_euler('xyz', degrees=True))
        plot(output/f'{name}_attitude.png', (stamps-stamps[0])*1e-9, np.rad2deg(delta),
             'Manufacturer attitude change (deg)', ['x', 'y', 'z'])
    return stats


def relative_attitude(base, platform, output):
    rows, rotations, stamps = [], [], []
    times, values, seqs = base.channels['orientation']
    for t, q, seq in zip(times, values, seqs):
        p = platform.orientation(int(t))
        if p is None:
            continue
        rb = Rotation.from_quat(q).as_matrix()
        r = rb.T@p['R']  # R_IB_IP, not a calibrated mechanical R_BP
        vector = so3_log(r)[1]
        euler = Rotation.from_matrix(r).as_euler('xyz', degrees=True)
        row = dict(stamp_ns=int(t), base_sequence=int(seq),
            platform_left_ns=p['left_ns'], platform_right_ns=p['right_ns'],
            platform_alpha=p['alpha'], platform_noncausal=p['noncausal'],
            frame='I_B_from_I_P_assuming_common_manufacturer_world',
            log_x_rad=vector[0], log_y_rad=vector[1], log_z_rad=vector[2],
            angle_deg=np.rad2deg(np.linalg.norm(vector)), roll_deg=euler[0], pitch_deg=euler[1], yaw_deg=euler[2])
        row.update({f'R_{i}{j}': r[i, j] for i in range(3) for j in range(3)})
        rows.append(row); rotations.append(r); stamps.append(int(t))
    write_csv(output/'relative_attitude.csv', rows)
    rotations = np.asarray(rotations)
    if len(rotations):
        delta = np.array([so3_log(rotations[0].T@r)[1] for r in rotations])
        plot(output/'relative_attitude.png', (np.array(stamps)-stamps[0])*1e-9,
             np.rad2deg(delta), 'Sensor-frame relative attitude change (deg)', ['x', 'y', 'z'])
        return dict(sample_count=len(rows), raw_euler_deg=statistics([[r[k] for k in ('roll_deg', 'pitch_deg', 'yaw_deg')] for r in rows]),
                    raw_angle_deg=statistics([r['angle_deg'] for r in rows]),
                    fluctuation_rotvec_rad=statistics(delta)), stamps, rotations
    return dict(sample_count=0), stamps, rotations


def fk_modes(aligner, base_times, baseline, output):
    events = aligner.events()
    write_csv(output/'axis_events.csv', events)
    modes = dict(axis_event=(aligner.align(e['state_stamp'], method='causal_zoh', knowledge='uart_event') for e in events),
                 scan_center=aligner.scan_centers(),
                 imu_causal_zoh=(aligner.align(int(t), method='causal_zoh') for t in base_times),
                 imu_offline_linear=(aligner.align(int(t)) for t in base_times))
    results, arrays = {}, {}
    cache = {}
    for name, states in modes.items():
        rows, poses, stamps, residuals, ages, spans = [], [], [], [], [], []
        valid_count = 0
        state_file = (output/'states_imu_causal_zoh.jsonl').open('x') if name == 'imu_causal_zoh' else None
        previous_pose = previous_stamp = None
        start = time.perf_counter()
        for a in states:
            row = dict(stamp_ns=a.query_timestamp_ns, method=name, noncausal=a.noncausal,
                valid=a.is_valid, available_stamp_ns=int(a.source_available_ns.max()),
                original_scan_span_ms=float(np.nanmax(a.source_scan_spans_ms)) if np.isfinite(a.source_scan_spans_ms).any() else None)
            for i in range(6):
                row.update({f'raw_steps_{i+1}': a.raw_steps_interp[i], f'q_{i+1}_m': a.q_meters[i],
                    f'age_{i+1}_ms': a.data_ages_ms[i], f'axis_{i+1}_valid': a.axis_valid[i],
                    f'left_{i+1}_ns': int(a.left_stamps_ns[i]), f'right_{i+1}_ns': int(a.right_stamps_ns[i]),
                    f'available_{i+1}_ns': int(a.source_available_ns[i]), f'weight_{i+1}': a.interpolation_weights[i],
                    f'interval_{i+1}_ms': a.interval_spans_ms[i], f'source_seq_{i+1}': int(a.source_sequences[i])})
            fk = None
            if a.is_valid:
                key = tuple(a.q_meters)
                if key not in cache:
                    cache[key] = baseline.solve_and_analyze(a.q_meters)
                fk = cache[key]
                row['valid'] = bool(fk.converged)
            if fk is not None and fk.converged:
                valid_count += 1
                poses.append(fk.pose); stamps.append(a.query_timestamp_ns)
                residuals.append(fk.residual_norm_m); ages.append(a.data_ages_ms); spans.append(a.source_scan_spans_ms)
                row.update(dict(zip(('x_m', 'y_m', 'z_m', 'roll_rad', 'pitch_rad', 'yaw_rad'), fk.pose)))
                row.update(residual_m=fk.residual_norm_m, raw_condition=fk.raw_condition_number,
                           normalized_condition=fk.condition_number)
            if state_file:
                valid = fk is not None and fk.converged
                velocity = omega = None
                if valid and previous_pose is not None and a.query_timestamp_ns > previous_stamp:
                    dt = (a.query_timestamp_ns-previous_stamp)*1e-9
                    velocity = (fk.position_m-previous_pose[0])/dt
                    omega = so3_log(fk.rotation_matrix@previous_pose[1].T)[1]/dt
                quality = StateQuality.DEGRADED if valid else StateQuality.FAILED
                if not valid and valid_count == 0:
                    quality = StateQuality.INITIALIZING
                state = UnifiedState(int(a.query_timestamp_ns), time.monotonic_ns(),
                    fk.position_m if valid else None, fk.rotation_matrix if valid else None,
                    velocity, omega, data_age=dict(per_axis_ms=a.data_ages_ms), quality=quality,
                    measurement_validity=dict(joints=a.axis_valid, fk=valid,
                        velocity='finite_difference_of_held_FK_not_independent_velocity',
                        geometry_calibrated=False, imu_extrinsics_calibrated=False,
                        alignment='subscriber-arrival-causal zero-order hold'))
                state_file.write(json.dumps(clean(state.to_dict()), allow_nan=False)+'\n')
                previous_pose = (fk.position_m, fk.rotation_matrix) if valid else None
                previous_stamp = a.query_timestamp_ns
            rows.append(row)
        if state_file:
            state_file.close()
        write_csv(output/f'alignment_{name}.csv', rows)
        arrays[name] = (np.array(stamps, np.int64), np.array(poses))
        results[name] = dict(total=len(rows), fk_valid=valid_count, invalid=len(rows)-valid_count,
            position_mm=statistics(np.array(poses)[:, :3]*1000) if poses else {},
            rpy_deg=statistics(np.rad2deg(np.array(poses)[:, 3:])) if poses else {},
            residual_m=statistics(residuals), age_ms=statistics(ages), original_scan_span_ms=statistics(spans),
            noncausal=name in ('scan_center', 'imu_offline_linear'), calculation_s=time.perf_counter()-start,
            causal_semantics='owner event time, later ROS availability retained' if name == 'axis_event' else
                             'requires source ROS callback availability <= query' if name == 'imu_causal_zoh' else 'offline')
        print(name, valid_count, '/', len(rows), flush=True)
    return results, arrays


def jacobian_analysis(baseline, raw, output):
    g = baseline.kin.geometry_config
    q = np.array(g.operating_home_stroke_m)+(raw-np.array(g.operating_home_raw_steps))*g.meters_per_step
    measured = baseline.solve_and_analyze(q)
    configurations = [('measured_e0_mean', measured.pose), ('nominal_home', [0, 0, baseline.kin.nominal_height, 0, 0, 0]),
                      ('x_1mm', [0.001, 0, baseline.kin.nominal_height, 0, 0, 0]),
                      ('tilt_1deg', [0, 0, baseline.kin.nominal_height, .01745329252, -.01745329252, 0])]
    rows = []
    for name, pose in configurations:
        q = baseline.kin.inverse_kinematics(pose)
        result = baseline.solve_and_analyze(q)
        row = dict(configuration=name, role='nominal_model_sensitivity_not_measured_hardware',
            lc_m=baseline.l_c, raw_condition=result.raw_condition_number, normalized_condition=result.condition_number)
        for i in range(6):
            row[f'raw_sigma_{i+1}'] = result.raw_singular_values[i]
            row[f'normalized_sigma_{i+1}'] = result.singular_values[i]
        for i, axis in enumerate('xyz'):
            row[f'plusminus_one_step_bound_{axis}_um'] = result.encoder_worst_case_disp_um[i]
            row[f'half_lsb_bound_{axis}_um'] = result.encoder_worst_case_disp_um[i]/2
            row[f'independent_uniform_quantization_sigma_{axis}_um'] = result.encoder_rms_disp_um[i]
        rows.append(row)
    write_csv(output/'jacobian_configurations.csv', rows)
    guesses = [measured.pose, [0, 0, baseline.kin.nominal_height, 0, 0, 0],
               [0.002, -.002, baseline.kin.nominal_height+.003, .02, -.02, .03],
               [-.003, .002, baseline.kin.nominal_height-.003, -.03, .02, -.02]]
    trials = []
    q = np.array(g.operating_home_stroke_m)+(raw-np.array(g.operating_home_raw_steps))*g.meters_per_step
    for index, guess in enumerate(guesses):
        f = baseline.solve_and_analyze(q, initial_guess=guess, max_iter=100)
        trials.append(dict(guess=index, converged=f.converged, iterations=f.iterations,
            residual_m=f.residual_norm_m, xyz_delta_um=np.linalg.norm(f.position_m-measured.position_m)*1e6,
            rotation_delta_rad=so3_log(f.rotation_matrix@measured.rotation_matrix.T)[0]))
    write_csv(output/'fk_multistart.csv', trials)
    return dict(lc_m=baseline.l_c, configurations=rows, multistart=trials)


def comparisons(aligner, arrays, base, platform, baseline, output):
    # Same query timestamps for the two IMU-grid methods, inner-join valid outputs.
    t0, p0 = arrays['imu_causal_zoh']; t1, p1 = arrays['imu_offline_linear']
    common, i0, i1 = np.intersect1d(t0, t1, return_indices=True)
    delta = (p1[i1, :3]-p0[i0, :3])*1e6
    result = dict(imu_linear_minus_causal_um=statistics(delta))
    if len(common):
        plot(output/'alignment_fk_difference.png', (common-common[0])*1e-9, delta,
             'Offline linear minus arrival-causal ZOH (um)', ['x', 'y', 'z'])
    rows, raw_angles, centered_angles = [], [], []
    r0i = r0f = None
    ts, poses = arrays['scan_center']
    event_deltas = []
    for t, pose in zip(ts, poses):
        # Compare A-style per-axis owner hold with B's group snapshot at B's own stamp.
        a = aligner.align(int(t), method='causal_zoh', knowledge='uart_event')
        if a.is_valid:
            f = baseline.solve_and_analyze(a.q_meters)
            if f.converged:
                event_deltas.append((np.array(pose[:3])-f.position_m)*1e6)
        b, p = base.orientation(int(t)), platform.orientation(int(t))
        if b is None or p is None:
            continue
        ri = b['R'].T@p['R']; rf = Rotation.from_euler('xyz', pose[3:]).as_matrix()
        if r0i is None:
            r0i, r0f = ri, rf
        raw_angle = np.rad2deg(so3_log(ri@rf.T)[0])
        centered_angle = np.rad2deg(so3_log((r0i.T@ri)@(r0f.T@rf).T)[0])
        raw_angles.append(raw_angle); centered_angles.append(centered_angle)
        rows.append(dict(stamp_ns=int(t), uncalibrated_sensor_vs_mechanical_deg=raw_angle,
            centered_change_diagnostic_deg=centered_angle,
            interpretation='not_accuracy: unknown IMU mounts and common world alignment'))
    write_csv(output/'attitude_consistency.csv', rows)
    result.update(uncalibrated_attitude_gap_deg=statistics(raw_angles),
                  centered_attitude_change_gap_deg=statistics(centered_angles),
                  scan_center_minus_axis_event_hold_um=statistics(event_deltas))
    if rows:
        plot(output/'attitude_consistency.png', (np.array([r['stamp_ns'] for r in rows])-rows[0]['stamp_ns'])*1e-9,
             np.column_stack([raw_angles, centered_angles]), 'Attitude diagnostic (deg)',
             ['uncalibrated absolute gap', 'initial-centered change gap'])
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--data', type=Path, default=DEFAULT_DATA)
    parser.add_argument('--geometry', type=Path, default=DEFAULT_GEOMETRY)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    out = args.output or ROOT/'results/dual_imu_6pus_state_estimation/offline_baseline'/datetime.now().strftime('run_%Y%m%d_%H%M%S_%f')
    # Reject accidental writes anywhere inside the source session.
    if out.resolve() == args.data.resolve() or args.data.resolve() in out.resolve().parents:
        raise ValueError('output must not be inside original data session')
    out.mkdir(parents=True, exist_ok=False)
    inputs, issues, before = {}, {}, {}
    for name in ('base_imu', 'platform_imu', 'joint_feedback'):
        path = args.data/(name+'.jsonl')
        before[name] = (path.stat().st_size, path.stat().st_mtime_ns)
        inputs[name], issues[name] = load_jsonl(path)
    geometry = yaml.safe_load(args.geometry.read_text())
    baseline = Analytical6PusKinematicsBaseline(args.geometry)
    base, platform = ImuTimeline(inputs['base_imu']), ImuTimeline(inputs['platform_imu'])
    aligner = SixAxisAsynchronousAligner(inputs['joint_feedback'], geometry)
    summary = dict(data_path=str(args.data.resolve()), output_path=str(out.resolve()),
        geometry_path=str(args.geometry.resolve()), geometry=geometry,
        geometry_role='existing nominal CAD/software model; no physical calibrated replacement',
        input_counts={k: len(v) for k, v in inputs.items()}, reader_issues=issues,
        axis_rejections=aligner.rejected, hardware_write_count=0,
        software_versions=dict(python=sys.version, numpy=np.__version__, scipy=scipy.__version__, matplotlib=matplotlib.__version__),
        input_file_size_mtime=before,
        base=imu_analysis(base, 'base', out), platform=imu_analysis(platform, 'platform', out))
    summary['relative_attitude'], _, _ = relative_attitude(base, platform, out)
    # Base ~200 Hz valid quaternion reception timeline, not a claimed device clock.
    base_times = np.array([r['monotonic_ns'] for r in base.records], dtype=np.int64)
    summary['modes'], arrays = fk_modes(aligner, base_times, baseline, out)
    raw = np.array([r['raw']['raw_steps'] for r in inputs['joint_feedback']], float)
    summary['encoder_steps'] = statistics(raw)
    summary['encoder_covariance_steps2'] = np.cov(raw, rowvar=False, ddof=1)
    summary['recorded_geometry_matches_selected'] = (json.loads((args.data/'metadata.json').read_text()).get('geometry') == geometry)
    summary['jacobian'] = jacobian_analysis(baseline, raw.mean(axis=0), out)
    summary['comparison'] = comparisons(aligner, arrays, base, platform, baseline, out)
    centers = list(aligner.scan_centers())
    spans = [a.source_scan_spans_ms[0] for a in centers]
    summary['serial_rx_span_ms'] = statistics(spans)
    plot(out/'serial_scan_span.png', (np.array([a.query_timestamp_ns for a in centers])-centers[0].query_timestamp_ns)*1e-9,
         spans, 'Original ID1 to ID6 RX span (ms)')
    for name, (stamps, poses) in arrays.items():
        if len(poses):
            plot(out/f'fk_{name}.png', (stamps-stamps[0])*1e-9,
                 (poses[:, :3]-poses[:, :3].mean(axis=0))*1e6, 'Mean-centered FK position (um)', ['x', 'y', 'z'])
    summary['raw_data_size_and_mtime_unchanged'] = all(before[name] ==
        ((args.data/(name+'.jsonl')).stat().st_size, (args.data/(name+'.jsonl')).stat().st_mtime_ns) for name in inputs)
    summary['limitations'] = ['host receipt times only, no device sampling synchronization',
        'manufacturer quaternion worlds and sensor mounts not independently calibrated',
        'static data cannot rank dynamic alignment accuracy', 'FK residual is not real mechanical accuracy',
        '60 seconds does not establish Allan variance or temperature stability',
        'continuous white noise density only conditional, not identified',
        'no camera data used for filtering or calibration']
    save_json(out/'metrics.json', summary)
    metric_rows = []
    for stream in ('base', 'platform'):
        for channel_name in ('gyro', 'accel'):
            stats = summary[stream][channel_name]
            for i, axis in enumerate('xyz'):
                metric_rows.append(dict(stream=stream, channel=channel_name, axis=axis,
                    mean=stats['mean'][i], sample_variance=stats['variance_discrete'][i],
                    std=stats['std_discrete'][i], lag1=stats['lag1_autocorrelation'][i],
                    conditional_white_Qc=stats['conditional_white_Qc'][i],
                    actual_continuous_density='unavailable_without_whiteness_and_bandwidth_model'))
    write_csv(out/'static_noise.csv', metric_rows)
    covariance_rows = []
    for stream in ('base', 'platform'):
        for channel_name in ('gyro', 'accel'):
            cov = summary[stream][channel_name]['covariance_discrete']
            for i in range(3):
                for j in range(3):
                    covariance_rows.append(dict(stream=stream, channel=channel_name, row=i, column=j, sample_covariance=cov[i,j], ddof=1))
    write_csv(out/'imu_covariance.csv', covariance_rows)
    write_csv(out/'encoder_covariance.csv', [dict(axis_i=i+1, axis_j=j+1, sample_covariance_steps2=summary['encoder_covariance_steps2'][i,j]) for i in range(6) for j in range(6)])
    write_csv(out/'alignment_summary.csv', [dict(mode=k, total=s['total'], valid=s['fk_valid'], invalid=s['invalid'],
        noncausal=s['noncausal'], **{f'std_{axis}_um':s['position_mm']['std'][i]*1000 for i,axis in enumerate('xyz')}) for k,s in summary['modes'].items()])
    print('OUTPUT_DIRECTORY:', out)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
