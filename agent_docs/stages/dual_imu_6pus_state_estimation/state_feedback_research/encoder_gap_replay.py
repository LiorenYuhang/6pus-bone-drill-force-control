"""Read-only ablation of inertial propagation between geometry observations.

At each anchor all branches use the same past encoder-derived geometry. They
consume new IMU data up to each target axis's host RX while encoder feedback
after the anchor is withheld. Score against that held-out raw encoder value.
This is a retrospective causal reconstruction check, not a physical pose
reference or a forecast that uses only data available at the anchor.
"""
import argparse
import csv
import json
from collections import Counter
from pathlib import Path
import socket
import sys

import numpy as np
from scipy.spatial.transform import Rotation

sys.dont_write_bytecode = True
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'stage_c'))
from reuse_c import ROOT, bundle, extrinsics
from data import load
from estimation import GeometryStream
from initialization import endpoint_from_mechanical
from model import nominal_step, pose
from reuse import channel

RUNS = {
    'shadow': 'Stage_Real1_Step1_shadow_20261201_01',
    'quiet': 'Stage_Real1_Step2_zero_20261201_01',
    'y_active': 'Stage_Real1_Step3_single_y_20261201_02',
    'm1': 'M1_regression_20261127_123150',
}
WINDOWS = {'shadow': (15., 22.), 'quiet': (5., 25.), 'y_active': (5., 25.)}
METHODS = ('fk_hold', 'fk_cv', 'platform_gyro', 'base_gyro', 'dual_gyro', 'dual_inertial')
HORIZONS = (1, 2, 4)
IMU_MAX_AGE_NS = 25_000_000
ANCHOR_STRIDE = 3


def exp(v):
    return Rotation.from_rotvec(v).as_matrix()


def rotation_update(r, b, p, dt):
    return exp(-b * dt) @ r @ exp(p * dt)


def rate_data(data, receive_delay_ns):
    events = {}
    for side, rows in [('B', data.base), ('P', data.platform)]:
        for row in rows:
            g, gv = channel(row, 'angular_velocity')
            a, av = channel(row, 'linear_acceleration')
            stamp = row['monotonic_ns'] + receive_delay_ns
            entry = events.setdefault(stamp, {})
            entry[side] = (np.asarray(g), np.asarray(a)) if gv and av else None
    raw = {'B': None, 'P': None}
    source = {'B': None, 'P': None}
    outputs = []
    for stamp, event in sorted(events.items()):
        for side, value in event.items():
            raw[side] = value
            source[side] = stamp
        outputs.append((dict(raw), dict(source)))
    return np.array(sorted(events), dtype='int64'), outputs


def at(t, index, timeline, max_age=IMU_MAX_AGE_NS):
    raw, source = timeline[index]
    if any(raw[s] is None or not 0 <= t - source[s] <= max_age for s in ('B', 'P')):
        return None
    return {key + s: raw[s][k] for k, key in enumerate(('g', 'a')) for s in ('B', 'P')}


def tracking_windows(data, name):
    with (Path(data.source) / 'control_tracking.jsonl').open() as f:
        frames = [json.loads(line)['raw'] for line in f]
    active = [r for r in frames if r.get('phase') == 'stabilize']
    if name in WINDOWS:
        origin = active[0]['ns']
        lo, hi = WINDOWS[name]
        return [(origin + int(lo*1e9), min(origin + int(hi*1e9), active[-1]['ns']))]
    blocks = []
    first = last = None
    for row in frames:
        if row.get('phase') == 'stabilize':
            if first is None:
                first = row['ns']
            last = row['ns']
        elif first is not None:
            blocks.append((first, last))
            first = None
    if first is not None:
        blocks.append((first, last))
    return blocks


def step_values(row, actuator):
    raw = row['raw']
    steps = np.asarray(raw.get('raw_steps', []), dtype=float)
    rx = np.asarray(raw.get('per_axis_rx_done_monotonic_ns', []), dtype='int64')
    if (len(rx) != 6 or len(steps) != 6 or not np.isfinite(steps).all() or
            np.any(rx <= 0) or np.any(rx > row['monotonic_ns']) or
            any(raw.get('fault_codes', [0] * 6))):
        return None
    height = (np.asarray(actuator['operating_home_stroke_m']) +
              (steps - np.asarray(actuator['operating_home_raw_steps'])) * actuator['meters_per_step'])
    return rx, height


def predict(anchor, targets, imu_stamps, timeline, cal, b, kin):
    t0 = anchor['stamp']
    em = int(np.searchsorted(imu_stamps, t0, side='right') - 1)
    if em < 0 or (start_raw := at(t0, em, timeline)) is None:
        return []
    state = endpoint_from_mechanical(anchor['p'], anchor['R'], anchor['v'], start_raw, b)
    r0, p0, v0, nu0 = (anchor[key] for key in ('R', 'p', 'v', 'omega'))
    w_b0 = cal.C_B_IB @ (start_raw['gB'] - state.bgB)
    w_p0 = cal.C_P_IP @ (start_raw['gP'] - state.bgP)
    # Each one-IMU branch infers the other angular rate once, at the anchor,
    # from its own gyro and the same FK relative twist, then holds that prior.
    base_prior = r0 @ w_p0 - nu0
    platform_prior = r0.T @ (w_b0 + nu0)
    rot_p = rot_b = rot_d = r0
    current = t0
    out = []
    for stamp, horizon, axis, actual in sorted(targets):
        while current < stamp:
            next_event = int(imu_stamps[em+1]) if em+1 < len(imu_stamps) else stamp
            stop = min(stamp, next_event)
            raw = at(stop, em, timeline)
            if raw is None:
                return out
            dt = (stop-current)*1e-9
            wb = cal.C_B_IB @ (raw['gB'] - state.bgB)
            wp = cal.C_P_IP @ (raw['gP'] - state.bgP)
            rot_p = rotation_update(rot_p, base_prior, wp, dt)
            rot_b = rotation_update(rot_b, wb, platform_prior, dt)
            rot_d = rotation_update(rot_d, wb, wp, dt)
            nominal_step(state, cal, raw, dt)
            current = stop
            if stop == next_event and em+1 < len(imu_stamps):
                em += 1
        elapsed = (stamp-t0)*1e-9
        pcv = p0 + elapsed*v0
        pd, rd = pose(state, cal)
        poses = ((p0, r0), (pcv, exp(elapsed*nu0)@r0), (pcv, rot_p),
                 (pcv, rot_b), (pcv, rot_d), (pd, rd))
        predicted = []
        for p, r in poses:
            euler_xyz = Rotation.from_matrix(r).as_euler('xyz')
            predicted.append(kin.inverse_kinematics(np.r_[p, euler_xyz])[axis])
        out.append((t0, stamp, horizon, axis+1, actual, *predicted))
    return out


def compute(data, name, b, history_s, receive_delay_ns):
    cal = extrinsics(b)
    stamps, imu = rate_data(data, receive_delay_ns)
    windows = tracking_windows(data, name)
    geo = GeometryStream(data.metadata['geometry'], window=history_s)
    actuator = data.metadata['geometry']['actuator']
    joint = data.joints
    origin = joint[0]['monotonic_ns']
    values = [step_values(row, actuator) for row in joint]
    rows, skips = [], Counter()
    for i, row in enumerate(joint):
        # Build geometry only from available current and older encoder batches.
        t = row['monotonic_ns']
        anchor = geo.ingest(row, origin)
        active_end = next((hi for lo, hi in windows if lo <= t <= hi), None)
        if i % ANCHOR_STRIDE or i+max(HORIZONS) >= len(joint) or active_end is None:
            continue
        if anchor is None:
            skips['invalid_anchor'] += 1
            continue
        targets = []
        for n in HORIZONS:
            j = i+n
            if values[j] is None:
                skips['invalid_target_batch'] += 1
                continue
            rx, q = values[j]
            for axis in range(6):
                ts = int(rx[axis])
                if t < ts <= min(active_end, t+120_000_000):
                    targets.append((ts, n, axis, q[axis]))
                else:
                    skips['outside_gate_or_nonforward_rx'] += 1
        scored = predict(anchor, targets, stamps, imu, cal, b, geo.baseline.kin)
        skips['missed_imu_targets'] += len(targets) - len(scored)
        rows.extend(scored)
    return rows, dict(skips)


def summarize(rows):
    result = {}
    for n in HORIZONS:
        selected = [r for r in rows if r[2] == n]
        if not selected:
            continue
        timing = np.array([r[1]-r[0] for r in selected], dtype=np.int64)*1e-6
        data = np.array([r[4:] for r in selected]) * 1000
        residual = data[:, 1:] - data[:, :1]
        r = np.sqrt(np.mean(residual**2, axis=0))
        result[str(n)] = dict(samples=len(selected),
            anchors=len(set(row[0] for row in selected)),
            horizon_p10_median_p90_ms=np.percentile(timing,[10,50,90]).tolist(),
            rmse_mm=dict(zip(METHODS,r.tolist())),
            median_abs_error_mm=dict(zip(METHODS,np.median(np.abs(residual),axis=0).tolist())),
            p90_abs_error_mm=dict(zip(METHODS,np.percentile(np.abs(residual),90,axis=0).tolist())),
            gain_vs_fk_cv_pct=dict(zip(METHODS,(100*(1-r/r[1])).tolist())) if r[1]>0 else None,
            rmse_by_axis_mm={m:{str(i):float(np.sqrt(np.mean(residual[np.array([row[3]==i for row in selected]),k]**2)))
                               for i in range(1,7) if any(row[3]==i for row in selected)}
                             for k,m in enumerate(METHODS)})
    return result


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--only', nargs='+', choices=RUNS, default=list(RUNS)[:3])
    p.add_argument('--history-ms', type=float, default=100.)
    p.add_argument('--imu-delay-ms', type=float, default=0.,
                   help='Add causal availability delay to both IMU streams for stress testing.')
    args = p.parse_args()
    if not np.isfinite(args.history_ms) or args.history_ms <= 0:
        p.error('--history-ms must be positive and finite')
    if not np.isfinite(args.imu_delay_ms) or args.imu_delay_ms < 0:
        p.error('--imu-delay-ms must be nonnegative and finite')
    args.out.mkdir(parents=True, exist_ok=False)
    b = bundle()
    results = {}
    for name in args.only:
        data = load(ROOT/'results/dual_imu_6pus_state_estimation'/RUNS[name], name)
        records, skipped = compute(data, name, b, args.history_ms/1000, round(args.imu_delay_ms*1e6))
        if not records:
            raise RuntimeError(f'{name} has no scored predictions')
        with (args.out/(name+'.csv')).open('x') as f:
            writer=csv.writer(f)
            writer.writerow(['anchor_ns','target_rx_ns','batch_horizon','axis','measured_m',*METHODS])
            writer.writerows(records)
        results[name] = dict(source=data.source, input_issues=data.issues, skipped=skipped,
                             metrics=summarize(records))
        print(name,{k:{a:round(v,4) for a,v in m['rmse_mm'].items()} for k,m in results[name]['metrics'].items()},flush=True)
    modules = sorted({m.split('.')[0] for m in sys.modules} & {'serial','rclpy','pus6_motor_driver'})
    if modules:
        raise RuntimeError(f'unexpected hardware dependencies: {modules}')
    info = dict(host=socket.gethostname(), hardware_write_count=0, imported_hardware_modules=modules,
                anchor_stride=ANCHOR_STRIDE, history_window_s=args.history_ms/1000, max_imu_age_ms=25,
                imposed_imu_availability_delay_ms=args.imu_delay_ms,
                scope='Same-anchor causal replay of withheld encoder readings. Host receive epochs are sample-time proxies. No independent physical pose/velocity truth.',
                windows_stabilize_s=WINDOWS, cases=results)
    (args.out/'summary.json').write_text(json.dumps(info,ensure_ascii=False,indent=2,allow_nan=False)+'\n')


if __name__ == '__main__':
    main()
