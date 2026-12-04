"""Pilot: estimate a scalar accelerometer correction from past closure errors.

In encoder space q_candidate = q_dual_gyro + lambda*(q_dual_inertial-q_dual_gyro).
For each anchor and horizon, fit a nonnegative bounded lambda with targets
whose complete encoder batches were available before the current anchor.
This is a test of a causal reliability signal, not a deployed pose estimator.
"""
import argparse
from collections import deque
from pathlib import Path
import json
import socket
import sys

import numpy as np

WINDOW_NS = 2_000_000_000
MIN_BATCHES = 4
RIDGE = .05


def read_batch_times(source, keys):
    """Use recorded subscriber availability, since axes are logged together."""
    mapping = {}
    with (source/'joint_feedback.jsonl').open() as f:
        for line in f:
            row = json.loads(line)
            rx = row['raw'].get('per_axis_rx_done_monotonic_ns', [])
            for axis, time in enumerate(rx, 1):
                key = time, axis
                if key in keys:
                    mapping.setdefault(key, row['monotonic_ns'])
    if keys - mapping.keys():
        raise ValueError('could not match all held-out RX values to feedback availability')
    return mapping


def test_case(folder, name, case):
    rows = np.genfromtxt(folder/(name+'.csv'), names=True, delimiter=',', dtype=None, encoding='utf-8')
    keys = {(int(row['target_rx_ns']), int(row['axis'])) for row in rows}
    times = read_batch_times(Path(case['source']), keys)
    available = np.array([times[(row['target_rx_ns'], row['axis'])] for row in rows], dtype='int64')
    if np.any(available < rows['target_rx_ns']):
        raise ValueError('batch cannot arrive before target axis RX')
    result = {}
    for horizon in np.unique(rows['batch_horizon']):
        take = rows['batch_horizon'] == horizon
        s = rows[take]
        ready = available[take]
        delta = s['dual_inertial'] - s['dual_gyro']
        truth = s['measured_m']
        residual = truth - s['dual_gyro']
        score_time = np.argsort(ready, kind='stable')
        order = np.argsort(s['anchor_ns'], kind='stable')
        history = deque()
        next_score = 0
        fitted = []
        last_anchor = None
        gain = 0.
        for i in order:
            t = int(s['anchor_ns'][i])
            if t != last_anchor:
                last_anchor = t
                while next_score < len(score_time) and ready[score_time[next_score]] < t:
                    item = score_time[next_score]
                    if not s['anchor_ns'][item] < ready[item]:
                        raise ValueError('target used without a valid earlier prediction')
                    history.append(item)
                    next_score += 1
                while history and ready[history[0]] < t - WINDOW_NS:
                    history.popleft()
                recent = np.asarray(history, dtype=int)
                gain = 0.
                if len(recent) and len(np.unique(ready[recent])) >= MIN_BATCHES:
                    d = delta[recent]
                    d2 = float(d @ d)
                    if d2 > 1e-16:
                        gain = float(np.clip((d @ residual[recent])/((1+RIDGE)*d2), 0., 1.))
            fitted.append(gain)
        gains = np.zeros(len(s))
        gains[order] = fitted
        estimates = dict(fk_cv=s['fk_cv'], dual_gyro=s['dual_gyro'],
                         dual_inertial=s['dual_inertial'], causal_accel_weight=s['dual_gyro']+gains*delta)
        estimates.update({f'fixed_accel_weight_{w:.2f}':s['dual_gyro']+w*delta for w in (.25,.50,.75)})
        result[str(horizon)] = dict(samples=len(s),
            horizon_median_ms=round(float(np.median(s['target_rx_ns']-s['anchor_ns']))*1e-6,3),
            rmse_mm={key:float(1000*np.sqrt(np.mean((truth-val)**2))) for key,val in estimates.items()},
            gain_p10_p50_p90=np.percentile(gains,[10,50,90]).tolist(),
            fraction_gain_gt_half=float(np.mean(gains>.5)))
    return result


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('inputs', nargs='+', type=Path)
    p.add_argument('--out', required=True, type=Path)
    args=p.parse_args()
    cases={}
    for folder in args.inputs:
        meta=json.loads((folder/'summary.json').read_text())
        for name, case in meta['cases'].items():
            key=folder.name+'/'+name
            cases[key]=test_case(folder,name,case)
            print(key,{k:{m:round(v,5) for m,v in a['rmse_mm'].items()} for k,a in cases[key].items()})
    hardware=sorted({m.split('.')[0] for m in sys.modules} & {'rclpy','serial','pus6_motor_driver'})
    if hardware:
        raise RuntimeError(f'unexpected hardware modules: {hardware}')
    result=dict(host=socket.gethostname(), hardware_write_count=0, imported_hardware_modules=hardware,
        window_s=WINDOW_NS/1e9, ridge_fraction=RIDGE, min_batches=MIN_BATCHES,
        eligibility='recorded joint-feedback subscriber batch epoch strictly before prediction anchor',
        scope='causal retrospective joint-space pilot, no independent pose truth and no controller deployment',
        cases=cases)
    with args.out.open('x') as f:
        json.dump(result,f,indent=2,ensure_ascii=False,allow_nan=False)


if __name__ == '__main__':
    main()
