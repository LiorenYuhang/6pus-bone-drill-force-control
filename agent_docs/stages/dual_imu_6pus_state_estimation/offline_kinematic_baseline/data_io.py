"""Read immutable JSONL events; each IMU channel has independent validity."""
import json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation, Slerp
from offline_kinematics import quat_normalize


def load_jsonl(path):
    records, issues = [], []
    previous = None
    with Path(path).open() as f:
        for line_number, line in enumerate(f, 1):
            if not line.strip():
                continue
            try:
                row = json.loads(line)
                if not isinstance(row, dict) or not isinstance(row.get('monotonic_ns'), int) or 'raw' not in row:
                    raise ValueError('event requires integer monotonic_ns and raw payload')
                t = row['monotonic_ns']
                if previous is not None and t <= previous:
                    issues.append(dict(line=line_number, reason='nonincreasing callback timestamp'))
                previous = t
                records.append(row)
            except (ValueError, TypeError) as exc:
                issues.append(dict(line=line_number, reason=str(exc)))
    return records, issues


def channel(row, name):
    raw = row.get('raw', {})
    keys = 'xyzw' if name == 'orientation' else 'xyz'
    try:
        cov = np.asarray(raw[name+'_covariance'], dtype=float)
        value = np.array([raw[name][k] for k in keys], dtype=float)
        valid = (cov.shape == (9,) and np.isfinite(cov).all() and cov[0] >= 0
                 and np.isfinite(value).all())
        if name == 'orientation' and valid:
            value, _ = quat_normalize(value)
        return value, bool(valid)
    except (ValueError, TypeError, KeyError):
        return np.full(len(keys), np.nan), False


class ImuTimeline:
    def __init__(self, records):
        self.records = records  # preserve every partial/invalid event, no replacement
        self.channels = {}
        self.invalid_counts = {}
        for name in ('orientation', 'angular_velocity', 'linear_acceleration'):
            times, values, sequences = [], [], []
            invalid = 0
            for index, row in enumerate(records):
                value, ok = channel(row, name)
                if not ok:
                    invalid += 1
                    continue
                t = row['monotonic_ns']
                if times and t <= times[-1]:
                    invalid += 1
                    continue
                times.append(t); values.append(value); sequences.append(row.get('sequence', index))
            self.channels[name] = (np.array(times, np.int64), np.array(values), np.array(sequences, np.int64))
            self.invalid_counts[name] = invalid

    def orientation(self, stamp, max_gap_ns=30_000_000):
        times, values, seq = self.channels['orientation']
        k = int(np.searchsorted(times, stamp, side='right'))-1
        if k < 0:
            return None
        if times[k] == stamp:
            return dict(R=Rotation.from_quat(values[k]).as_matrix(), left_ns=int(times[k]),
                        right_ns=int(times[k]), alpha=0., source_sequences=[int(seq[k]), int(seq[k])], noncausal=False)
        if k+1 >= len(times) or times[k+1]-times[k] > max_gap_ns:
            return None
        # Subtract int64 epoch before conversion to floating point.
        gap = int(times[k+1]-times[k]); alpha = (stamp-int(times[k]))/gap
        r = Slerp([0., float(gap)], Rotation.from_quat(values[k:k+2]))([float(stamp-times[k])])[0]
        return dict(R=r.as_matrix(), left_ns=int(times[k]), right_ns=int(times[k+1]),
                    alpha=float(alpha), source_sequences=[int(seq[k]), int(seq[k+1])], noncausal=True)
