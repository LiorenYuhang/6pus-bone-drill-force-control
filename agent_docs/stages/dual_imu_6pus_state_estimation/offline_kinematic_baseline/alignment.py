"""Per-axis host RX histories. No ROS, no physical device access."""
from dataclasses import dataclass
from pathlib import Path
import numpy as np
import yaml


@dataclass
class AlignedJointState:
    query_timestamp_ns: int
    q_meters: np.ndarray
    raw_steps_interp: np.ndarray
    data_ages_ms: np.ndarray
    interval_spans_ms: np.ndarray
    is_valid: bool
    is_extrapolated: np.ndarray
    is_stale: np.ndarray
    axis_valid: np.ndarray
    left_stamps_ns: np.ndarray
    right_stamps_ns: np.ndarray
    source_available_ns: np.ndarray
    source_sequences: np.ndarray
    interpolation_weights: np.ndarray
    source_scan_spans_ms: np.ndarray
    method: str
    noncausal: bool


class SixAxisAsynchronousAligner:
    def __init__(self, joint_records, geometry=None):
        if geometry is None:
            root = Path(__file__).resolve().parents[4]
            geometry = yaml.safe_load((root/'bone_ws/src/pus6_kinematics/config/6pus_geometry.yaml').read_text())
        self.geometry = geometry
        self.records = list(joint_records)
        self.num_records = len(self.records)
        self.rejected = []
        self.samples = [[] for _ in range(6)]
        for number, row in enumerate(self.records):
            raw = row.get('raw', {})
            ts, steps = raw.get('per_axis_rx_done_monotonic_ns', []), raw.get('raw_steps', [])
            if len(ts) != 6 or len(steps) != 6:
                self.rejected.append((number, 'incomplete six-axis row'))
                continue
            span = (max(ts)-min(ts))/1e6
            available = row.get('monotonic_ns', max(ts))
            for i in range(6):
                t = ts[i]
                if not isinstance(t, int) or t <= 0:
                    self.rejected.append((number, f'axis {i+1} timestamp invalid'))
                    continue
                if self.samples[i] and t <= self.samples[i][-1][0]:
                    self.rejected.append((number, f'axis {i+1} duplicate/rollback rejected'))
                    continue
                faults = raw.get('fault_codes', [0]*6)
                valid = (isinstance(steps[i], (int, float)) and np.isfinite(steps[i])
                         and len(faults) == 6 and faults[i] == 0 and available >= t)
                self.samples[i].append((t, float(steps[i]) if valid else np.nan,
                    int(available), int(row.get('sequence', number)), span, valid))
        self.timestamps_ns = [np.array([s[0] for s in a], dtype=np.int64) for a in self.samples]
        self.raw_steps = [np.array([s[1] for s in a]) for a in self.samples]
        self.q_geom_m = [self.steps_to_q(v, i) for i, v in enumerate(self.raw_steps)]
        self.min_t_ns = max((a[0] for a in self.timestamps_ns if len(a)), default=0)
        self.max_t_ns = min((a[-1] for a in self.timestamps_ns if len(a)), default=0)

    def steps_to_q(self, steps, axis):
        a = self.geometry['actuator']
        return a['operating_home_stroke_m'][axis] + (
            steps-a['operating_home_raw_steps'][axis])*a['meters_per_step']

    def align(self, query_timestamp_ns, max_age_ns=250_000_000, *, method='offline_linear', knowledge='subscriber'):
        if method not in ('offline_linear', 'causal_zoh') or knowledge not in ('subscriber', 'uart_event'):
            raise ValueError('unknown alignment method/availability model')
        t = int(query_timestamp_ns)
        steps, age, gap, weight, span = [np.full(6, np.nan) for _ in range(5)]
        left, right, available, seq = [np.full(6, -1, dtype=np.int64) for _ in range(4)]
        valid = np.zeros(6, dtype=bool)
        outside = np.ones(6, dtype=bool)
        stale = np.ones(6, dtype=bool)
        for i, samples in enumerate(self.samples):
            stamps = self.timestamps_ns[i]
            k = int(np.searchsorted(stamps, t, side='right'))-1
            if method == 'causal_zoh':
                while k >= 0 and knowledge == 'subscriber' and samples[k][2] > t:
                    k -= 1
                if k < 0:
                    continue
                l = r = samples[k]
                alpha = 0.
            else:
                if k < 0:
                    continue
                if stamps[k] == t:
                    l = r = samples[k]
                    alpha = 0.
                elif k+1 < len(samples):
                    l, r = samples[k:k+2]
                    alpha = (t-l[0])/(r[0]-l[0])
                else:
                    continue
            left[i], right[i], available[i], seq[i] = l[0], r[0], max(l[2], r[2]), l[3]
            weight[i], age[i], gap[i], span[i] = alpha, (t-l[0])/1e6, (r[0]-l[0])/1e6, max(l[4], r[4])
            outside[i] = False
            stale[i] = t-l[0] > max_age_ns or r[0]-l[0] > max_age_ns
            valid[i] = l[5] and r[5] and not stale[i]
            if valid[i]:
                steps[i] = (1-alpha)*l[1]+alpha*r[1]
        return AlignedJointState(t, np.array([self.steps_to_q(s, i) for i, s in enumerate(steps)]),
            steps, age, gap, bool(valid.all()), outside, stale, valid, left, right,
            available, seq, weight, span, method, method == 'offline_linear')

    def events(self):
        """Independent observation rows, with original scan span/seq and availability."""
        return sorted([dict(state_stamp=s[0], axis=i+1, raw_steps=s[1],
                    q_m=float(self.steps_to_q(s[1], i)), available_stamp=s[2],
                    sequence=s[3], scan_span_ms=s[4], valid=bool(s[5]))
                    for i, a in enumerate(self.samples) for s in a],
                    key=lambda x: (x['state_stamp'], x['axis']))

    def scan_centers(self):
        """Offline representative snapshots; later axes may occur after this stamp."""
        for j, rec in enumerate(self.records):
            raw = rec.get('raw', {})
            if len(raw.get('raw_steps', [])) != 6 or len(raw.get('per_axis_rx_done_monotonic_ns', [])) != 6:
                continue
            rx = np.array(raw['per_axis_rx_done_monotonic_ns'], dtype=np.int64)
            begin, end = raw.get('snapshot_start_monotonic_ns', int(rx.min())), raw.get('snapshot_end_monotonic_ns', int(rx.max()))
            if not 0 < begin <= end or begin > rx.min() or end < rx.max():
                continue
            t = (begin+end)//2
            s = np.asarray(raw['raw_steps'], dtype=float)
            faults = np.asarray(raw.get('fault_codes', [0]*6))
            valid = np.isfinite(s) & (rx > 0) & (faults == 0)
            yield AlignedJointState(t, np.array([self.steps_to_q(v, i) for i, v in enumerate(s)]),
                s, (t-rx)/1e6, np.zeros(6), bool(valid.all()), np.zeros(6, bool),
                np.zeros(6, bool), valid, rx, rx, np.full(6, rec.get('monotonic_ns', int(rx.max())), np.int64),
                np.full(6, rec.get('sequence', j), np.int64), np.zeros(6),
                np.full(6, (rx.max()-rx.min())/1e6), 'scan_center', True)
