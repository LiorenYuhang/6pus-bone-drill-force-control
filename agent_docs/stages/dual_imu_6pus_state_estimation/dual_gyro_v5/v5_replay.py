"""Identical causal event stream for the preserved V3, V4 and V5 estimators."""
import numpy as np
from scipy.spatial.transform import Rotation

from evaluate_formal_disturbance_v2 import feed_recorded_imu
from feedback import DualGyro, stamp_from_ros
from estimator import DualGyroV4
from v4_replay import bias_window
from v5_filter import DualGyroV5


def feed_imu(observer, row):
    feed_recorded_imu(observer, row, stamp_from_ros)
    if isinstance(observer, DualGyroV5) and row.get('linear_acceleration_covariance', [-1.])[0] >= 0:
        side = 'B' if row['sensor'] == 'base' else 'P'
        source = row['receipt_ns'] - (row['receiver_ros_ns']-row['header_ns'])
        if 0 <= row['receipt_ns']-source <= 25_000_000:
            observer.observe_accel(side, source, row['acceleration_m_s2'])


def observe_joint(observer, row):
    now = row['now_ns']
    observer.joint(now, row['uart_cycle_sequence'], row['actual_positions_steps'],
                   row['per_axis_rx_done_monotonic_ns'], row['fault_codes'])


def make_estimator(name, calibration, geometry, settings):
    if name == 'V3':
        return DualGyro(calibration, geometry)
    if name == 'V4':
        return DualGyroV4(calibration, geometry)
    return DualGyroV5(calibration, geometry, settings)


class SharedGeometry:
    """Reuse the deterministic FK result at one event across paired branches."""

    def __init__(self, geometry):
        self.geometry = geometry
        self.event = None
        self.result = None

    def __getattr__(self, name):
        return getattr(self.geometry, name)

    def ingest(self, row, origin):
        key = (row['monotonic_ns'], origin)
        if key != self.event:
            self.result = self.geometry.ingest(row, origin)
            self.event = key
        return self.result


def replay(imu, joints, queries, qb0, observers, quiet=None):
    geometry = SharedGeometry(next(iter(observers.values())).geometry)
    for observer in observers.values():
        observer.geometry = geometry
    events = [(r['receipt_ns'], 0, r) for r in imu]
    events += [(r['now_ns'], 1, r) for r in joints]
    if quiet is not None:
        events.append((quiet[1], 2, bias_window(imu, *quiet)))
    events.sort(key=lambda e: (e[0], e[1]))
    traces = {name: [] for name in observers}
    cursor = 0
    for now in queries:
        while cursor < len(events) and events[cursor][0] <= now:
            stamp, code, row = events[cursor]
            cursor += 1
            for name, observer in observers.items():
                if code == 0:
                    feed_imu(observer, row)
                elif code == 1:
                    if observer.rotation is not None and observer._gyro_ready(stamp) and stamp >= observer.state_ns:
                        dt = (stamp-observer.state_ns)*1e-9
                        b, p = (observer.gyros[s][1] for s in ('B', 'P'))
                        prediction = (Rotation.from_rotvec(-dt*b).as_matrix() @ observer.rotation
                                      @ Rotation.from_rotvec(dt*p).as_matrix())
                    else:
                        prediction = None
                    observe_joint(observer, row)
                    if observer.rotation is not None and prediction is not None:
                        if isinstance(observer, DualGyroV5):
                            observer.last_jump = observer.anchor_info['jump']
                        else:
                            observer.last_jump = Rotation.from_matrix(observer.rotation @ prediction.T).as_rotvec()
                    else:
                        observer.last_jump = None
                elif name != 'V3':
                    observer.set_quiet_gyro_bias(row)
        for name, observer in observers.items():
            out = observer.estimate(int(now), qb0)
            if out['valid']:
                anchor = observer.anchor
                dt = (now-anchor['stamp'])*1e-9
                out.setdefault('p_bp_m', anchor['p'] + anchor['v']*dt)
                out.setdefault('v_bp_m_s', anchor['v'])
                out['jump'] = getattr(observer, 'last_jump', None)
                out['fk_condition'] = anchor['condition']
            traces[name].append(out)
    return traces


def scores(times, traces, reference, p_world=None, start=5., stop=13.):
    common = np.logical_and.reduce([[r['valid'] for r in v] for v in traces.values()])
    t = times[common]
    reference = Rotation.from_matrix(reference[common])
    scores = {}
    demean = lambda x: np.sqrt(np.mean(x**2, axis=0))
    for name, trace in traces.items():
        data = [r for i, r in enumerate(trace) if common[i]]
        r = Rotation.from_matrix([row['r_wp'] for row in data])
        err = (r * reference.inv()).as_rotvec(degrees=True)
        late = (t >= stop+5) & (t <= stop+30)
        active = (t >= start) & (t <= stop)
        jump = [a['jump'] for i, a in enumerate(data)
                if a['jump'] is not None and (i == 0 or a['anchor_cycle'] != data[i-1]['anchor_cycle'])]
        scores[name] = dict(valid=sum(r['valid'] for r in trace), so3_rmse_deg=float(demean(np.linalg.norm(err, axis=1))),
                            axes_rmse_deg=demean(err), active_axes_rmse_deg=demean(err[active]) if active.any() else None,
                            late_axes_rmse_deg=demean(err[late]) if late.any() else None,
                            late_bias_deg=err[late].mean(0) if late.any() else None,
                            late_drift_deg_s=np.polyfit(t[late], err[late], 1)[0] if late.sum()>2 else None,
                            anchor_jump_p95_deg=np.rad2deg(np.percentile(np.linalg.norm(jump, axis=1), 95)) if jump else None,
                            anchor_jump_axes_p95_deg=np.rad2deg(np.percentile(abs(np.array(jump)), 95, axis=0)) if jump else None)
        if p_world is not None:
            actual = np.asarray([np.asarray(r['r_wb']) @ r['p_bp_m'] for r in data])
            scores[name]['world_position_rmse_mm'] = demean((actual-p_world[common])*1000.)
            if late.any():
                scores[name]['late_world_position_bias_mm'] = ((actual-p_world[common])*1000.)[late].mean(0)
    return scores, common
