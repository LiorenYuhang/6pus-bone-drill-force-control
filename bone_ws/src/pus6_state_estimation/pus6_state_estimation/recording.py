"""Pure event conversion and bounded asynchronous storage; no ROS/serial imports."""
from collections import Counter
from datetime import datetime
import json
import math
from pathlib import Path
import queue
import threading
import time


def json_safe(value):
    """Keep nonfinite raw values explicit while producing standards-compliant JSON."""
    if isinstance(value, float) and not math.isfinite(value):
        return {'nonfinite': repr(value)}
    if isinstance(value, dict):
        return {k: json_safe(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [json_safe(v) for v in value]
    return value


def save_json(path, value):
    path = Path(path)
    temporary = path.with_suffix(path.suffix + '.tmp')
    temporary.write_text(json.dumps(json_safe(value), ensure_ascii=False,
                                   allow_nan=False, indent=2) + '\n')
    temporary.replace(path)


def new_session(root, experiment):
    if not experiment or any(c not in 'abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-' for c in experiment):
        raise ValueError('experiment must contain only letters, digits, _ or -')
    path = Path(root).expanduser().resolve() / (
        experiment + '_' + datetime.now().astimezone().strftime('%Y%m%d_%H%M%S_%f'))
    path.mkdir(parents=True, exist_ok=False)
    return path


def header_ns(message):
    stamp = message['header']['stamp']
    return int(stamp['sec']) * 1_000_000_000 + int(stamp['nanosec'])


def vector(value, keys):
    return [float(value[k]) for k in keys]


def imu_validity(message):
    result = {}
    for field, keys in [('orientation', 'xyzw'), ('angular_velocity', 'xyz'),
                        ('linear_acceleration', 'xyz')]:
        values = vector(message[field], keys)
        covariance = message[field + '_covariance']
        present = bool(covariance) and covariance[0] >= 0
        finite = all(math.isfinite(v) for v in values)
        norm_ok = field != 'orientation' or sum(v*v for v in values) > 1e-18
        result[field] = dict(available=present, finite=finite,
                             valid=present and finite and norm_ok,
                             covariance_known=present and any(v != 0 for v in covariance))
    return result


def geometry_q(raw_steps, geometry):
    if len(raw_steps) != 6 or not all(type(x) is int for x in raw_steps):
        raise ValueError('six integer raw steps required')
    a = geometry['actuator']
    return [home + (s - zero) * a['meters_per_step'] for s, zero, home in zip(
        raw_steps, a['operating_home_raw_steps'], a['operating_home_stroke_m'])]


def event(stream, message, sequence, monotonic_ns, wall_time_ns, ros_now_ns, geometry=None):
    """Raw payload is immutable; all interpretations live under derived."""
    derived = {}
    if stream in ('base_imu', 'platform_imu'):
        derived['channels'] = imu_validity(message)
    elif stream == 'joint_feedback':
        if geometry is None:
            raise ValueError('geometry is required')
        derived.update(motor_ids=list(range(1, 7)),
                       q_geometry_m=geometry_q(message['raw_steps'], geometry),
                       q_formula='home_stroke_m + (raw_steps-home_raw_steps)*meters_per_step',
                       position_validity='unavailable: publisher has no position_valid field',
                       per_axis_time_semantics='host receive/drain completion; not device sampling',
                       actual_mode='unavailable: force_mode_confirmed is not a per-axis mode readback')
    else:
        raise ValueError('unknown stream')
    return dict(schema_version=1, stream=stream, sequence=sequence,
                monotonic_ns=int(monotonic_ns), wall_time_ns=int(wall_time_ns),
                wall_time_unix_s=wall_time_ns / 1e9, ros_now_ns=int(ros_now_ns),
                ros_header_ns=header_ns(message), raw=message, derived=derived,
                unavailable=dict(device_tid='unavailable', device_sample_time='unavailable',
                                 raw_serial_frame='unavailable'))


class AsyncJsonlWriter:
    def __init__(self, directory, capacity=8192):
        if capacity < 1:
            raise ValueError('capacity must be positive')
        self.directory = Path(directory)
        self.queue = queue.Queue(capacity)
        self.accepted = Counter()
        self.written = Counter()
        self.dropped = Counter()
        self.error = None
        self.accepting = True
        self.thread = threading.Thread(target=self._work, name='research-jsonl-writer', daemon=True)
        self.thread.start()

    def submit(self, row):
        stream = row['stream']
        if not self.accepting or self.error is not None:
            self.dropped[stream] += 1
            return False
        try:
            self.queue.put_nowait(row)
        except queue.Full:
            self.dropped[stream] += 1
            return False
        self.accepted[stream] += 1
        return True

    def _write(self, file, row):
        file.write(json.dumps(json_safe(row), ensure_ascii=False, allow_nan=False) + '\n')

    def _work(self):
        files = {}
        last_flush = time.monotonic()
        try:
            while True:
                try:
                    row = self.queue.get(timeout=.5)
                except queue.Empty:
                    for file in files.values():
                        file.flush()
                    continue
                if row is None:
                    break
                stream = row['stream']
                if stream not in files:
                    files[stream] = (self.directory / (stream + '.jsonl')).open('x', buffering=65536)
                self._write(files[stream], row)
                self.written[stream] += 1
                if time.monotonic() - last_flush > 1:
                    for file in files.values():
                        file.flush()
                    last_flush = time.monotonic()
        except Exception as exc:
            self.error = f'{type(exc).__name__}: {exc}'
        finally:
            for file in files.values():
                try:
                    file.close()
                except Exception as exc:
                    self.error = f'{type(exc).__name__}: {exc}'

    def close(self):
        self.accepting = False
        if self.thread.is_alive():
            try:
                self.queue.put(None, timeout=5)
            except queue.Full:
                self.error = self.error or 'writer close queue timeout'
        self.thread.join(timeout=10)
        return dict(accepted=dict(self.accepted), written=dict(self.written),
                    dropped=dict(self.dropped), error=self.error,
                    closed=not self.thread.is_alive(), queued=self.queue.qsize())
