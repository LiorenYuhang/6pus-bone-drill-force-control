import json
import threading
import time
from pathlib import Path

import pytest
import yaml
from rosidl_runtime_py.convert import message_to_ordereddict
from pus6_state_estimation.recording import (AsyncJsonlWriter, event, geometry_q,
                                             json_safe, new_session, save_json)
from pus6_state_estimation.mock_sources import imu_message, motor_message


@pytest.fixture
def geometry():
    from pus6_kinematics.geometry_config import default_geometry_config_path
    return yaml.safe_load(default_geometry_config_path().read_text())


def row(stream, msg, geometry=None):
    msg.header.stamp.sec = 1_794_000_000
    msg.header.stamp.nanosec = 123456789
    return event(stream, message_to_ordereddict(msg), 7, 10001,
                 1794000000123456789, 1794000000123456790, geometry)


@pytest.mark.parametrize('stream', ['base_imu', 'platform_imu'])
@pytest.mark.parametrize('index,expected', [(0, [True, True, True]),
    (1, [False, True, False]), (2, [False, False, True])])
def test_complete_and_partial_imu_preserved(stream, index, expected):
    msg = imu_message(index)
    r = row(stream, msg)
    assert [f['valid'] for f in r['derived']['channels'].values()] == expected
    assert r['raw'] == message_to_ordereddict(msg)
    assert r['sequence'] == 7 and r['monotonic_ns'] == 10001
    assert r['wall_time_ns'] == 1794000000123456789
    assert r['ros_header_ns'] == 1794000000123456789
    assert r['unavailable']['device_tid'] == 'unavailable'


def test_zero_and_nonfinite_quaternion_never_drop_raw():
    msg = imu_message(0)
    msg.orientation.w = 0.
    assert not row('base_imu', msg)['derived']['channels']['orientation']['valid']
    msg.orientation.x = float('nan')
    r = row('base_imu', msg)
    assert not r['derived']['channels']['orientation']['finite']
    assert json.loads(json.dumps(json_safe(r), allow_nan=False))['raw']['orientation']['x'] == {'nonfinite': 'nan'}


def test_motor_raw_time_fields_and_geometry_offset(geometry):
    msg = motor_message(42)
    r = row('joint_feedback', msg, geometry)
    assert r['raw'] == message_to_ordereddict(msg)
    assert r['raw']['uart_cycle_sequence'] == 42
    assert len(set(r['raw']['per_axis_rx_done_monotonic_ns'])) == 6
    assert r['raw']['positions_meters'][0] == .025
    assert r['derived']['q_geometry_m'][0] == .05
    msg.positions_meters = [.05]*6  # already offset publisher must not add offset twice
    assert row('joint_feedback', msg, geometry)['derived']['q_geometry_m'][0] == .05
    assert geometry_q([0]*6, geometry) == pytest.approx([.025]*6)
    assert geometry_q([-1]*6, geometry) == pytest.approx([.024975]*6)


def test_geometry_rejects_incomplete_feedback(geometry):
    with pytest.raises(ValueError):
        geometry_q([1000]*5, geometry)


def test_unique_session_and_saved_records(tmp_path):
    first, second = new_session(tmp_path, 'e0'), new_session(tmp_path, 'e0')
    assert first != second
    sink = AsyncJsonlWriter(first)
    for i in range(10):
        assert sink.submit(dict(stream='base_imu', sequence=i))
    health = sink.close()
    records = [json.loads(x) for x in (first/'base_imu.jsonl').read_text().splitlines()]
    assert [r['sequence'] for r in records] == list(range(10))
    assert health['written'] == {'base_imu': 10}
    assert health['closed'] and health['error'] is None and not health['dropped']
    save_json(first/'summary.json', health)
    assert json.loads((first/'summary.json').read_text()) == health


def test_slow_disk_bounded_overflow_is_counted(tmp_path):
    entered, release = threading.Event(), threading.Event()
    class Slow(AsyncJsonlWriter):
        def _write(self, file, r):
            entered.set()
            assert release.wait(2)
            super()._write(file, r)
    sink = Slow(tmp_path, capacity=2)
    sink.submit(dict(stream='base_imu', sequence=0))
    assert entered.wait(1)
    for i in range(1, 5):
        sink.submit(dict(stream='base_imu', sequence=i))
    assert sink.queue.qsize() == 2
    assert sink.dropped == {'base_imu': 2}
    release.set()
    health = sink.close()
    assert health['written'] == {'base_imu': 3}


def test_disk_failure_is_reported_and_existing_data_not_overwritten(tmp_path):
    (tmp_path/'base_imu.jsonl').write_text('original\n')
    sink = AsyncJsonlWriter(tmp_path)
    sink.submit(dict(stream='base_imu'))
    sink.thread.join(timeout=2)
    assert sink.error and 'FileExistsError' in sink.error
    assert not sink.submit(dict(stream='base_imu'))
    assert sink.close()['dropped'] == {'base_imu': 1}
    assert (tmp_path/'base_imu.jsonl').read_text() == 'original\n'
