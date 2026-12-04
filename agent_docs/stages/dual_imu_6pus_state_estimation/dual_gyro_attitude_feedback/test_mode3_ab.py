import json
from threading import Lock
from types import SimpleNamespace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from feedback import DualGyro, bootstrap_v2
from mode3_ab import DualGyroImuSource, DualGyroMode3Plan, RecordedImuSource, run_ab
from pus6_force_control.dual_imu_attitude import DualQuaternionBuffer, load_attitude_parameters
from pus6_force_control.mode3_dual_imu import DualImuPlan
from pus6_force_control.process_recording import AsyncRecords
from sensor_msgs.msg import Imu
import yaml

Q = [0.0, 0.0, 0.0, 1.0]


class FakeDualSource:
    kind = "FAKE_DUAL_IMU"

    def __init__(self, dual):
        self.dual = dual
        self.dual_lock = Lock()
        self.lag_ns = 0
        self.base_q = Q

    def activate(self, elapsed_s):
        pass

    def snapshot(self, now_ns):
        return dict(sample_ns=int(now_ns - self.lag_ns), now_ns=int(now_ns),
                    base_q_xyzw=list(self.base_q), platform_q_xyzw=list(Q),
                    time_basis="fake")

    def close(self):
        pass


def _warm_dual():
    cal = json.loads(bootstrap_v2.DEFAULT_CALIBRATION.read_text())
    geom = yaml.safe_load(bootstrap_v2.DEFAULT_GEOMETRY.read_text())
    d = DualGyro(cal, geom)
    t = 2_000_000_000
    for i in range(11):
        now = t + i * 5_000_000
        for s in ("B", "P"):
            d.imu(s, now, now, now, d.bias[s], Q if s == "B" else None)
        if i % 4 == 0:
            d.joint(now, i, [1000] * 6, [now - 1] * 6, [0] * 6)
    return d, now


def test_mode3_ab_mock_A_runs_untouched_baseline(tmp_path):
    out = tmp_path / "A"
    report = run_ab("A", "combined", out, 0.2, hardware=False, hardware_qualified=False, start_imus=False)
    assert report["outcome"] == "motion_complete"
    assert report["all_mode0_exit_confirmed"]
    assert report["hardware_write_count"] == 0
    meta = json.loads((out / "ab_meta.json").read_text())
    assert meta["mode"] == "A" and meta["attitude_feedback"] == "platform_imu"
    assert (out / "parent_reference_details.jsonl").is_file()
    assert (out / "dual_imu_report.json").is_file()


def test_dual_gyro_mode3_plan_aligns_feedforward_and_replaces_only_attitude():
    dual, now = _warm_dual()
    src = FakeDualSource(dual)
    params = load_attitude_parameters()
    t_now = [now]
    plan_b = DualGyroMode3Plan([1000] * 6, source=src, parameters=params, duration_s=1.0, clock=lambda: t_now[0])
    plan_a = DualImuPlan([1000] * 6, source=src, parameters=params, duration_s=1.0, clock=lambda: t_now[0])

    # Advance 20 ms with +3 deg base rotation in DualGyro while legacy snapshot base_q stays Q
    t_now[0] += 20_000_000
    turn = Rotation.from_euler("x", 3.0, degrees=True).as_matrix()
    cb = dual.mount["B"]
    q_b_now = Rotation.from_matrix(cb.T @ turn @ cb).as_quat()
    dual.imu("B", t_now[0], t_now[0], t_now[0], dual.bias["B"], q_b_now)
    dual.imu("P", t_now[0], t_now[0], t_now[0], dual.bias["P"], None)
    dual.joint(t_now[0], 20, [1000] * 6, [t_now[0] - 1] * 6, [0] * 6)

    _, _ = plan_a.target("stabilize", 0.02)
    _, _ = plan_b.target("stabilize", 0.02)
    af = plan_b.control_diagnostics["attitude_feedback"]
    assert af["used"] == "dual_gyro"
    assert af["feedforward_aligned_now"] is True
    assert af["fallback"] is None
    # Mode A saw stale 0 deg base; Mode B aligned base feedforward to +3 deg
    assert np.linalg.norm(Rotation.from_matrix(plan_a.control_diagnostics["base_rotation_mechanical"]).as_rotvec(degrees=True)) < 1e-6
    assert abs(Rotation.from_matrix(plan_b.control_diagnostics["base_rotation_mechanical"]).as_rotvec(degrees=True)[0] - 3.0) < 0.05


def test_same_epoch_rotations_on_first_update_and_fallback_clock():
    dual, epoch = _warm_dual()
    src = FakeDualSource(dual)
    src.lag_ns = 18_000_000
    now = [epoch]
    plan = DualGyroMode3Plan([1002, 998, 1000, 1000, 999, 1001], source=src,
                            parameters=load_attitude_parameters(), clock=lambda: now[0])
    base_at_header = Rotation.from_rotvec([.02, -.01, .04]).as_matrix()
    b = np.array([.06, .12, -.02])
    p = np.array([-.02, .04, .22])
    source_ns = epoch + 5_000_000
    receipt_ns = source_ns + 3_000_000
    cb, cp = (dual.mount[s] for s in ("B", "P"))
    dual.imu("B", receipt_ns, source_ns, source_ns, cb.T @ b + dual.bias["B"],
             Rotation.from_matrix(cb.T @ base_at_header @ cb).as_quat())
    dual.imu("P", receipt_ns, source_ns, source_ns, cp.T @ p + dual.bias["P"])
    state = dual.rotation.copy()
    state_ns = dual.state_ns
    now[0] = receipt_ns + 5_000_000
    rb = base_at_header @ Rotation.from_rotvec((now[0] - source_ns)*1e-9*b).as_matrix()
    dt = (now[0] - state_ns)*1e-9
    rbp = Rotation.from_rotvec(-dt*b).as_matrix() @ state @ Rotation.from_rotvec(dt*p).as_matrix()
    target, _ = plan.target("stabilize", 0.)
    diag = plan.control_diagnostics
    info = diag["attitude_feedback"]
    assert info["used"] == "dual_gyro"
    assert diag["imu"]["sample_ns"] == info["estimate"]["estimate_ns"] == now[0]
    assert info["legacy_imu"]["sample_ns"] == now[0] - src.lag_ns
    np.testing.assert_allclose(diag["base_rotation_mechanical"], rb, atol=1e-12)
    np.testing.assert_allclose(diag["relative_base_platform_rotation"], rbp, atol=1e-12)
    np.testing.assert_allclose(info["used_r_wp"], rb @ rbp, atol=1e-12)
    np.testing.assert_array_equal(dual.rotation, state)
    assert dual.state_ns == state_ns
    assert not dual.estimate(receipt_ns - 1, plan.controller.qb0)["valid"]

    dual.invalidate_imu("P", "injected_gyro_failure")
    now[0] += 10_000_000
    held, _ = plan.target("stabilize", .01)
    np.testing.assert_array_equal(held, target)
    assert plan.control_diagnostics["attitude_feedback"]["used"] == "fallback_waiting_native_time"
    assert not plan.control_diagnostics["observer_updated"]
    dual.imu("B", now[0], now[0], now[0], dual.bias["B"], Q)
    dual.imu("P", now[0], now[0], now[0], dual.bias["P"])
    dual.joint(now[0], 20, [1000]*6, [now[0]-1]*6, [0]*6)
    now[0] += 12_000_000
    plan.target("stabilize", .022)
    info = plan.control_diagnostics["attitude_feedback"]
    assert info["estimate"]["valid"]
    assert info["used"] == "platform_imu_fallback_transition"
    assert info["fallback"] == "injected_gyro_failure"
    assert plan.controller.last_ns == now[0] - src.lag_ns


@pytest.mark.parametrize("cls", [RecordedImuSource, DualGyroImuSource])
def test_raw_orientation_and_gyro_packets_are_saved_and_routed(tmp_path, cls):
    source = cls.__new__(cls)
    source.records = AsyncRecords(tmp_path)
    source.buffer = DualQuaternionBuffer()
    source.dual, _ = _warm_dual()
    source.dual_lock = Lock()
    stamp = 10_000_000_000
    source.node = SimpleNamespace(get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=stamp)))
    rows = []
    try:
        for name, side in (("base", "B"), ("platform", "P")):
            msg = Imu()
            msg.header.stamp.sec = 10
            msg.header.frame_id = f"pus6_{name}_imu_link"
            msg.orientation_covariance[0] = -1.
            msg.orientation.w = 1.
            v = source.dual.bias[side] + [0., .1, 0.]
            msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = map(float, v)
            source.receive(name, msg)
            rows.append(v)
        assert not any(source.buffer.history.values())
        for name in ("base", "platform"):
            q_msg = Imu()
            q_msg.header.stamp.sec = 10
            q_msg.header.stamp.nanosec = 1
            q_msg.angular_velocity_covariance[0] = -1.
            q_msg.orientation.w = 1.
            stamp += 1
            source.receive(name, q_msg)
            assert len(source.buffer.history[name]) == 1
    finally:
        assert source.records.close() == dict(dropped=0, error=None, closed=True)
    recorded = [json.loads(line) for line in (tmp_path/"raw_imu.jsonl").read_text().splitlines()]
    assert [r["sensor"] for r in recorded] == ["base", "platform"] * 2
    assert all(r["orientation_covariance"][0] == -1. and r["header_ns"] == 10_000_000_000
               for r in recorded[:2])
    assert all(r["angular_velocity_covariance"][0] == -1. and r["orientation_xyzw"] == Q
               for r in recorded[2:])
    np.testing.assert_array_equal([r["gyro_rad_s"] for r in recorded[:2]], rows)
    if cls is DualGyroImuSource:
        for side in ("B", "P"):
            np.testing.assert_allclose(source.dual.gyros[side][1], source.dual.mount[side] @ [0., .1, 0.])
