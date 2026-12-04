import numpy as np
import pytest
import rclpy
from rclpy.parameter import Parameter
from scipy.spatial.transform import Rotation
from controller import CandidateNode, make_estimator
from feedback import FeedbackPID, stamp_from_ros
from pus6_force_control.active_stabilization import ActiveStabilizer, StabilizationConfig

Q = [0, 0, 0, 1]
ZERO = [0, 0, 0]
T = 2_000_000_000


def warm():
    e = make_estimator()
    for i in range(11):
        now = T + i * 5_000_000
        for side in ("B", "P"):
            e.imu(side, now, now, now, e.bias[side], Q if side == "B" else None)
        if i % 4 == 0:
            e.joint(now, i, [1000]*6, [now-1]*6, [0]*6)
    return e, now


def test_causal_frames_and_release():
    e, now = warm()
    ready = e.estimate(now, Q)
    assert ready["valid"] and np.linalg.norm(ready["omega_world_rad_s"]) < 1e-10
    turn = Rotation.from_euler("x", 4, degrees=True)
    c = e.mount["B"]
    e.base_q = (now, Rotation.from_matrix(c.T @ turn.as_matrix() @ c).as_quat())
    result = e.estimate(now, Q)
    np.testing.assert_allclose(result["r_wp"], turn.as_matrix() @ np.asarray(result["r_bp"]), atol=1e-12)
    assert not e.estimate(now-1, Q)["valid"]
    assert not e.estimate(now+26_000_000, Q)["valid"]
    assert not e.estimate(now, None)["valid"]


@pytest.mark.parametrize("fault", ["base_missing", "platform_missing", "clock_rollback", "encoder_fault", "base_q_missing"])
def test_reject_each_fault(fault):
    e, now = warm()
    if fault in ("base_missing", "platform_missing"):
        del e.gyros["B" if fault == "base_missing" else "P"]
    if fault == "clock_rollback":
        e.imu("P", now, now-1, now-1, ZERO)
    if fault == "encoder_fault":
        e.joint(now+1, 12, [1000]*6, [now]*6, [0,0,0,0,0,1])
    if fault == "base_q_missing":
        e.base_q = None
    assert not e.estimate(now, Q)["valid"]
    with pytest.raises(ValueError):
        stamp_from_ros(now+1, now, now)


def test_pid_shadow_and_dual_injection_fallback():
    e, now = warm()
    pose = np.r_[e.anchor["p"],Rotation.from_matrix(e.anchor["R"]).as_euler("xyz")]
    klass = StabilizationConfig()
    old = ActiveStabilizer(clock=lambda: now)
    baseline, shadow, dual = (FeedbackPID(klass, clock=lambda: now, estimator=est, mode=mode)
                              for est, mode in ((None,"pid"),(e,"shadow"),(e,"pid_dual_gyro")))
    controllers = old, baseline, shadow, dual
    for model in controllers:
        model.capture(pose,Q,Q,now-20_000_000)
    pq = Rotation.from_euler("x", .20, degrees=True).as_quat()
    args = pose,Q,pq,ZERO,ZERO
    result = [m.target_pose(*args,sample_ns=now) for m in controllers]
    for i in (1,2):
        np.testing.assert_array_equal(result[0][0],result[i][0])
    assert result[3][1]["attitude_feedback"]["used"] == "dual_gyro"
    assert not np.allclose(result[3][0][3:],result[0][0][3:])
    np.testing.assert_array_equal(result[3][0][:3], result[0][0][:3])
    e.invalidate("simulated_drop")
    assert dual.target_pose(*args,sample_ns=now+20_000_000)[1]["attitude_feedback"]["fallback"] == "simulated_drop"
    dual.estimator = warm()[0]
    assert dual.target_pose(*args,sample_ns=now+40_000_000)[1]["attitude_feedback"]["used"] == "pid"


@pytest.mark.parametrize("mode", ["pid", "shadow", "pid_dual_gyro"])
def test_real_node_dry_candidate(mode):
    rclpy.init(args=[])
    node = None
    try:
        node = CandidateNode(parameter_overrides=[
            Parameter("attitude_feedback",value=mode), Parameter("execution_backend",value="joint_position_force")])
        assert not node.enabled and node.dry_run and not node.hardware_write_enabled
        assert node.axial_cmd_pub.topic_name == "/pus6/force_control/axial_forces_dry_run"
        assert node.stabilizer.mode == mode
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


def test_force_cycle_consumes_dual_gyro_and_fault_reverts_to_pid():
    from sensor_msgs.msg import Imu
    from std_srvs.srv import SetBool
    from pus6_msgs.msg import TimedJointFeedback

    now = [10_000_000_000]
    rclpy.init(args=[])
    node = CandidateNode(clock=lambda:now[0], parameter_overrides=[
        Parameter("attitude_feedback",value="pid_dual_gyro"),
        Parameter("execution_backend",value="joint_position_force"),
        Parameter("joint_use_latest_feedback",value=True)])
    node.timer.cancel()
    try:
        req = SetBool.Request()
        req.data = True
        assert node._enable(req, SetBool.Response()).success
        for k in range(41):
            now[0] += 5_000_000
            for side, history in (("B",node.base_imu),("P",node.platform_imu)):
                msg = Imu()
                msg.header.stamp = node.get_clock().now().to_msg()
                if k >= 40 and side == "P":
                    msg.header.stamp.sec -= 1
                q = Rotation.from_euler("x", .2 if side == "P" and k>15 else 0, degrees=True).as_quat()
                msg.orientation.x,msg.orientation.y,msg.orientation.z,msg.orientation.w=map(float,q)
                msg.angular_velocity.x,msg.angular_velocity.y,msg.angular_velocity.z=map(float,node.dual.bias[side])
                node._imu(msg,history)
            if k % 4:
                continue
            fb = TimedJointFeedback()
            fb.uart_cycle_sequence = k//4+1
            fb.source = fb.SOURCE_MOCK
            fb.snapshot_start_monotonic_ns = now[0]-2_000_000
            fb.snapshot_end_monotonic_ns = now[0]
            fb.per_axis_rx_done_monotonic_ns = [now[0]-1_000_000]*6
            fb.raw_steps = [1000]*6
            fb.positions_meters = [.05]*6
            fb.force_valid = [True]*6
            fb.force_mode_confirmed = fb.force_hold_valid = True
            fb.force_hold_reference_monotonic_ns = 9_000_000_000
            node._handle_timed_feedback(fb)
            node._control_cycle()
            if k == 36:
                info = node.stabilization_diagnostics["attitude_feedback"]
                assert info["used"] == "dual_gyro"
                before = list(node.stabilization_diagnostics["joint_target_m"])
        assert not node.fault_latched, node.fault_reason
        info = node.stabilization_diagnostics["attitude_feedback"]
        assert info["used"] == "pid" and info["fallback"] == "invalid_imu_measurement_or_stamp"
        assert not np.allclose(node.stabilization_diagnostics["joint_target_m"], before)
        assert node.axial_cmd_pub.topic_name.endswith("dry_run")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def test_feedforward_base_aligned_to_now_in_dual_gyro_mode():
    e, now = warm()
    t_now = now + 5_000_000
    pose = np.r_[e.anchor["p"], Rotation.from_matrix(e.anchor["R"]).as_euler("xyz")]
    klass = StabilizationConfig()
    pid_a = FeedbackPID(klass, clock=lambda: t_now, estimator=None, mode="pid")
    pid_b = FeedbackPID(klass, clock=lambda: t_now, estimator=e, mode="pid_dual_gyro")
    pid_a.capture(pose, Q, Q, now - 40_000_000)
    pid_b.capture(pose, Q, Q, now - 40_000_000)

    # Simulate Base IMU rotating +4 deg in world at `t_now`, while Fixed-Lag `base_q`
    # from 40ms ago is still identity `Q`.
    turn = Rotation.from_euler("x", 4.0, degrees=True).as_matrix()
    c_b = e.mount["B"]
    q_b_now = Rotation.from_matrix(c_b.T @ turn @ c_b).as_quat()
    e.imu("B", t_now, t_now, t_now, e.bias["B"], q_b_now)
    e.imu("P", t_now, t_now, t_now, e.bias["P"], None)

    _, diag_a = pid_a.target_pose(pose, Q, Q, ZERO, ZERO, sample_ns=now - 20_000_000)
    _, diag_b = pid_b.target_pose(pose, Q, Q, ZERO, ZERO, sample_ns=now - 20_000_000)

    assert not diag_a["attitude_feedback"]["feedforward_aligned_now"]
    assert diag_b["attitude_feedback"]["feedforward_aligned_now"]
    # Mode A feedforward sees stale 0 deg base; Mode B feedforward sees current +4 deg base
    np.testing.assert_allclose(diag_a["base_rel_rpy_deg"], [0.0, 0.0, 0.0], atol=1e-6)
    assert abs(diag_b["base_rel_rpy_deg"][0] - 4.0) < 0.05
    # Verify fallback preserves monotonic sample_ns and reverts feedforward_aligned_now
    e.invalidate("simulated_drop")
    _, diag_fb = pid_b.target_pose(pose, Q, Q, ZERO, ZERO, sample_ns=t_now)
    assert diag_fb["attitude_feedback"]["fallback"] == "simulated_drop"
    assert not diag_fb["attitude_feedback"]["feedforward_aligned_now"]
