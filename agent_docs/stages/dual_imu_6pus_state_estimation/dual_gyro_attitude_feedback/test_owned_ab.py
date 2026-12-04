import json
import time

import numpy as np
import pytest
import rclpy
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import Imu

from feedback import FeedbackPID
from owned_ab import OwnedNode, PROFILE, controller_parameters, run
from pus6_force_control.active_stabilization import StabilizationConfig


@pytest.mark.parametrize("mode, used", [("A","pid"),("B","dual_gyro")])
def test_owned_force_session_full_mock(tmp_path, mode, used):
    rclpy.init(args=["--ros-args","--params-file",str(PROFILE)])
    node = OwnedNode(parameter_overrides=controller_parameters(mode,False))
    deadline = time.monotonic()+4
    result_path = tmp_path/mode

    def spin():
        for side, history in (("B",node.base_imu),("P",node.platform_imu)):
            imu=Imu()
            imu.header.stamp = node.get_clock().now().to_msg()
            imu.orientation.w=1.
            if node.dual is not None:
                imu.angular_velocity.x,imu.angular_velocity.y,imu.angular_velocity.z=map(float,node.dual.bias[side])
            node._imu(imu,history)

    try:
        result = run(node,str(PROFILE),result_path,mode=mode,seconds=.22,physical=False,
                     operator_stop=lambda:time.monotonic()>deadline,spin=spin,stimulus="roll")
        assert result["outcome"]=="completed", result
        assert result["terminal"]["position_hold_confirmed"]
        assert not result["physical_stop_confirmed"]
        assert result["hardware_write_count"]==0
        assert result["recorder"]["error"] is None
        cfg = json.loads((result_path / "configuration.json").read_text())
        assert cfg["experiment"]["mode"] == mode
        assert cfg["experiment"]["stimulus"] == "roll"
        assert "git_commit" in cfg["software"]
        assert "calibration" in cfg["dual_gyro"] and "geometry" in cfg["dual_gyro"]
        for stream in ("base_imu.jsonl", "platform_imu.jsonl", "joint_feedback.jsonl", "pid_cycles.jsonl", "owner_cycles.jsonl"):
            assert (result_path / stream).is_file()
        rows=[json.loads(line) for line in (result_path/"owner_cycles.jsonl").read_text().splitlines()]
        applied = [r for r in rows if r["accepted_pid"] and
                   r["accepted_pid"]["diagnostics"].get("attitude_feedback",{}).get("used")==used]
        assert len(applied)>=5
        for row in applied:
            pkt, command = row["packet"],row["accepted_pid"]
            assert pkt["feedback_source"]==1
            assert pkt["command_seq"]==command["command_seq"]
            assert pkt["command_publish_ns"]==command["publish_ns"]
            assert len(pkt["dispatched_forces_g"])==6 and pkt["feedback_complete"]
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


class Estimate:
    def __init__(self):
        self.angle = 4.
        self.valid = True

    def estimate(self, now, reference):
        return (dict(valid=True, r_wp=Rotation.from_euler("x",self.angle,degrees=True).as_matrix().tolist())
                if self.valid else dict(valid=False,reason="gyro_missing"))


def test_feedback_choice_and_bumpless_fallback():
    start=10**9
    pose=[0,0,.132,0,0,0]
    q=[0.,0.,0.,1.]
    g=[0.]*3
    e=Estimate()
    pid=FeedbackPID(StabilizationConfig(),clock=lambda:start,estimator=e,mode="pid_dual_gyro")
    pid.capture(pose,q,q,start)
    _, d=pid.target_pose(pose,q,q,g,g,sample_ns=start+20_000_000)
    np.testing.assert_allclose(d["attitude_feedback"]["used_r_wp"],np.eye(3),atol=1e-12)
    e.angle=6.
    _, d=pid.target_pose(pose,q,q,g,g,sample_ns=start+40_000_000)
    assert d["attitude_feedback"]["used"]=="dual_gyro"
    before=Rotation.from_matrix(d["attitude_feedback"]["used_r_wp"])
    assert before.magnitude() > np.deg2rad(.5)
    e.valid=False
    for i in range(3,10):
        _, d=pid.target_pose(pose,q,q,g,g,sample_ns=start+i*20_000_000)
        info=d["attitude_feedback"]
        after=Rotation.from_matrix(info["used_r_wp"])
        assert (after*before.inv()).magnitude()<=np.deg2rad(.5)+1e-12
        assert info["fallback"]=="gyro_missing"
        before=after
        e.valid=True  # recovery must not hot-switch back into B
    assert info["used"]=="pid"
    np.testing.assert_allclose(before.as_matrix(),np.eye(3),atol=1e-12)


def test_cannot_start_b_without_valid_estimate():
    e=Estimate()
    e.valid=False
    pid=FeedbackPID(StabilizationConfig(),clock=lambda:10**9,estimator=e,mode="pid_dual_gyro")
    with pytest.raises(ValueError,match="gyro_missing"):
        pid.capture([0,0,.132,0,0,0],[0,0,0,1],[0,0,0,1],10**9)
