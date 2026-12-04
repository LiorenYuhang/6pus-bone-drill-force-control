"""Separate candidate entry for the existing Classical/Joint Force PID node."""

import rclpy
from rcl_interfaces.msg import ParameterDescriptor

from feedback import DualGyro, FeedbackPID, bootstrap_v2, stamp_from_ros
import json
import yaml
from pus6_force_control.active_stabilization_node import ForceActiveStabilizationNode


def make_estimator(calibration=None, geometry=None):
    if calibration is None:
        calibration = json.loads(bootstrap_v2.DEFAULT_CALIBRATION.read_text())
    if geometry is None:
        geometry = yaml.safe_load(bootstrap_v2.DEFAULT_GEOMETRY.read_text())
    return DualGyro(calibration, geometry)


def feed_imu(est, msg, side, now, ros_now):
    gyro = None
    quat = None
    if msg.angular_velocity_covariance[0] >= 0:
        w = msg.angular_velocity
        gyro = (w.x, w.y, w.z)
    if side == "B" and msg.orientation_covariance[0] >= 0:
        q = msg.orientation
        quat = (q.x, q.y, q.z, q.w)
    if gyro is None and quat is None:
        return
    header = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
    try:
        est.imu(side, now, header, stamp_from_ros(header, ros_now, now), gyro, quat)
    except ValueError:
        est.invalidate_imu(side,"invalid_imu_measurement_or_stamp")


class AttitudeFeedbackNode(ForceActiveStabilizationNode):
    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        self.declare_parameter("attitude_feedback", "pid", ParameterDescriptor(read_only=True))
        mode = self.get_parameter("attitude_feedback").value
        if mode not in ("pid", "shadow", "pid_dual_gyro"):
            raise ValueError("Select pid, shadow or pid_dual_gyro")
        if self.execution_backend != "joint_position_force":
            raise ValueError("Candidate uses the existing joint_position_force backend")
        self.dual = None if mode == "pid" else make_estimator()
        self.stabilizer = FeedbackPID(self.stabilizer.config, clock=self.clock, estimator=self.dual, mode=mode)

    def _imu(self, msg, history):
        super()._imu(msg, history)
        if self.dual is not None:
            now = self.clock()
            feed_imu(self.dual, msg, "B" if history is self.base_imu else "P",
                     now, self.get_clock().now().nanoseconds)

    def _handle_timed_feedback(self, msg):
        prev = self.last_cycle_seq
        super()._handle_timed_feedback(msg)
        if self.dual is None:
            return
        if self.last_cycle_seq != prev and not self.fault_latched:
            self.dual.joint(self.clock(), msg.uart_cycle_sequence, msg.raw_steps,
                            msg.per_axis_rx_done_monotonic_ns, msg.fault_codes)
        elif self.fault_latched:
            self.dual.invalidate("native_feedback_fault")



class CandidateNode(AttitudeFeedbackNode):
    """Keep the original standalone process available for offline dry-run."""
    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        if not self.dry_run or self.enabled or self.hardware_write_enabled:
            raise ValueError("Standalone candidate requires dry_run and explicit enable; use the owned A/B runner for hardware.")


def main():
    rclpy.init()
    node = None
    try:
        node = CandidateNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
