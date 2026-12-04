"""Deterministic ROS-only sources, including partial IMU frames; no hardware imports."""
import argparse
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from pus6_msgs.msg import TimedJointFeedback
from .collector import TOPICS


def imu_message(index):
    msg = Imu()
    msg.orientation.w = 1.
    msg.linear_acceleration.z = 9.80665
    msg.angular_velocity.x = .001
    if index % 3 == 1:  # gyro-only
        msg.orientation.w = 0.
        msg.orientation_covariance[0] = -1.
        msg.linear_acceleration.z = 0.
        msg.linear_acceleration_covariance[0] = -1.
    elif index % 3 == 2:  # accel-only
        msg.orientation.w = 0.
        msg.orientation_covariance[0] = -1.
        msg.angular_velocity.x = 0.
        msg.angular_velocity_covariance[0] = -1.
    return msg


def motor_message(index):
    msg = TimedJointFeedback()
    now = time.monotonic_ns()
    msg.snapshot_start_monotonic_ns = now-600_000
    msg.snapshot_end_monotonic_ns = now
    msg.per_axis_rx_done_monotonic_ns = [now-(5-i)*100_000 for i in range(6)]
    msg.raw_steps = [1000+i for i in range(6)]
    # Deliberately model legacy raw-extension meters; collector must not trust this as q.
    msg.positions_meters = [s*.000025 for s in msg.raw_steps]
    msg.currents_ma = [10+i for i in range(6)]
    msg.forces_g_raw = [-10, 0, 10, 20, 30, 40]
    msg.temperatures_c = [25]*6
    msg.fault_codes = [0]*6
    msg.force_adc_raw = [2048]*6
    msg.force_valid = [True]*6
    msg.source = 1
    msg.uart_cycle_sequence = index
    return msg


def main(args=None):
    parser = argparse.ArgumentParser()
    parser.add_argument('--duration', type=float, default=15.)
    options, ros_args = parser.parse_known_args(args)
    rclpy.init(args=ros_args)
    node = Node('state_estimation_mock_sources')
    publishers = {s: node.create_publisher(TimedJointFeedback if s == 'joint_feedback' else Imu,
                                         t, qos_profile_sensor_data) for s, t in TOPICS.items()}
    index = 0
    def publish():
        nonlocal index
        for stream, pub in publishers.items():
            msg = motor_message(index) if stream == 'joint_feedback' else imu_message(index)
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.header.frame_id = 'pus6_base' if stream == 'joint_feedback' else stream+'_link'
            pub.publish(msg)
        index += 1
    node.create_timer(.01, publish)
    try:
        end = time.monotonic()+options.duration
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0
