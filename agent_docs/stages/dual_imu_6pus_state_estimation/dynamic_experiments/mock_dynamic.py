"""Isolated DDS software verification; never starts hardware or publishes commands."""
import argparse,json,sys,time
from pathlib import Path
HERE=Path(__file__).resolve().parent;ROOT=HERE.parents[3]
sys.path.insert(0,str(ROOT/'bone_ws/src/pus6_state_estimation'))
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from pus6_msgs.msg import TimedJointFeedback
from pus6_state_estimation.mock_sources import imu_message,motor_message
from pus6_state_estimation.collector import TOPICS

def main():
    p=argparse.ArgumentParser();p.add_argument('--tracking-path',required=True);p.add_argument('--seconds',type=float,default=8);p.add_argument('--feedback-hz',type=float,default=50);a=p.parse_args();rclpy.init();node=Node('dynamic_mock_sources');pub={s:node.create_publisher(TimedJointFeedback if s=='joint_feedback' else Imu,t,qos_profile_sensor_data) for s,t in TOPICS.items()};counts={s:0 for s in TOPICS};path=Path(a.tracking_path);path.parent.mkdir(parents=True,exist_ok=True)
    with path.open('x') as log:
        def imu():
            for s in ('base_imu','platform_imu'):
                msg=imu_message(counts[s]);msg.header.stamp=node.get_clock().now().to_msg();pub[s].publish(msg);counts[s]+=1
        def motor():
            i=counts['joint_feedback'];msg=motor_message(i);msg.header.stamp=node.get_clock().now().to_msg();pub['joint_feedback'].publish(msg);counts['joint_feedback']+=1
            row=dict(ns=time.monotonic_ns(),source='MOCK',target_timestamp_ns=time.monotonic_ns(),target_pose_m_rad=[0,0,.132612267962,0,0,0],actual_positions_steps=[int(x) for x in msg.raw_steps],target_positions_steps=[int(x) for x in msg.raw_steps],feedback_rx_ns=[int(x) for x in msg.per_axis_rx_done_monotonic_ns],uart_cycle_sequence=i,cycle_ms=.1)
            log.write(json.dumps(row)+'\n');log.flush()
        node.create_timer(.005,imu);node.create_timer(1/a.feedback_hz,motor);end=time.monotonic()+a.seconds
        try:
            while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.005)
        finally:node.destroy_node();rclpy.shutdown()
    print(counts)
if __name__=='__main__':main()
