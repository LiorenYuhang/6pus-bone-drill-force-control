"""ROS 2 subscription-only sensor integration with a diagnostic Shadow topic."""
from argparse import ArgumentParser
from pathlib import Path
import json
import os
import sys
import time

for key in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS'):
    os.environ[key]='1'

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import Imu
from std_msgs.msg import String
from pus6_msgs.msg import TimedJointFeedback
import yaml

from .core import CALIBRATION, KINEMATIC_MODEL, STATE_ORDER, Shadow, load_frozen_models
from .feedback_input import ForceFeedbackInput, TRANSPORT_FAULT, ros_stamp_ns, unpack_feedback
from .record import Recording, encode, write_json

DEFAULT_BASE='/pus6/imu_base/data'
DEFAULT_PLATFORM='/pus6/imu_platform/data'
DEFAULT_FEEDBACK='/pus6/joint_feedback/timed'
OUTPUT='/pus6/abe_shadow/state'


def unpack_imu(msg, side, receipt_ns, clock_ns):
    return dict(sensor=side,receipt_ns=receipt_ns,receiver_ros_ns=clock_ns,
        header_ns=ros_stamp_ns(msg.header.stamp), frame_id=msg.header.frame_id,
        orientation_xyzw=[msg.orientation.x,msg.orientation.y,msg.orientation.z,msg.orientation.w],
        gyro_rad_s=[msg.angular_velocity.x,msg.angular_velocity.y,msg.angular_velocity.z],
        acceleration_m_s2=[msg.linear_acceleration.x,msg.linear_acceleration.y,msg.linear_acceleration.z],
        orientation_covariance=list(msg.orientation_covariance),
        angular_velocity_covariance=list(msg.angular_velocity_covariance),
        linear_acceleration_covariance=list(msg.linear_acceleration_covariance))


class ShadowNode(Node):
    def __init__(self,args,cal,geo,recording):
        super().__init__('pus6_abe_shadow',enable_rosout=False,start_parameter_services=False)
        self.shadow=Shadow(cal,geo)
        self.recording=recording
        self.source=TimedJointFeedback.SOURCE_MOCK if args.source=='mock' else TimedJointFeedback.SOURCE_HARDWARE
        self.force_input = ForceFeedbackInput() if args.feedback_profile == 'force' else None
        self.queries=0
        self.valid_queries=0
        self.valid_by_method={name:0 for name in self.shadow.models}
        self.create_subscription(Imu,args.base_topic,lambda msg:self.on_imu('base',msg),qos_profile_sensor_data)
        self.create_subscription(Imu,args.platform_topic,lambda msg:self.on_imu('platform',msg),qos_profile_sensor_data)
        self.encoder_sub=self.create_subscription(
            TimedJointFeedback,args.encoder_topic,self.on_joint,qos_profile_sensor_data)
        if self.force_input is not None:
            self.fault_sub=self.create_subscription(String,TRANSPORT_FAULT,self.on_force_fault,10)
        qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)
        self.output=self.create_publisher(String,OUTPUT,qos)
        self.steady_clock=Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(1/args.rate,self.tick,clock=self.steady_clock)

    def event(self,kind,row):
        self.shadow.event(kind,row)
        self.recording.event(kind,row)

    def on_imu(self,side,msg):
        self.shadow.counts[f'imu_{side}_received']+=1
        self.event('imu',unpack_imu(msg,side,time.monotonic_ns(),self.get_clock().now().nanoseconds))

    def on_joint(self,msg):
        now=time.monotonic_ns()
        self.shadow.counts['joint_dds_received']+=1
        if msg.source!=self.source:
            self.shadow.counts['joint_wrong_source']+=1
            return
        if self.force_input is not None:
            publishers=self.get_publishers_info_by_topic(self.encoder_sub.topic_name)
            reason=self.force_input.accept(publishers)
            if reason:
                self.shadow.counts[reason]+=1
                if self.shadow.last_joint_accepted is not None and reason in (
                        'joint_force_publisher_changed','joint_unverified_force_publisher'):
                    self.event('feedback_fault',dict(receipt_ns=now,reason=reason))
                return
            self.force_input.count_cycle(msg.uart_cycle_sequence,self.shadow.counts)
        row=unpack_feedback(msg,now,self.get_clock().now().nanoseconds)
        if self.force_input is not None:
            row['force_bridge_namespace'],row['force_bridge_gid']=self.force_input.endpoint
        self.event('joint',row)

    def on_force_fault(self,msg):
        now=time.monotonic_ns()
        publishers=self.get_publishers_info_by_topic(self.fault_sub.topic_name)
        endpoint=self.force_input.bridge_endpoint(publishers,'std_msgs/msg/String')
        if endpoint is None:
            self.shadow.counts['unverified_force_transport_fault']+=1
            return
        if self.force_input.endpoint is not None and endpoint.node_namespace!=self.force_input.endpoint[0]:
            self.shadow.counts['unverified_force_transport_fault']+=1
            return
        self.force_input.fault=msg.data
        self.event('feedback_fault',dict(receipt_ns=now,reason='force_transport_fault',detail=msg.data))

    def tick(self):
        state=self.shadow.snapshot(time.monotonic_ns(),record_covariance=True)
        self.queries+=1
        self.valid_queries+=state['common_valid']
        for name,branch in state['branches'].items():
            self.valid_by_method[name]+=branch['valid']
        self.recording.state(state)
        # Full covariance is retained in the recording. A single diagnostic
        # message carries all three branches at the same query timestamp.
        for branch in state['branches'].values():
            branch.pop('state_covariance',None)
        self.output.publish(String(data=encode(state)))


def main():
    cli=ArgumentParser(description=__doc__)
    cli.add_argument('--repo-root',required=True,type=Path)
    cli.add_argument('--out',required=True,type=Path)
    cli.add_argument('--source',choices=('hardware','mock'),default='hardware')
    cli.add_argument('--feedback-profile',choices=('force','legacy'),default='force',
                     help='Require the existing Force feedback bridge (default), or use the legacy diagnostic input.')
    cli.add_argument('--duration',type=float,default=0.,help='Run time in seconds. Zero runs until interrupted.')
    cli.add_argument('--rate',type=float,default=50.)
    cli.add_argument('--base-topic',default=DEFAULT_BASE)
    cli.add_argument('--platform-topic',default=DEFAULT_PLATFORM)
    cli.add_argument('--encoder-topic',default=DEFAULT_FEEDBACK)
    args=cli.parse_args(remove_ros_args()[1:])
    if args.duration<0 or args.rate<=0:
        cli.error('duration must be nonnegative and rate must be positive')
    root=load_frozen_models(args.repo_root)
    cal=json.loads((root/CALIBRATION).read_text())
    geo=yaml.safe_load((root/KINEMATIC_MODEL).read_text())
    recording=Recording(args.out,dict(source=args.source,query_hz=args.rate,feedback_profile=args.feedback_profile,
        topics=dict(base=args.base_topic,platform=args.platform_topic,encoder=args.encoder_topic,output=OUTPUT),
        calibration=cal,geometry=geo,state_order=STATE_ORDER,hardware_write_count=0))
    rclpy.init()
    node=ShadowNode(args,cal,geo,recording)
    executor=SingleThreadedExecutor()
    executor.add_node(node)
    duration=f'{args.duration:g} s' if args.duration else 'until interrupted'
    print(f'Shadow started on ROS domain {node.context.get_domain_id()} '
          f'({args.source}/{args.feedback_profile}), duration {duration}, recording to {args.out}',
          file=sys.stderr,flush=True)
    start=time.monotonic()
    stop_reason='error'
    exit_code=1
    try:
        while rclpy.ok() and (not args.duration or time.monotonic()-start<args.duration):
            executor.spin_once(timeout_sec=.05)
    except (KeyboardInterrupt,ExternalShutdownException):
        stop_reason='interrupted'
        exit_code=int(node.force_input is not None)
    else:
        if not rclpy.ok():
            stop_reason='interrupted'
            exit_code=int(node.force_input is not None)
        elif node.force_input is not None and not node.valid_queries:
            stop_reason='no_common_valid_samples'
        else:
            stop_reason='duration_elapsed'
            exit_code=0
    finally:
        elapsed=time.monotonic()-start
        counts=node.shadow.counts
        recording.close()
        write_json(args.out/'health.json',dict(wall_time_s=elapsed,stop_reason=stop_reason,exit_code=exit_code,
            queries=node.queries,common_valid=node.valid_queries,valid_by_method=node.valid_by_method,
            hardware_write_count=0,counts=dict(counts),
            force_bridge_endpoint=None if node.force_input is None else node.force_input.endpoint,
            force_transport_fault=None if node.force_input is None else node.force_input.fault))
        print(f'Shadow stopped after {elapsed:.3f} s ({stop_reason}, exit {exit_code}): '
              f'Base IMU={counts["imu_base_received"]}, Platform IMU={counts["imu_platform_received"]}, '
              f'joint feedback={counts["joint"]}/{counts["joint_dds_received"]} accepted/received, '
              f'A/B/E common valid={node.valid_queries}/{node.queries}',
              file=sys.stderr,flush=True)
        node.destroy_node()
        executor.shutdown()
        if rclpy.ok():
            rclpy.shutdown()
    return exit_code
