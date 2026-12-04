"""Send archived batches through the unchanged J14 feedback bridge on local DDS.

This test owns a local socket pair and ROS publishers, with no UART child.
"""
from argparse import ArgumentParser
import json
from pathlib import Path
import socket
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import String
from pus6_msgs.msg import TimedJointFeedback
from pus6_motor_driver.j14_feedback_bridge import Pus6FeedbackBridgeNode

from pus6_abe_shadow.record import rows, write_json

TIMED = '/pus6/joint_feedback/timed'
OUTPUT = '/pus6/abe_shadow/state'
TOPIC = dict(base='/pus6/imu_base/data',platform='/pus6/imu_platform/data')


def spin_until(node, predicate, seconds):
    limit=time.monotonic()+seconds
    while not predicate():
        if time.monotonic()>=limit:
            raise RuntimeError('DDS discovery or observation timed out')
        rclpy.spin_once(node,timeout_sec=.025)


def rebase_imu(row,node,shift):
    m=Imu()
    original_src=row['receipt_ns']-(row['receiver_ros_ns']-row['header_ns'])
    stamp=node.get_clock().now().nanoseconds-(time.monotonic_ns()-(original_src+shift))
    m.header.stamp.sec,m.header.stamp.nanosec=divmod(stamp,1_000_000_000)
    m.orientation.x,m.orientation.y,m.orientation.z,m.orientation.w=map(float,row['orientation_xyzw'])
    m.angular_velocity.x,m.angular_velocity.y,m.angular_velocity.z=map(float,row['gyro_rad_s'])
    m.linear_acceleration.x,m.linear_acceleration.y,m.linear_acceleration.z=map(float,row['acceleration_m_s2'])
    for name in ('orientation','angular_velocity','linear_acceleration'):
        spec=row[name+'_covariance']
        setattr(m,name+'_covariance',[float(spec[0])]+[0.]*8)
    return m


def packet(row,shift,epoch):
    when=row['ns']+shift
    zeros=[0]*6
    return dict(type='feedback',epoch=epoch,cycle_seq=row['uart_cycle_sequence'],
        positions=row['actual_positions_steps'],currents=row['currents_ma'],faults=row['fault_codes'],
        rx_ns=[x+shift for x in row['feedback_rx_ns']],targets=row['actual_positions_steps'],
        tx_start_ns=zeros,tx_end_ns=zeros,cycle_start_ns=when,cycle_end_ns=when,
        control_mode=3,feedback_source=TimedJointFeedback.SOURCE_MOCK,
        forces_g_raw=row['force_2c_g'],force_adc_raw=row['force_adc_raw'],force_valid=row['force_valid'],
        temperatures_c=zeros)


def send_recording(original,out,duration):
    raw=list(rows(original/'raw_imu.jsonl'))
    tracking=list(rows(original/'tracking.jsonl'))
    start=next(r['ns'] for r in tracking if r['phase']=='stabilize')+10_000_000_000
    stop=start+round(duration*1e9)
    chosen=[row for row in tracking if start<=row['ns']<stop]
    events=[(r['ns'],'joint',r) for r in chosen]
    events += [(r['receipt_ns'],r['sensor'],r) for r in raw if start<=r['receipt_ns']<stop]
    events.sort(key=lambda x:x[0])

    rclpy.init(args=[])
    probe=Node('abe_force_replay_probe',enable_rosout=False,start_parameter_services=False)
    seen=[]
    # Keep the diagnostic subscription alive even before sensor events.
    output=probe.create_subscription(String,OUTPUT,lambda msg:seen.append(json.loads(msg.data)),qos_profile_sensor_data)
    pub={key:probe.create_publisher(Imu,topic,qos_profile_sensor_data) for key,topic in TOPIC.items()}
    wrong=probe.create_publisher(TimedJointFeedback,TIMED,qos_profile_sensor_data)
    spin_until(probe,lambda:wrong.get_subscription_count()>=1 and output.get_publisher_count()>=1,7)
    bogus=TimedJointFeedback()
    bogus.source=bogus.SOURCE_MOCK
    wrong.publish(bogus)
    spin_until(probe,lambda:any(r['counts'].get('joint_unverified_force_publisher',0)>0 for r in seen),4)
    probe.destroy_publisher(wrong)
    spin_until(probe,lambda:not probe.get_publishers_info_by_topic(TIMED),4)

    a,b=socket.socketpair(type=socket.SOCK_SEQPACKET)
    config=dict(production=True,epoch=123,telemetry_capacity_cycles=len(chosen)+16,
                telemetry_mode='qualification',output_dir=str(out/'bridge'))
    bridge=Pus6FeedbackBridgeNode(a,config)
    spin_until(probe,lambda:bridge.timed_feedback_pub.get_subscription_count()>=1 and
        all(p.get_subscription_count()>=1 for p in pub.values()),6)
    spin_until(probe,lambda:any(x.node_name=='pus6_feedback_bridge_node'
        for x in probe.get_publishers_info_by_topic(TIMED)),6)
    epoch=time.monotonic_ns()
    shift=epoch-start
    sent=[]
    for when,kind,row in events:
        target=when+shift
        while (remaining:=(target-time.monotonic_ns())*1e-9)>0:
            rclpy.spin_once(probe,timeout_sec=min(.002,remaining))
        if kind=='joint':
            payload=packet(row,shift,123)
            stamp=time.monotonic_ns()
            bridge._process_feedback_packet(payload,stamp,time.thread_time_ns(),time.process_time_ns())
            sent.append(dict(seq=payload['cycle_seq'],rx_ns=payload['rx_ns'],published_call_ns=stamp,
                             raw_steps=payload['positions'],fault_codes=payload['faults'],
                             force_valid=payload['force_valid']))
        else:
            pub[kind].publish(rebase_imu(row,probe,shift))
        rclpy.spin_once(probe,timeout_sec=0)
    bridge.transport_fault_pub.publish(String(data='intentionally injected end-of-replay fault'))
    spin_until(probe,lambda:any(r['counts'].get('feedback_fault',0)>0 for r in seen),4)
    probe_states=[r for r in seen if epoch<=r['query_ns']<epoch+round(duration*1e9)]
    shared=[r for r in probe_states if r['common_valid']]
    assert len(shared) > .85*len(probe_states)
    seq_index={r['seq']:r for r in sent}
    for s in shared:
        matching={v['anchor_cycle'] for v in s['branches'].values()}
        assert len(matching)==1 and next(iter(matching)) in seq_index
        for v in s['branches'].values():
            assert v['consume_ns']==s['query_ns']
            assert v['encoder_rx_ns']==seq_index[v['anchor_cycle']]['rx_ns']
    assert any(not r['common_valid'] and r['branches']['A']['reason']=='force_transport_fault'
               for r in seen)
    write_json(out/'dds_probe.json',dict(hardware_write_count=0, source='historical input replay via original bridge with mock DDS source flag',
        source_archive=str(original),duration_s=duration, rebasing_shift_ns=shift, sent=sent,
        observed=len(probe_states),common=len(shared),distinct_anchors=len({r['branches']['A']['anchor_cycle'] for r in shared}),
        unknown_publisher_rejected=True,force_transport_fault_propagated=True))
    bridge.stop()
    bridge._flush_diagnostics()
    bridge.destroy_node()
    a.close(); b.close()
    probe.destroy_node()
    rclpy.shutdown()


if __name__=='__main__':
    cli=ArgumentParser(description=__doc__)
    cli.add_argument('--archive',required=True,type=Path)
    cli.add_argument('--out',required=True,type=Path)
    cli.add_argument('--duration',type=float,default=12.)
    args=cli.parse_args()
    args.out.mkdir(parents=True,exist_ok=False)
    send_recording(args.archive,args.out,args.duration)
