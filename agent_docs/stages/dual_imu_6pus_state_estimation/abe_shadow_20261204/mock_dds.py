"""Publish simulated sensor packets and observe the installed Shadow over DDS."""
from argparse import ArgumentParser
import json
from pathlib import Path
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import String
from pus6_msgs.msg import TimedJointFeedback

from evaluate_velocity import MotionCase, acquisition
from scenarios import EPOCH, calibration
from pus6_abe_shadow.record import write_json

TOPICS=dict(base='/pus6/imu_base/data',platform='/pus6/imu_platform/data',
            joint='/pus6/joint_feedback/timed')
OUTPUT='/pus6/abe_shadow/state'


def set_stamp(msg,ns):
    msg.header.stamp.sec,msg.header.stamp.nanosec=divmod(ns,1_000_000_000)


def set_xyz(value,coords):
    value.x,value.y,value.z=map(float,coords)


def imu_msg(row,node,host_source):
    m=Imu()
    set_stamp(m,node.get_clock().now().nanoseconds-(time.monotonic_ns()-host_source))
    m.orientation.x,m.orientation.y,m.orientation.z,m.orientation.w=map(float,row['orientation_xyzw'])
    set_xyz(m.angular_velocity,row['gyro_rad_s'])
    set_xyz(m.linear_acceleration,row['acceleration_m_s2'])
    for key in ('orientation','angular_velocity','linear_acceleration'):
        setattr(m,key+'_covariance',[0.]*9)
    return m


def joint_msg(row,epoch,source):
    m=TimedJointFeedback()
    m.source=source
    m.uart_cycle_sequence=row['uart_cycle_sequence']
    m.raw_steps=[int(q) for q in row['actual_positions_steps']]
    m.positions_meters=[.05+(q-1000)*.000025 for q in m.raw_steps]
    m.per_axis_rx_done_monotonic_ns=[epoch+int(x)-EPOCH for x in row['per_axis_rx_done_monotonic_ns']]
    m.snapshot_end_monotonic_ns=int(max(m.per_axis_rx_done_monotonic_ns))
    m.snapshot_start_monotonic_ns=int(min(m.per_axis_rx_done_monotonic_ns))
    return m


def run(out,duration):
    cal,_=calibration()
    case=MotionCase(34109,'reverse',1.35,1.4,play=1.15,scan_ms=5.7)
    raw,joints,*_=acquisition(case,cal)
    events=[(i['receipt_ns'],i['sensor'],i) for i in raw]
    events += [(j['now_ns'],'joint',j) for j in joints]
    events.sort(key=lambda x:x[0])
    rclpy.init(args=[])
    node=Node('abe_mock_sensor_io',enable_rosout=False,start_parameter_services=False)
    publishers={key:node.create_publisher(TimedJointFeedback if key=='joint' else Imu,topic,qos_profile_sensor_data)
                for key,topic in TOPICS.items()}
    seen=[]
    node.create_subscription(String,OUTPUT,lambda msg:seen.append(json.loads(msg.data)),qos_profile_sensor_data)
    deadline=time.monotonic()+8.
    while (not all(p.get_subscription_count() for p in publishers.values()) or
           ('pus6_abe_shadow','/') not in node.get_node_names_and_namespaces()):
        if time.monotonic()>deadline:
            raise RuntimeError('No Shadow subscriptions discovered')
        rclpy.spin_once(node,timeout_sec=.05)
    subscriptions=node.get_subscriber_names_and_types_by_node('pus6_abe_shadow','/')
    outputs=node.get_publisher_names_and_types_by_node('pus6_abe_shadow','/')
    assert set(TOPICS.values()).issubset({n for n,_ in subscriptions})
    assert {n for n,_ in outputs}.issubset({OUTPUT,'/parameter_events'}) and OUTPUT in {n for n,_ in outputs}
    epoch=time.monotonic_ns()
    sent={k:0 for k in publishers}
    wrong_sent=False
    for when,kind,row in events:
        if (when-EPOCH)*1e-9>duration:
            break
        target=epoch+when-EPOCH
        while (pending:=(target-time.monotonic_ns())*1e-9)>0:
            rclpy.spin_once(node,timeout_sec=max(0.,min(.002,pending)))
        if kind=='joint':
            msg=joint_msg(row,epoch,TimedJointFeedback.SOURCE_MOCK)
            if not wrong_sent and when-EPOCH>1_000_000_000:
                publishers[kind].publish(joint_msg(row,epoch,TimedJointFeedback.SOURCE_UNKNOWN))
                wrong_sent=True
        else:
            msg=imu_msg(row,node,epoch+row['header_ns']-EPOCH)
        publishers[kind].publish(msg)
        sent[kind]+=1
        rclpy.spin_once(node,timeout_sec=0.)
    end=time.monotonic()+.24
    while time.monotonic()<end:
        rclpy.spin_once(node,timeout_sec=.015)
    subset=[r for r in seen if epoch<=r['query_ns']<=epoch+duration*1e9]
    valid=[r for r in subset if r['common_valid']]
    assert valid and len(valid)>len(subset)*.8
    assert all(r['branches'][name]['consume_ns']==r['query_ns'] for r in valid for name in ('A','B','E'))
    assert all(len({r['branches'][m]['anchor_cycle'] for m in ('A','B','E')})==1 for r in valid)
    assert any(r['counts'].get('joint_wrong_source',0) for r in subset)
    write_json(out,dict(published=sent,queries=len(subset),common=len(valid),
        anchor_and_query_keys_match=True,wrong_source_rejected=True,
        state_age_p95_ms={k:np.percentile([r['branches'][k]['state_age_ns']*1e-6 for r in valid],95)
                          for k in ('A','B','E')},
        observed_hz=(len(subset)-1)/(subset[-1]['query_ns']-subset[0]['query_ns'])*1e9,
        shadow_publishers=outputs,shadow_subscribers=subscriptions,hardware_write_count=0))
    node.destroy_node()
    rclpy.shutdown()


if __name__=='__main__':
    cli=ArgumentParser(description=__doc__)
    cli.add_argument('--out',required=True,type=Path)
    cli.add_argument('--duration',type=float,default=12.)
    args=cli.parse_args()
    run(args.out,args.duration)
