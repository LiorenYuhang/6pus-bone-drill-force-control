"""Isolated mock ROS2 acceptance: source -> actual node -> independent subscriber."""
import argparse
import json
import os
from pathlib import Path
import secrets
import signal
import subprocess
import sys
import time

sys.dont_write_bytecode = True
HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]
POLICY = json.loads((HERE/'fixtures/contract.json').read_text())['ros2']
IMU_TOPICS = ('/pus6/imu_base/data', '/pus6/imu_platform/data')
JOINT = '/pus6/joint_feedback/timed'
OUTPUT = ('/pus6/ccsv_online/relative_state', '/pus6/ccsv_online_v2/relative_state')


def append(handle, row):
    handle.write(json.dumps(row, allow_nan=False, separators=(',', ':'))+'\n')


def topic(token, stem):
    return f'/ccsv_accept_{token}/{stem}'


def node_worker(args):
    import rclpy
    version = args.version
    stage = 'ccsv_online' if version == 1 else 'ccsv_online_v2'
    sys.path.insert(0, str(HERE.parent/stage))
    # Insert test remaps at ROS initialization. Run the exact production main/callbacks.
    if version == 1:
        from ccsv_online_ros2_node import main
    else:
        from ccsv_online_ros2_node_v2 import main
    mappings = (*zip(IMU_TOPICS, ('base','platform')), (JOINT,'joint'), (OUTPUT[version-1],'state'))
    original_init = rclpy.init
    def scoped_init(*pos, **kw):
        rosargs = ['--ros-args']
        for src,dst in mappings:
            rosargs += ['-r',f'{src}:={topic(args.token,dst)}']
        return original_init(*pos,args=rosargs,**kw)
    rclpy.init = scoped_init
    sys.argv = [sys.argv[0], '--out', str(args.out/'node')]
    return main()


def sink_worker(args):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import String
    rclpy.init(args=[])
    node = rclpy.create_node(f'ccsv_accept_sink_{args.token}')
    with (args.out/'received.jsonl').open('x', buffering=1) as f:
        def receive(msg):
            at=time.monotonic_ns()
            try:
                def stop_constant(x):
                    raise ValueError(f'nonfinite JSON: {x}')
                packet=json.loads(msg.data,parse_constant=stop_constant)
                for key in ('sequence','stamp_ns','anchor_ns','hardware_write_count'):
                    if type(packet.get(key)) is not int:
                        raise ValueError(f'missing or malformed {key}')
                append(f,dict(receive_ns=at,sequence=packet['sequence'],stamp_ns=packet['stamp_ns'],
                              anchor_ns=packet['anchor_ns'],mode=packet.get('mode'),
                              sensor_health=packet.get('sensor_health'),
                              encoder_stale=packet.get('encoder_stale',packet.get('encoder_age_ms',999)>150),
                              imu_stale=packet.get('imu_stale'),hardware_writes=packet['hardware_write_count'],
                              compute_ns=packet.get('compute_ns')))
            except (ValueError,TypeError,AttributeError,OverflowError) as exc:
                append(f,dict(receive_ns=at,error=str(exc)))
        node.create_subscription(String,topic(args.token,'state'),receive,qos_profile_sensor_data)
        (args.out/'sink_ready').touch()
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):
            pass
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
    return 0


def source_worker(args):
    import math
    import numpy as np
    import rclpy
    import yaml
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu
    from pus6_msgs.msg import TimedJointFeedback
    sys.path.insert(0,str(HERE.parent/'ccsv_online_v2'))
    import bootstrap_v2
    from model import Extrinsics
    from reuse import Analytical6PusKinematicsBaseline

    cal=json.loads(bootstrap_v2.DEFAULT_CALIBRATION.read_text())
    ex=Extrinsics(**{k:cal[k] for k in ('C_B_IB','C_P_IP','l_B_m','l_P_m','status')})
    g_cfg=yaml.safe_load(bootstrap_v2.DEFAULT_GEOMETRY.read_text())
    kin=Analytical6PusKinematicsBaseline().kin
    h=g_cfg['geometry']['nominal_height_m']
    step=g_cfg['actuator']['meters_per_step']
    base_g=np.array(cal['biases']['gyro_bias_B'])
    base_a=ex.C_B_IB.T@np.array([0.,0.,9.81])+cal['biases']['accel_bias_B']
    rclpy.init(args=[])
    node=rclpy.create_node(f'ccsv_accept_source_{args.token}')
    b=node.create_publisher(Imu,topic(args.token,'base'),qos_profile_sensor_data)
    p=node.create_publisher(Imu,topic(args.token,'platform'),qos_profile_sensor_data)
    j=node.create_publisher(TimedJointFeedback,topic(args.token,'joint'),qos_profile_sensor_data)
    def imu(g,a,stamp):
        msg=Imu()
        msg.header.stamp=stamp
        msg.angular_velocity.x,msg.angular_velocity.y,msg.angular_velocity.z=map(float,g)
        msg.linear_acceleration.x,msg.linear_acceleration.y,msg.linear_acceleration.z=map(float,a)
        return msg
    def wait_rx():
        start=time.monotonic()
        while time.monotonic()-start<10:
            if all(pub.get_subscription_count()==1 for pub in (b,p,j)) and \
                    node.count_subscribers(topic(args.token,'state'))==1 and \
                    node.count_publishers(topic(args.token,'state'))==1:
                return
            time.sleep(.05)
        raise RuntimeError('private ROS graph did not converge to exactly one test subscription per input')
    try:
        wait_rx()
        before=time.monotonic_ns()+250_000_000
        period=5_000_000
        measure_start=before+round(args.warmup*1e9)
        measure_end=measure_start+round(args.seconds*1e9)
        (args.out/'window.json').write_text(json.dumps(dict(start_ns=measure_start,end_ns=measure_end)))
        ticks=math.ceil((args.warmup+args.seconds+0.5)*200)
        with (args.out/'source.jsonl').open('x',buffering=1) as out:
            for k in range(ticks):
                target=before+k*period
                remaining=(target-time.monotonic_ns())*1e-9
                if remaining>0:
                    time.sleep(remaining)
                phase=k/200
                z=.0015*math.sin(2*math.pi*phase)
                yaw=.04*math.sin(math.pi*phase)
                wz=.04*math.pi*math.cos(math.pi*phase)
                aw=-.04*math.pi**2*math.sin(math.pi*phase)
                w=np.array([0.,0.,wz])
                alpha=np.array([0.,0.,aw])
                fp=np.array([0.,0.,9.81-(2*math.pi)**2*z])
                fp+=np.cross(alpha,ex.l_P_m)+np.cross(w,np.cross(w,ex.l_P_m))
                pg=ex.C_P_IP.T@w+cal['biases']['gyro_bias_P']
                pa=ex.C_P_IP.T@fp+cal['biases']['accel_bias_P']
                platform_ns=time.monotonic_ns()
                p.publish(imu(pg,pa,node.get_clock().now().to_msg()))
                base_ns=time.monotonic_ns()
                b.publish(imu(base_g,base_a,node.get_clock().now().to_msg()))
                joint_ns=None
                if k%4==0:
                    msg=TimedJointFeedback()
                    msg.header.stamp=node.get_clock().now().to_msg()
                    q=kin.inverse_kinematics(np.array([0.,0.,h+z,0.,0.,yaw]))
                    msg.raw_steps=[int(round((xi-.05)/step))+1000 for xi in q]
                    msg.uart_cycle_sequence=k//4+1
                    msg.source=TimedJointFeedback.SOURCE_MOCK
                    rx=time.monotonic_ns()
                    msg.snapshot_start_monotonic_ns=rx-2_000_000
                    msg.snapshot_end_monotonic_ns=rx
                    msg.per_axis_rx_done_monotonic_ns=[rx-1_500_000]*3+[rx-300_000]*3
                    joint_ns=time.monotonic_ns()
                    j.publish(msg)
                append(out,dict(scheduled_ns=target,base_tx_ns=base_ns,platform_tx_ns=platform_ns,
                                joint_tx_ns=joint_ns))
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


def summarize(out, version, short, children_rc):
    import numpy as np
    window=json.loads((out/'window.json').read_text())
    lo,hi=(window[k] for k in ('start_ns','end_ns'))
    duration=(hi-lo)/1e9
    source=read_rows(out/'source.jsonl')
    source_rates={name:sum(r[field] is not None and lo<=r[field]<hi for r in source)/duration
                  for name,field in (('base','base_tx_ns'),('platform','platform_tx_ns'),('joint','joint_tx_ns'))}
    rows=[r for r in read_rows(out/'received.jsonl') if lo<=r['receive_ns']<hi]
    bad=sum('error' in r or r.get('imu_stale') is not False or r.get('encoder_stale') is not False or
            r.get('hardware_writes')!=0 or not isinstance(r.get('mode'),str) for r in rows)
    valid=[r for r in rows if 'sequence' in r]
    seq=np.array([r['sequence'] for r in valid],dtype=np.int64)
    times=np.array([r['receive_ns'] for r in valid],dtype=np.int64)
    state=np.array([r['stamp_ns'] for r in valid],dtype=np.int64)
    age=(times-state)/1e6
    gaps=np.diff(times)/1e6
    diffs=np.diff(seq)
    missing=int(np.sum(np.maximum(diffs-1,0)))
    def percentile(xs,q):
        return float(np.percentile(xs,q)) if len(xs) else None
    blocks=(times-lo)//1_000_000_000
    worst=min((int(np.sum(blocks==i)) for i in range(int(duration))),default=0)
    compute=[r['compute_ns']/1e6 for r in valid if type(r.get('compute_ns')) is int and r['compute_ns']>=0]
    result=dict(source_hz=source_rates,output_received_hz=len(valid)/duration,
        receive_rows=len(rows),invalid_nominal_packets=bad,missing_sequence=missing,
        missing_sequence_fraction=missing/max(1,len(seq)+missing),
        nonmonotonic_sequence=int(np.sum(diffs<=0)),nonmonotonic_state_stamp=int(np.sum(np.diff(state)<=0)),
        negative_state_age_count=int(np.sum(age<0)),
        gap_p99_ms=percentile(gaps,99),gap_max_ms=float(max(gaps)) if len(gaps) else None,
        state_to_receive_p99_ms=percentile(age,99),lowest_full_1s_outputs=worst,
        reported_compute_p99_ms=percentile(compute,99))
    lo_hz,hi_hz=POLICY['source_hz']
    lo_joint,hi_joint=POLICY['joint_source_hz']
    out_lo,out_hi=POLICY['output_hz']
    p=result
    checks=dict(source_budget=all(lo_hz<=source_rates[name]<=hi_hz for name in ('base','platform'))
                             and lo_joint<=source_rates['joint']<=hi_joint,
       rate=out_lo<=p['output_received_hz']<=out_hi,
       nominal_validity=bad<=POLICY['max_invalid_packets_nominal'] and bool(valid),
       sequence_order=p['nonmonotonic_sequence']<=POLICY['max_nonmonotonic_sequences'] and p['nonmonotonic_state_stamp']==0,
       packet_loss=p['missing_sequence_fraction']<=POLICY['max_sequence_loss_fraction'],
       tail_gap=p['gap_p99_ms'] is not None and p['gap_p99_ms']<=POLICY['gap_p99_ms'],
       max_gap=p['gap_max_ms'] is not None and p['gap_max_ms']<=POLICY['gap_max_ms'],
       full_second=worst>=POLICY['lowest_one_second_output_count'],
       state_latency=p['state_to_receive_p99_ms'] is not None and p['state_to_receive_p99_ms']<=POLICY['state_to_receive_p99_ms'] and p['negative_state_age_count']==0,
       child_exit=all(code==0 for code in children_rc.values()))
    status='SMOKE_ONLY' if short else (
        'INVALID_SOURCE' if not checks['source_budget'] else 'PASS' if all(checks.values()) else 'FAIL')
    return dict(status=status,version=version,hardware_write_count=0,metrics=result,checks=checks,
        child_exit=children_rc)


def read_rows(path):
    with path.open() as f:
        return [json.loads(x) for x in f]


def orchestrate(args):
    token=secrets.token_hex(6)
    args.out.mkdir(parents=True,exist_ok=False)
    env=os.environ.copy()
    env.pop('ROS_STATIC_PEERS',None)
    env.update(ROS_DOMAIN_ID=str(150+secrets.randbelow(50)),ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
        PYTHONDONTWRITEBYTECODE='1',OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',MKL_NUM_THREADS='1')
    processes={}
    logs={}
    rc={}
    def start(role):
        logs[role]=(args.out/(role+'.log')).open('x')
        processes[role]=subprocess.Popen([sys.executable,str(__file__),'--role',role,'--token',token,
            '--version',str(args.version),'--seconds',str(args.seconds),'--warmup',str(args.warmup),
            '--out',str(args.out)],env=env,stdout=logs[role],stderr=subprocess.STDOUT)
    def stop(role):
        proc=processes[role]
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
        try:
            return proc.wait(timeout=8)
        except subprocess.TimeoutExpired:
            proc.terminate()
            return proc.wait(timeout=5)
    try:
        start('sink')
        start('node')
        start('source')
        rc['source']=processes['source'].wait(timeout=args.warmup+args.seconds+20)
        time.sleep(.5)
    finally:
        for role in ('source','node','sink'):
            if role in processes and role not in rc:
                rc[role]=stop(role)
        for log in logs.values():
            log.close()
    if rc['source']==0 and all((args.out/n).is_file() for n in ('window.json','source.jsonl','received.jsonl')):
        short=args.seconds<POLICY['measurement_s'] or args.warmup<POLICY['warmup_s']
        report=summarize(args.out,args.version,short,rc)
    else:
        report=dict(status='HARNESS_ERROR',child_exit=rc,hardware_write_count=0)
    report.update(ros_domain=int(env['ROS_DOMAIN_ID']),topic_prefix=f'/ccsv_accept_{token}',fixture='mock_z_yaw_v1')
    with (args.out/'report.json').open('x') as f:
        json.dump(report,f,indent=2,allow_nan=False)
    print(json.dumps(report,ensure_ascii=False))
    return 0 if report['status']=='PASS' else 2 if report['status'] in ('SMOKE_ONLY','INVALID_SOURCE','HARNESS_ERROR') else 1


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out',type=Path,required=True)
    p.add_argument('--version',type=int,choices=(1,2),default=2)
    p.add_argument('--seconds',type=float,default=POLICY['measurement_s'])
    p.add_argument('--warmup',type=float,default=POLICY['warmup_s'])
    p.add_argument('--role',choices=('source','node','sink'))
    p.add_argument('--token')
    a=p.parse_args()
    if a.seconds<1 or a.warmup<1:
        p.error('seconds and warmup must be >=1')
    if a.role:
        if not a.token or not a.out.is_dir() or os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE')!='LOCALHOST':
            p.error('worker only runs with a private local ROS domain and remapped topics')
        return {'node':node_worker,'sink':sink_worker,'source':source_worker}[a.role](a)
    return orchestrate(a)


if __name__=='__main__':
    raise SystemExit(main())
