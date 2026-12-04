"""Exercise the actual A08 two-process path with local ROS 2 mock feedback."""
from __future__ import annotations

import argparse
import json
import math
import os
from pathlib import Path
import secrets
import signal
import subprocess
import sys
import time

sys.dont_write_bytecode=True
HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent/"ccsv_online_v2_1_a072"))
import bootstrap_v2

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
import yaml
from pus6_msgs.msg import TimedJointFeedback
from sensor_msgs.msg import Imu
from model import Extrinsics
from reuse import Analytical6PusKinematicsBaseline


def run(args):
    token=secrets.token_hex(5)
    topics={name:f"/ccsv_a08_mock_{token}/{name}" for name in ("base","platform","encoder","state")}
    env=os.environ.copy()
    env.pop("ROS_STATIC_PEERS",None)
    env.update(ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST",ROS_DOMAIN_ID=str(145+secrets.randbelow(40)),
               RMW_IMPLEMENTATION="rmw_fastrtps_cpp",PYTHONDONTWRITEBYTECODE="1")
    os.environ.update({k:env[k] for k in ("ROS_AUTOMATIC_DISCOVERY_RANGE","ROS_DOMAIN_ID","RMW_IMPLEMENTATION")})
    os.environ.pop("ROS_STATIC_PEERS",None)
    args.out.parent.mkdir(parents=True,exist_ok=True)
    if args.out.exists():
        raise FileExistsError(args.out)
    log=args.out.parent/(args.out.name+"_launcher.log")
    affinity=[core for core in (2,4) if core in os.sched_getaffinity(0)]
    a=[sys.executable,str(HERE/"run_shadow.py"),"--source","mock","--scenario",args.scenario,
       "--out",str(args.out),"--seconds",str(args.seconds),"--warmup","5"]
    for role,cpu in zip(("estimator","observer"),affinity):
        a.extend(("--"+role+"-cpu",str(cpu)))
    for key,topic in topics.items():
        a.extend(("--"+key+"-topic",topic))

    calibration=json.loads(bootstrap_v2.DEFAULT_CALIBRATION.read_text())
    ex=Extrinsics(**{key:calibration[key] for key in ("C_B_IB","C_P_IP","l_B_m","l_P_m","status")})
    geo=yaml.safe_load(bootstrap_v2.DEFAULT_GEOMETRY.read_text())
    actuator=geo["actuator"]
    height=geo["geometry"]["nominal_height_m"]
    kin=Analytical6PusKinematicsBaseline().kin
    dynamic=args.scenario!="static"
    if 6 in os.sched_getaffinity(0):
        os.sched_setaffinity(0,{6})
    rclpy.init(args=[])
    node=rclpy.create_node(f"ccsv_a08_mock_{token}",enable_rosout=False,start_parameter_services=False)
    pub={k:node.create_publisher(mt,topics[k],qos_profile_sensor_data)
         for k,mt in (("base",Imu),("platform",Imu),("encoder",TimedJointFeedback))}
    base_accel=ex.C_B_IB.T@np.array([0.,0.,9.81])+calibration["biases"]["accel_bias_B"]

    def imu(gyro,accel,base):
        x=Imu()
        x.header.frame_id="mock_base_imu" if base else "mock_platform_imu"
        x.angular_velocity.x,x.angular_velocity.y,x.angular_velocity.z=map(float,gyro)
        x.linear_acceleration.x,x.linear_acceleration.y,x.linear_acceleration.z=map(float,accel)
        return x

    def attitude(t):
        return (height+.0015*math.sin(2*math.pi*t),.04*math.sin(math.pi*t)) if dynamic else (height,0.)

    base=imu(calibration["biases"]["gyro_bias_B"],base_accel,True)
    schedule=[]
    # Precalculate values, leaving only stamping and middleware calls in the 200 Hz loop.
    for i in range((args.seconds+6)*200):
        t=.005*i
        w=np.array([0.,0.,.04*math.pi*math.cos(math.pi*t)]) if dynamic else np.zeros(3)
        alpha=np.array([0.,0.,-.04*math.pi**2*math.sin(math.pi*t)]) if dynamic else np.zeros(3)
        z,_=attitude(t)
        a_rel=np.array([0.,0.,9.81-(2*math.pi)**2*(z-height)])
        a_rel+=np.cross(alpha,ex.l_P_m)+np.cross(w,np.cross(w,ex.l_P_m))
        platform=imu(ex.C_P_IP.T@w+calibration["biases"]["gyro_bias_P"],
                     ex.C_P_IP.T@a_rel+calibration["biases"]["accel_bias_P"],False)
        if args.scenario!="fault" or not 7<=t<8:
            schedule.append(("platform",i*5_000_000,platform))
        schedule.append(("base",i*5_000_000+1_000_000,base))
        if i%4==0 and (args.scenario!="fault" or not 10<=t<11):
            joint=TimedJointFeedback()
            joint.source=TimedJointFeedback.SOURCE_MOCK
            joint.uart_cycle_sequence=i//4+1
            joint.fault_codes=[0]*6
            qs=[]
            for group,lag in enumerate((1.5e-3,.3e-3)):
                z,yaw=attitude(t+.0025-lag)
                qs.extend(kin.inverse_kinematics([0.,0.,z,0.,0.,yaw])[group*3:group*3+3])
            joint.raw_steps=[int(home+round((q-origin)/actuator["meters_per_step"]))
                             for home,q,origin in zip(actuator["operating_home_raw_steps"],qs,
                                                      actuator["operating_home_stroke_m"])]
            schedule.append(("encoder",i*5_000_000+2_500_000,joint))
    with log.open("x") as launcher:
        # The mock publisher alone keeps CPU 6. Give its launcher the original
        # allowed set so the two reviewed affinity slots can be selected.
        cmd=["taskset","-c",args.allowed,*a]
        child=subprocess.Popen(cmd,env=env,stdout=launcher,stderr=subprocess.STDOUT)
        try:
            discovery_end=time.monotonic()+10
            while any(pub[k].get_subscription_count()<n for k,n in (("base",1),("platform",1),("encoder",2))):
                if child.poll() is not None or time.monotonic()>discovery_end:
                    raise RuntimeError(f"Mock DDS graph did not match; see {log}")
                time.sleep(.025)
            epoch=time.monotonic_ns()+200_000_000
            resume={}
            for key,due,msg in schedule:
                if child.poll() is not None:
                    break
                due+=epoch
                slack=due-time.monotonic_ns()
                if slack>0:
                    time.sleep(slack*1e-9)
                stamp=time.time_ns()
                msg.header.stamp.sec,msg.header.stamp.nanosec=divmod(stamp,10**9)
                if key=="encoder":
                    msg.per_axis_rx_done_monotonic_ns=[due-1_500_000]*3+[due-300_000]*3
                sent=time.monotonic_ns()
                if args.scenario=="fault":
                    if key=="platform" and due>=epoch+8_000_000_000 and key not in resume:
                        resume[key]=dict(send_ns=sent,header_ns=stamp)
                    if key=="encoder" and due>=epoch+11_000_000_000 and key not in resume:
                        resume[key]=dict(send_ns=sent,cycle=int(msg.uart_cycle_sequence))
                pub[key].publish(msg)
            rc=child.wait(timeout=20)
            if rc:
                raise RuntimeError(f"Shadow mock failed {rc}; see {log}")
        finally:
            if child.poll() is None:
                child.send_signal(signal.SIGINT)
                child.wait(timeout=20)
            node.destroy_node()
            rclpy.shutdown()
    (args.out/"mock_input.json").write_text(json.dumps(dict(epoch_ns=epoch,source="MOCK",scenario=args.scenario,
                                            platform_drop=[7,8] if args.scenario=="fault" else None,
                                            encoder_drop=[10,11] if args.scenario=="fault" else None))+"\n")
    report=json.loads((args.out/"analysis/summary.json").read_text())
    observed=report["cycles"]
    assert observed["observed"] + observed["invalid_reasons"].get("missed_observer_tick",0) == observed["planned"]
    assert report["paired_snapshot_at_receipt"]["common_axes"] > 0
    assert report["hardware_write_count"] == 0
    if args.scenario=="fault":
        reasons=report["cycles"]["invalid_reasons"]
        assert any("imu" in reason for reason in reasons), reasons
        assert any("encoder_stale" in reason for reason in reasons), reasons
        from analyze import read
        lookup={s["packet"]["shadow_sequence"]:s["packet"]
                for s in read(args.out/"observer/snapshots.jsonl")}
        cycles=read(args.out/"observer/cycles.jsonl")
        observed={}
        for name,meta in resume.items():
            for c in cycles:
                if not c["valid"] or c["consume_ns"]<meta["send_ns"]:
                    continue
                pkt=lookup[c["snapshot_sequence"]]
                recovered=(pkt["imu_source_id_ns"]["P"]>=meta["header_ns"] if name=="platform"
                           else pkt["encoder_cycle"]>=meta["cycle"])
                if recovered:
                    observed[name]=dict(recover_ms=(c["consume_ns"]-meta["send_ns"])*1e-6, **meta)
                    break
        assert set(observed)=={"platform","encoder"}, observed
        (args.out/"mock_recovery.json").write_text(json.dumps(observed,indent=2)+"\n")
    print(args.scenario,json.dumps({k:report[k] for k in ("cycles","paired_prediction")}),flush=True)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--out",type=Path,required=True)
    p.add_argument("--seconds",type=int,default=60)
    p.add_argument("--scenario",choices=("static","disturbance","fault"),required=True)
    args=p.parse_args()
    args.allowed=",".join(str(i) for i in sorted(os.sched_getaffinity(0)))
    run(args)


if __name__=="__main__":
    main()
