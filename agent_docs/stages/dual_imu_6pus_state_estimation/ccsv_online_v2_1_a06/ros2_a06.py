"""NUC A06: isolated Jazzy sources, production estimator and independent receive clock."""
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

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "ccsv_online_v2_acceptance"))
from ros2_e2e import IMU_TOPICS, JOINT, OUTPUT, POLICY, topic

PROFILES = {
    "nominal": (),
    "faults": (("P", 4, 5), ("BP", 9, 10), ("joint", 14, 15)),
}


def dump_rows(path, rows):
    with path.open("x") as f:
        for row in rows:
            f.write(json.dumps(row, separators=(",", ":"), allow_nan=False) + "\n")


def node_worker(args):
    import rclpy
    sys.path.insert(0, str(args.candidate))
    import ccsv_online_ros2_node_v2 as implementation

    base_class = implementation.CcsvOnlineBypassNodeV2
    trace = []

    def timed(kind, fn, metadata=lambda *a: {}):
        def wrapped(*items, **kw):
            start = time.monotonic_ns()
            cpu = time.thread_time_ns()
            try:
                return fn(*items, **kw)
            finally:
                end = time.monotonic_ns()
                trace.append(dict(kind=kind, start_ns=start, end_ns=end,
                                  thread_cpu_ns=time.thread_time_ns()-cpu, **metadata(*items)))
        return wrapped

    class ProfiledNode(base_class):
        def __init__(self, *items):
            for name, label, metadata in (
                ("_on_imu", "imu_callback", lambda side, msg: dict(side=side, header_ns=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec)),
                ("_on_joint", "joint_callback", lambda msg: dict(cycle=int(msg.uart_cycle_sequence))),
                ("_on_watchdog", "timer_callback", lambda: {}),
                ("_emit_pkt", "serialize_log_publish", lambda pkt: dict(sequence=pkt["sequence"], stamp_ns=pkt["stamp_ns"])),
            ):
                setattr(self, name, timed(label, getattr(self, name), metadata))
            super().__init__(*items)
            self.est.geo.ingest = timed("geometry", self.est.geo.ingest)
            self.est._verify_interval = timed("interval_scoring", self.est._verify_interval)
            self.est.verifier.verify_at = timed("credibility", self.est.verifier.verify_at)
            publish = self.pub.publish

            # Keep the actual rclpy Publisher and QoS, instrument the existing call.
            self.pub.publish = timed("rmw_publish", publish)

    original_init = rclpy.init
    def scoped_init(*pos, **kw):
        remaps = [name for src, stem in (
            *zip(IMU_TOPICS, ("base","platform")), (JOINT,"joint"), (OUTPUT[1],"state"))
                  for name in ("-r", f"{src}:={topic(args.token,stem)}")]
        return original_init(*pos, args=["--ros-args", *remaps], **kw)

    rclpy.init = scoped_init
    implementation.CcsvOnlineBypassNodeV2 = ProfiledNode
    sys.argv = [sys.argv[0], "--out", str(args.out/"node")]
    try:
        return implementation.main()
    finally:
        dump_rows(args.out/"callbacks.jsonl", trace)


def source_worker(args):
    import numpy as np
    import rclpy
    import yaml
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu
    from pus6_msgs.msg import TimedJointFeedback
    sys.path.insert(0, str(HERE.parent/"ccsv_online_v2_1"))
    import bootstrap_v2
    from model import Extrinsics
    from reuse import Analytical6PusKinematicsBaseline

    cal = json.loads(bootstrap_v2.DEFAULT_CALIBRATION.read_text())
    ex = Extrinsics(**{k:cal[k] for k in ("C_B_IB","C_P_IP","l_B_m","l_P_m","status")})
    geo = yaml.safe_load(bootstrap_v2.DEFAULT_GEOMETRY.read_text())
    kin = Analytical6PusKinematicsBaseline().kin
    actuator = geo["actuator"]
    h = geo["geometry"]["nominal_height_m"]
    base_g = cal["biases"]["gyro_bias_B"]
    base_a = ex.C_B_IB.T @ [0.,0.,9.81] + cal["biases"]["accel_bias_B"]

    def trajectory(t):
        return h+.0015*math.sin(2*math.pi*t), .04*math.sin(math.pi*t)

    def imu(g, a):
        msg = Imu()
        msg.angular_velocity.x,msg.angular_velocity.y,msg.angular_velocity.z = map(float,g)
        msg.linear_acceleration.x,msg.linear_acceleration.y,msg.linear_acceleration.z = map(float,a)
        return msg

    # Precompute six labels at their own two RX times. No IK or numpy work
    # competes with publisher wakeups during the measurement window.
    period = 5_000_000
    total = math.ceil((args.warmup+args.seconds+0.5)*200)
    batch_clock = (0, 1_000_000, 2_500_000)
    axis_lag = (1_500_000,)*3 + (300_000,)*3
    schedule = []
    for k in range(total):
        t = k*period/1e9
        z,_ = trajectory(t)
        w = np.array([0.,0.,.04*math.pi*math.cos(math.pi*t)])
        alpha = np.array([0.,0.,-.04*math.pi**2*math.sin(math.pi*t)])
        accel = np.array([0.,0.,9.81-(2*math.pi)**2*(z-h)])
        accel += np.cross(alpha,ex.l_P_m)+np.cross(w,np.cross(w,ex.l_P_m))
        schedule.append(("platform", k*period, imu(ex.C_P_IP.T@w+cal["biases"]["gyro_bias_P"],
                                                      ex.C_P_IP.T@accel+cal["biases"]["accel_bias_P"])))
        schedule.append(("base", k*period + batch_clock[1], imu(base_g,base_a)))
        if k%4 == 0:
            msg = TimedJointFeedback()
            msg.source = TimedJointFeedback.SOURCE_MOCK
            msg.uart_cycle_sequence = k//4+1
            q = []
            for i, lag in enumerate(sorted(set(axis_lag), reverse=True)):
                z,yaw = trajectory(t+(batch_clock[2]-lag)/1e9)
                q.extend(kin.inverse_kinematics([0.,0.,z,0.,0.,yaw])[3*i:3*(i+1)])
            msg.raw_steps = [home+int(round((value-origin)/actuator["meters_per_step"]))
                             for value,origin,home in zip(q,actuator["operating_home_stroke_m"],
                                                          actuator["operating_home_raw_steps"])]
            schedule.append(("joint", k*period+batch_clock[2], msg))

    rclpy.init(args=[])
    node = rclpy.create_node(f"ccsv_a06_source_{args.token}")
    publishers = {stem: node.create_publisher(msgtype, topic(args.token,stem), qos_profile_sensor_data)
                  for stem,msgtype in (("platform",Imu),("base",Imu),("joint",TimedJointFeedback))}
    rows = []
    try:
        deadline = time.monotonic()+10
        while not (all(p.get_subscription_count()==1 for p in publishers.values())
                   and node.count_subscribers(topic(args.token,"state"))==1
                   and node.count_publishers(topic(args.token,"state"))==1):
            if time.monotonic()>deadline:
                raise RuntimeError("test graph did not converge")
            time.sleep(.05)
        start = time.monotonic_ns()+250_000_000
        lo = start+round(args.warmup*1e9)
        hi = lo+round(args.seconds*1e9)
        faults = [(key,lo+int(a*1e9),lo+int(b*1e9)) for key,a,b in PROFILES[args.profile]]
        (args.out/"window.json").write_text(json.dumps(dict(start_ns=lo,end_ns=hi,epoch_ns=start,faults=faults)))
        for name,delta,msg in schedule:
            target = start+delta
            remaining = (target-time.monotonic_ns())/1e9
            if remaining > 0:
                time.sleep(remaining)
            suppress = any(a <= target < b and
                           (name=="joint" and key=="joint" or name=="base" and "B" in key or
                            name=="platform" and "P" in key) for key,a,b in faults)
            actual = None
            if not suppress:
                msg.header.stamp = node.get_clock().now().to_msg()
                actual = time.monotonic_ns()
                if name=="joint":
                    msg.snapshot_start_monotonic_ns=actual-2_000_000
                    msg.snapshot_end_monotonic_ns=actual
                    msg.per_axis_rx_done_monotonic_ns=[actual-lag for lag in axis_lag]
                publishers[name].publish(msg)
            rows.append(dict(scheduled_ns=target,
                             source=name, dropped=suppress, wake_ns=time.monotonic_ns(),
                             base_tx_ns=actual if name=="base" else None,
                             platform_tx_ns=actual if name=="platform" else None,
                             joint_tx_ns=actual if name=="joint" else None,
                             stamp_ros_ns=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec if actual else None,
                             cycle=int(msg.uart_cycle_sequence) if name=="joint" else None))
    finally:
        dump_rows(args.out/"source.jsonl",rows)
        node.destroy_node()
        rclpy.shutdown()
    return 0


def sink_worker(args):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import String
    rows = []
    rclpy.init(args=[])
    node = rclpy.create_node(f"ccsv_a06_sink_{args.token}")

    def receive(msg):
        at = time.monotonic_ns()
        try:
            def invalid_constant(x):
                raise ValueError(x)
            pkt=json.loads(msg.data,parse_constant=invalid_constant)
            for field in ("sequence","stamp_ns","anchor_ns","hardware_write_count"):
                if type(pkt[field]) is not int:
                    raise ValueError(f"invalid {field}")
            for field, size in (("p_BP_m",3),("quat_BP_xyzw",4),("q_pred_m",6)):
                if len(pkt[field]) != size or not all(type(x) in (int,float) and math.isfinite(x) for x in pkt[field]):
                    raise ValueError(f"invalid {field}")
            rows.append(dict(pkt, receive_ns=at, hardware_writes=pkt["hardware_write_count"],
                             sink_callback_ns=time.monotonic_ns()-at))
        except (ValueError, TypeError, KeyError) as exc:
            rows.append(dict(receive_ns=at,error=str(exc)))

    node.create_subscription(String,topic(args.token,"state"),receive,qos_profile_sensor_data)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):
        pass
    finally:
        dump_rows(args.out/"received.jsonl",rows)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


def load_worker():
    # A reproducible CPU pressure workload: one process per worker, 75% target duty.
    while True:
        start = time.monotonic()
        end = start + .015
        while time.monotonic() < end:
            pass
        time.sleep(max(0.0,start+.020-time.monotonic()))


def proc_sample(proc, role):
    stat = (Path("/proc")/str(proc.pid)/"stat").read_text().rsplit(")",1)[1].split()
    status = (Path("/proc")/str(proc.pid)/"status").read_text().splitlines()
    cs = {line.split(":")[0]:int(line.split(":")[1]) for line in status
          if line.startswith(("voluntary_ctxt_switches:", "nonvoluntary_ctxt_switches:"))}
    return dict(process=role,pid=proc.pid,stamp_ns=time.monotonic_ns(),
                cpu_ticks=int(stat[11])+int(stat[12]),processor=int(stat[36]),**cs)


def runtime_affinities(load_workers):
    # NUC13ANKi5 performance cores: 0/1, 2/3, 4/5, 6/7 are SMT siblings.
    # Use distinct physical cores for the three ROS processes and leave the
    # other hardware threads of those cores outside the synthetic load.
    available = os.sched_getaffinity(0)
    proc_cpus = dict(node=[2], sink=[4], source=[6])
    if not {2, 3, 4, 5, 6, 7}.issubset(available):
        raise ValueError("NUC performance-core layout unavailable")
    load_cpus = sorted(available - {2, 3, 4, 5, 6, 7})
    return proc_cpus | {f"load{i}": load_cpus for i in range(load_workers)}


def orchestrate(args):
    args.out.mkdir(parents=True,exist_ok=False)
    env = os.environ.copy()
    env.pop("ROS_STATIC_PEERS",None)
    token=secrets.token_hex(6)
    env.update(ROS_DOMAIN_ID=str(150+secrets.randbelow(50)),ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST",
               PYTHONDONTWRITEBYTECODE="1",OPENBLAS_NUM_THREADS="1",OMP_NUM_THREADS="1",
               MKL_NUM_THREADS="1", RMW_IMPLEMENTATION=os.environ.get("RMW_IMPLEMENTATION","rmw_fastrtps_cpp"))
    processes,logs,rc = {},{},{}
    samples = []
    affinities = runtime_affinities(args.load) if args.pin_runtime else {}
    try:
        for role in (*[f"load{i}" for i in range(args.load)],"sink","node","source"):
            logs[role]=(args.out/(role+".log")).open("x")
            cmd=[sys.executable,str(__file__),"--role",role if not role.startswith("load") else "load",
                 "--token",token,"--seconds",str(args.seconds),"--warmup",str(args.warmup),
                 "--profile",args.profile,"--candidate",str(args.candidate),"--out",str(args.out)]
            child_env = env.copy()
            if role in affinities:
                child_env["CCSV_A06_AFFINITY"] = ",".join(map(str,affinities[role]))
            processes[role]=subprocess.Popen(cmd,env=child_env,stdout=logs[role],stderr=subprocess.STDOUT)
        deadline=time.monotonic()+args.seconds+args.warmup+30
        while processes["source"].poll() is None:
            if time.monotonic() > deadline:
                raise RuntimeError("source exceeded allowed runtime")
            for role,proc in processes.items():
                if proc.poll() is None:
                    try:
                        samples.append(proc_sample(proc,role))
                    except (FileNotFoundError,ProcessLookupError):
                        pass
            time.sleep(.25)
        time.sleep(.5)
    finally:
        for role,proc in reversed(tuple(processes.items())):
            if proc.poll() is None:
                proc.send_signal(signal.SIGTERM if role.startswith("load") else signal.SIGINT)
            try:
                rc[role]=proc.wait(timeout=8)
            except subprocess.TimeoutExpired:
                proc.kill()
                rc[role]=proc.wait(timeout=5)
            logs[role].close()
        dump_rows(args.out/"process.jsonl",samples)

    if any(rc.get(role)!=0 for role in ("source","node","sink")):
        print("HARNESS_ERROR",rc,flush=True)
        return 2
    from a06_metrics import evaluate
    report = evaluate(args.out,args.profile,{k:rc[k] for k in ("source","node","sink")})
    report.update(candidate=str(args.candidate), ros_domain=int(env["ROS_DOMAIN_ID"]),
                  rmw=env["RMW_IMPLEMENTATION"],profile=args.profile,load_workers=args.load,
                  hostname=os.uname().nodename,
                  cpu_affinity=sorted(os.sched_getaffinity(0)),
                  worker_affinities=affinities,
                  topic_prefix=f"/ccsv_accept_{token}")
    with (args.out/"report.json").open("x") as f:
        json.dump(report,f,indent=2,allow_nan=False)
    print(json.dumps({k:report[k] for k in ("status","checks","metrics","recovery")},ensure_ascii=False))
    return int(report["status"]!="PASS")


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--out",type=Path,required=True)
    p.add_argument("--candidate",type=Path,default=HERE.parent/"ccsv_online_v2_1")
    p.add_argument("--seconds",type=int,default=POLICY["measurement_s"])
    p.add_argument("--warmup",type=int,default=POLICY["warmup_s"])
    p.add_argument("--profile",choices=PROFILES,default="nominal")
    p.add_argument("--load",type=int,default=0)
    p.add_argument("--pin-runtime",action="store_true",help="Use separate NUC performance cores for source, node and sink")
    p.add_argument("--role",choices=("source","node","sink","load"))
    p.add_argument("--token")
    args=p.parse_args()
    if args.role:
        if not args.token or not args.out.is_dir() or os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE")!="LOCALHOST":
            p.error("private local harness required")
        affinity = os.environ.get("CCSV_A06_AFFINITY")
        if affinity:
            os.sched_setaffinity(0, {int(cpu) for cpu in affinity.split(",")})
        if args.role=="load":
            load_worker()
        return {"source":source_worker,"node":node_worker,"sink":sink_worker}[args.role](args)
    if args.seconds < POLICY["measurement_s"] or args.warmup < POLICY["warmup_s"] or args.load<0:
        p.error("full contract measurement and nonnegative load required")
    return orchestrate(args)


if __name__=="__main__":
    raise SystemExit(main())
