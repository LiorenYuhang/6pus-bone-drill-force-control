"""Run the actual estimator ROS node against immutable historical recordings."""
from __future__ import annotations

import argparse
import csv
import heapq
import json
import os
from pathlib import Path
import secrets
import signal
import subprocess
import sys
import time

sys.dont_write_bytecode=True
from run_a062 import contract, affinities, HERE, STAGE
from a06_metrics import descriptive

ROOT=HERE.parents[3]
RESULTS=ROOT/"results/dual_imu_6pus_state_estimation"
PLAN=RESULTS/"ccsv_online_2_acceptance_20261202/a07_historical_plan"


def historical_source(args):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu
    from pus6_msgs.msg import TimedJointFeedback
    sys.path.insert(0,str(STAGE/"ccsv_online_v2_1_a072"))
    import bootstrap_v2
    sys.path.insert(0,str(STAGE/"ccsv_online_v2_1_a07"))
    from replay_a07 import read_imu
    from data import load

    spec=json.loads(Path(os.environ["CCSV_A073_REPLAY"]).read_text())
    data=load(RESULTS/spec["source"],spec["run"])
    def encode_imus(src,side):
        for row in src:
            imu=read_imu(row)
            if imu is not None:
                yield row["monotonic_ns"],side,imu
    def encode_joints():
        for i,row in enumerate(data.joints):
            raw=row["raw"]
            cycle=raw.get("uart_cycle_sequence")
            if cycle is None:
                cycle=i+1
            if len(raw.get("raw_steps",()))==6 and len(raw.get("per_axis_rx_done_monotonic_ns",()))==6:
                yield row["monotonic_ns"],"J",(cycle,raw)

    all_events=heapq.merge(encode_imus(data.base,"B"),encode_imus(data.platform,"P"),encode_joints(),
                           key=lambda x:x[0])
    rclpy.init(args=[])
    node=rclpy.create_node(f"ccsv_a073_source_{args.token}")
    pubs={k:node.create_publisher(t,contract.topic(args.token,name),qos_profile_sensor_data) for k,name,t in
          (("B","base",Imu),("P","platform",Imu),("J","joint",TimedJointFeedback))}
    published=[]
    try:
        deadline=time.monotonic()+15
        while not (all(p.get_subscription_count()==1 for p in pubs.values()) and
                   node.count_subscribers(contract.topic(args.token,"state"))==1 and
                   node.count_publishers(contract.topic(args.token,"state"))==1):
            if time.monotonic()>deadline:
                raise RuntimeError("historical replay graph did not converge")
            time.sleep(.02)
        epoch=time.monotonic_ns()+1_000_000_000
        start_ros=time.time_ns()+epoch-time.monotonic_ns()
        origin=min(rows[0]["monotonic_ns"] for rows in (data.base,data.platform,data.joints))
        shift=epoch-origin
        clock_reference=next(row for row in data.base if read_imu(row) is not None)
        old_ros_offset=clock_reference["ros_now_ns"]-clock_reference["monotonic_ns"]
        ranges=[(lo+shift,hi+shift) for lo,hi in spec["windows"]]
        base=ranges[0][0]
        faults=[] if not spec["faults"] else [(k,base+lo*10**9,base+hi*10**9) for k,lo,hi in
                                             (("P",2,3),("BP",6,7),("J",10,11))]
        (args.out/"historical_window.json").write_text(json.dumps(
            dict(epoch_ns=epoch,original_origin_ns=origin,shift_ns=shift,stable_windows=ranges,faults=faults)))
        for original,side,item in all_events:
            if side=="J":
                cycle,raw=item
                msg=TimedJointFeedback()
                msg.source=TimedJointFeedback.SOURCE_MOCK
                msg.uart_cycle_sequence=int(cycle)
                msg.raw_steps=[int(x) for x in raw["raw_steps"]]
                msg.fault_codes=[int(x) for x in raw.get("fault_codes",[0]*6)]
                msg.per_axis_rx_done_monotonic_ns=[int(x)+shift if x>0 else 0 for x in raw["per_axis_rx_done_monotonic_ns"]]
                stamp_ros=start_ros+original-origin
            else:
                _source_ns,original_header,gyro,accel=item
                msg=Imu()
                msg.angular_velocity.x,msg.angular_velocity.y,msg.angular_velocity.z=map(float,gyro)
                msg.linear_acceleration.x,msg.linear_acceleration.y,msg.linear_acceleration.z=map(float,accel)
                stamp_ros=start_ros+original_header-old_ros_offset-origin
                cycle=None
            msg.header.stamp.sec,msg.header.stamp.nanosec=divmod(stamp_ros,10**9)
            scheduled=original+shift
            remaining=scheduled-time.monotonic_ns()
            if remaining>0:
                time.sleep(remaining/1e9)
            dropped=any(lo<=scheduled<hi and side in selected for selected,lo,hi in faults)
            now=time.monotonic_ns()
            if not dropped:
                pubs[side].publish(msg)
            published.append(dict(side=side, original_ns=original, scheduled_ns=scheduled, tx_ns=None if dropped else now,
                                  header_ns=stamp_ros,cycle=cycle))
    finally:
        contract.dump_rows(args.out/"historical_source.jsonl",published)
        node.destroy_node()
        rclpy.shutdown()
    return 0


def rows(path):
    with path.open() as f:
        return [json.loads(line) for line in f]


def assess(path, labels, offline):
    from bisect import bisect_right
    import numpy as np
    window=json.loads((path/"historical_window.json").read_text())
    shift=window["shift_ns"]
    rx=rows(path/"received.jsonl")
    source=rows(path/"historical_source.jsonl")
    callbacks=rows(path/"callbacks.jsonl")
    j_callbacks=sorted((x for x in callbacks if x["kind"]=="joint_callback"),key=lambda x:x["start_ns"])
    joint_starts=[x["start_ns"] for x in j_callbacks]
    joint_source={x["cycle"]:x["original_ns"] for x in source if x["side"]=="J" and x["tx_ns"] is not None}
    headers={(x["side"],x["header_ns"]):x["original_ns"] for x in source if x["side"] in "BP" and x["tx_ns"] is not None}
    published={x["sequence"]:x for x in callbacks if x["kind"]=="serialize_log_publish"}
    base_packets={}
    for pkt in rx:
        if "replay_imu_source_ids" not in pkt:
            continue
        key=headers.get(("B",pkt["replay_imu_source_ids"]["B"]))
        if key is not None and key not in base_packets:
            base_packets[key]=pkt

    matched=[]
    from collections import Counter
    problem=Counter()
    for label,ref in zip(labels,offline,strict=True):
        assert all(label[k]==ref[k] for k in ("run","anchor_ns","target_rx_ns","ready_ns","axis","state_ns"))
        pkt=base_packets.get(label["state_ns"])
        why=None
        if pkt is None:
            why="base_epoch_not_received"
        elif not pkt["state_valid"]:
            why="invalid_state"
        else:
            j=bisect_right(joint_starts,pkt["anchor_ns"])-1
            anchor=j_callbacks[j] if j>=0 and j_callbacks[j]["end_ns"]>=pkt["anchor_ns"] else None
            if not anchor or joint_source.get(anchor["cycle"])!=label["anchor_ns"]:
                why="anchor_mismatch"
            elif headers.get(("P",pkt["replay_imu_source_ids"]["P"]),2**63-1)>label["state_ns"]:
                why="platform_after_frozen_base_epoch"
            else:
                boundary=min(label["target_rx_ns"]+shift,label["ready_ns"]+shift-1)
                merged=published.get(pkt["sequence"])
                if merged is None or merged["end_ns"]>boundary:
                    why="publisher_after_axis_deadline"
                elif "online_ccsv" not in ref["predictions_m"]:
                    why="offline_pair_invalid"
        if why:
            problem[why]+=1
            continue
        axis=label["axis"]
        matched.append(dict(**label, sequence=pkt["sequence"], native_stamp_ns=pkt["stamp_ns"],
                            native_publish_end_ns=published[pkt["sequence"]]["end_ns"],receive_ns=pkt["receive_ns"],
                            received_by_axis_deadline=pkt["receive_ns"]<=boundary,
                            native_prediction_m=pkt["q_pred_m"][axis],offline_prediction_m=ref["predictions_m"]["online_ccsv"],
                            state_epoch_slip_ms=(pkt["stamp_ns"]-(label["state_ns"]+shift))*1e-6,
                            state_delivery_ms=(pkt["receive_ns"]-pkt["stamp_ns"])*1e-6))
    with (path/"paired_ros.csv").open("x",newline="") as f:
        if matched:
            writer=csv.DictWriter(f,fieldnames=list(matched[0]))
            writer.writeheader()
            writer.writerows(matched)
    def accuracy(pairs):
        if not pairs:
            return dict(axes=0,ros_rmse_um=None,offline_matched_rmse_um=None)
        err=np.array([[x[k]-x["q_meas_m"] for k in ("native_prediction_m","offline_prediction_m")] for x in pairs])
        values=np.sqrt(np.mean(err**2,axis=0))*1e6
        return dict(axes=len(pairs),ros_rmse_um=values[0],offline_matched_rmse_um=values[1])
    valid_rx=[x for x in rx if "sequence" in x]
    stable=[[x for x in valid_rx if lo<=x["receive_ns"]<hi] for lo,hi in window["stable_windows"]]
    a=[x for group in stable for x in group]
    with (path/"received_timing.csv").open("x",newline="") as f:
        fields=("sequence","receive_ns","stamp_ns","anchor_ns","state_valid","imu_age_ms","encoder_age_ms",
                "rmw_received_realtime_ns","executor_ready_ns","waitset_start_ns","waitset_return_ns","sink_callback_ns")
        writer=csv.DictWriter(f,fieldnames=fields,extrasaction="ignore")
        writer.writeheader()
        writer.writerows(valid_rx)
    gaps=[(y["receive_ns"]-x["receive_ns"])*1e-6 for group in stable for x,y in zip(group,group[1:])]
    delta=[y["sequence"]-x["sequence"] for group in stable for x,y in zip(group,group[1:])]
    source_rates={}
    duration=sum(hi-lo for lo,hi in window["stable_windows"])/1e9
    for side in "BPJ":
        source_rates[side]=sum(x["side"]==side and x["tx_ns"] is not None and
                              any(lo<=x["scheduled_ns"]<hi for lo,hi in window["stable_windows"]) for x in source)/duration
    results=dict(planned_axes=len(labels),native_predictive_pair=accuracy(matched),
                 native_on_time_delivery_pair=accuracy([m for m in matched if m["received_by_axis_deadline"]]),
                 not_eligible=dict(problem), stable_duration_s=duration,
                 receive_hz=len(a)/duration,source_hz=source_rates, gaps_ms=descriptive(gaps),
                 state_age_ms=descriptive([(x["receive_ns"]-x["stamp_ns"])*1e-6 for x in a]),
                 state_epoch_slip_ms=descriptive([x["state_epoch_slip_ms"] for x in matched]),
                 invalid=sum(not x["state_valid"] for x in a),missing_output_sequence=sum(max(d-1,0) for d in delta),
                 duplicate_or_reversed_output=sum(d<=0 for d in delta),
                 nonmonotonic_state=sum(y["stamp_ns"]<=x["stamp_ns"] for group in stable for x,y in zip(group,group[1:])),
                 hardware_write_count=sum(x["hardware_write_count"] for x in a), decoding_errors=len(rx)-len(valid_rx))
    recovery={}
    for fault,start,end in window["faults"]:
        first=min(x["tx_ns"] for x in source if x["side"] in fault and x["scheduled_ns"]>=end and x["tx_ns"] is not None)
        got=next((x for x in valid_rx if x["stamp_ns"]>=first and x["state_valid"] and
                  (fault!="J" or x["anchor_ns"]>=first)),None)
        invalids=[x for x in a if start<=x["receive_ns"]<end and not x["state_valid"]]
        def proper(x):
            if fault=="J":
                return x["encoder_stale"] and all(x[k]==0 for k in ("w_cv","w_rot","w_trans"))
            health="base_imu_only" if fault=="P" else "no_imu"
            return x["sensor_health"]==health and x["w_rot"]==x["w_trans"]==0
        observed=[x for x in invalids if proper(x)]
        recover_ms=(got["receive_ns"]-first)*1e-6 if got else None
        recovery[fault]=dict(invalid_packets=len(invalids),expected_degraded_packets=len(observed),recover_ms=recover_ms,
                             pass_=bool(observed) and recover_ms is not None and recover_ms<=50)
    results["fault_recovery"]=recovery
    assert results["hardware_write_count"]==0
    (path/"report.json").write_text(json.dumps(results,indent=2,allow_nan=False)+"\n")
    return results


def trial(path, name, spec, args, labels, offline):
    path.mkdir(exist_ok=False)
    (path/"spec.json").write_text(json.dumps(spec|dict(run=name,faults=args.faults)))
    source_root=RESULTS/spec["source"]
    geometry=json.loads((source_root/"metadata.json").read_text())["geometry"]
    (path/"geometry.json").write_text(json.dumps(geometry))
    env=os.environ.copy()
    env.pop("ROS_STATIC_PEERS",None)
    env.update(ROS_DOMAIN_ID=str(150+secrets.randbelow(50)),ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST",
               CCSV_A061_MODE="single",CCSV_A062_SINK="stream",CCSV_A062_PIN="1",
               CCSV_A073_REPLAY=str(path/"spec.json"),CCSV_A073_GEOMETRY=str(path/"geometry.json"),
               PYTHONDONTWRITEBYTECODE="1",OPENBLAS_NUM_THREADS="1",OMP_NUM_THREADS="1",
               MKL_NUM_THREADS="1",RMW_IMPLEMENTATION="rmw_fastrtps_cpp")
    token=secrets.token_hex(6)
    cpus=affinities(0)
    children={}
    log={}
    proc=[]
    try:
        for role in ("sink","node","source"):
            log[role]=(path/(role+".log")).open("x")
            argv=[sys.executable,str(HERE/"run_a062.py"),"--out",str(path),"--candidate",
                  str(STAGE/"ccsv_online_v2_1_a072"),"--role",role,"--token",token]
            children[role]=subprocess.Popen(argv,env=env|dict(CCSV_A06_AFFINITY=str(cpus[role][0])),
                                             stdout=log[role],stderr=subprocess.STDOUT)
        estimate=time.monotonic()+max(60,(spec["windows"][-1][1]-spec["windows"][0][0])/1e9+90)
        while children["source"].poll() is None:
            if any(children[k].poll() is not None for k in ("node","sink")) or time.monotonic()>estimate:
                raise RuntimeError("historical replay child stopped or timed out")
            for role,child in children.items():
                try:
                    proc.append(contract.proc_sample(child,role))
                except (FileNotFoundError, ProcessLookupError):
                    pass
            time.sleep(.25)
        time.sleep(.35)
    finally:
        for role,child in reversed(list(children.items())):
            if child.poll() is None:
                child.send_signal(signal.SIGINT)
            try:
                child.wait(timeout=12)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()
            log[role].close()
        contract.dump_rows(path/"process.jsonl",proc)
    if any(child.returncode!=0 for child in children.values()):
        raise RuntimeError(f"{name}: child exit " + str({k:p.returncode for k,p in children.items()}))
    return assess(path,labels,offline)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--out",type=Path,required=True)
    p.add_argument("--offline",type=Path,required=True)
    p.add_argument("--runs",nargs="+")
    p.add_argument("--faults",action="store_true")
    args=p.parse_args()
    args.out=args.out.resolve()
    args.out.mkdir(parents=True,exist_ok=True)
    cases=json.loads((PLAN/"manifest.json").read_text())["cases"]
    from collections import defaultdict
    planned=defaultdict(list)
    for label in rows(PLAN/"labels.jsonl"):
        planned[label["run"]].append(label)
    for run in args.runs or cases:
        path=args.out/run
        if (path/"report.json").exists():
            continue
        answer=trial(path,run,cases[run],args,planned[run],rows(args.offline/run/"paired.jsonl"))
        print(run,json.dumps(answer,ensure_ascii=False),flush=True)


if __name__=="__main__":
    main()
