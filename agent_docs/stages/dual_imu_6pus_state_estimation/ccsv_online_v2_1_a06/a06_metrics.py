"""A06 subscriber-first validation, separate from the estimator process."""
from collections import defaultdict
import csv
import json
import os
import sys

import numpy as np
from scipy.spatial.transform import Rotation

from ros2_e2e import POLICY, read_rows, summarize


def descriptive(values):
    vals=np.array(values,dtype=float)
    if not len(vals):
        return dict(count=0,p50=None,p99=None,max=None)
    return dict(count=len(vals),p50=float(np.percentile(vals,50)),
                p99=float(np.percentile(vals,99)),max=float(vals.max()))


def evaluate(out, profile, child_exit):
    window=json.loads((out/"window.json").read_text())
    lo,hi=window["start_ns"],window["end_ns"]
    source=read_rows(out/"source.jsonl")
    all_received=read_rows(out/"received.jsonl")
    rows=[r for r in all_received if lo<=r["receive_ns"]<hi]
    packets=[r for r in rows if "sequence" in r]
    timing=[r for r in read_rows(out/"callbacks.jsonl") if lo<=r["start_ns"]<hi]
    result=summarize(out,2,False,child_exit)
    metrics=result["metrics"]
    checks=result["checks"]
    seq=np.array([r["sequence"] for r in packets],dtype=np.int64)
    recv=np.array([r["receive_ns"] for r in packets],dtype=np.int64)
    gaps=(np.diff(recv)/1e6).tolist()
    metrics["boundary_inclusive_gap_max_ms"]=max(gaps+([(recv[0]-lo)/1e6,(hi-recv[-1])/1e6] if len(recv) else [(hi-lo)/1e6]))
    checks["max_gap"]=metrics["boundary_inclusive_gap_max_ms"]<=POLICY["gap_max_ms"]
    metrics["published_invalid_packets"]=sum(r.get("state_valid") is not True or r.get("ik_valid") is not True for r in packets)
    checks["nominal_validity"] &= metrics["published_invalid_packets"]==0
    checks["schema"]=len(rows)==len(packets) and bool(packets)
    metrics["duplicate_sequences"]=int(len(seq)-len(set(seq)))
    metrics["status_modes"]={k:sum(r["mode"]==k for r in packets) for k in sorted({r["mode"] for r in packets})}

    by_kind=defaultdict(list)
    by_cpu=defaultdict(list)
    for r in timing:
        key=r["kind"]+("/"+r["side"] if "side" in r else "")
        by_kind[key].append((r["end_ns"]-r["start_ns"])/1e6)
        by_cpu[key].append(r["thread_cpu_ns"]/1e6)
    source_delay={}
    for name in ("base","platform","joint"):
        field=f"{name}_tx_ns"
        source_delay[name]=descriptive([(r[field]-r["scheduled_ns"])/1e6
                            for r in source if r[field] is not None and lo<=r["scheduled_ns"]<hi])
    source_by_header={r["stamp_ros_ns"]:r[f"{r['source']}_tx_ns"] for r in source if r["stamp_ros_ns"] is not None}
    src_cb=defaultdict(list)
    for r in timing:
        if r.get("header_ns") in source_by_header:
            src_cb[r["side"]].append((r["start_ns"]-source_by_header[r["header_ns"]])/1e6)
    result["duration_ms"]={k:descriptive(v) for k,v in sorted(by_kind.items())}
    result["thread_cpu_ms"]={k:descriptive(v) for k,v in sorted(by_cpu.items())}
    result["reported_fusion_ms"]=descriptive([r["compute_ns"]/1e6 for r in packets])
    result["subscriber_decode_ms"]=descriptive([r["sink_callback_ns"]/1e6 for r in packets])
    result["source_schedule_delay_ms"]=source_delay
    result["source_to_callback_ms"]={k:descriptive(v) for k,v in sorted(src_cb.items())}
    publishes={r["sequence"]:r for r in timing if r["kind"]=="serialize_log_publish"}
    result["publish_to_receive_ms"]=descriptive([
        (r["receive_ns"]-publishes[r["sequence"]]["end_ns"])/1e6
        for r in packets if r["sequence"] in publishes])
    result["callback_wall_minus_cpu_ms"]={k:descriptive(np.array(v)-by_cpu[k])
                                           for k,v in sorted(by_kind.items())}

    proc=defaultdict(list)
    for r in read_rows(out/"process.jsonl"):
        if lo<=r["stamp_ns"]<hi:
            proc[r["process"]].append(r)
    hz=os.sysconf("SC_CLK_TCK")
    result["process_cpu"]={}
    for role,ss in sorted(proc.items()):
        if len(ss)<2:
            continue
        rates=[100*(b["cpu_ticks"]-a["cpu_ticks"])/hz/((b["stamp_ns"]-a["stamp_ns"])/1e9)
               for a,b in zip(ss,ss[1:])]
        result["process_cpu"][role]=dict(cpu_percent=100*(ss[-1]["cpu_ticks"]-ss[0]["cpu_ticks"])/hz/
               ((ss[-1]["stamp_ns"]-ss[0]["stamp_ns"])/1e9), per_sample_percent=descriptive(rates),
               voluntary_switches=ss[-1]["voluntary_ctxt_switches"]-ss[0]["voluntary_ctxt_switches"],
               involuntary_switches=ss[-1]["nonvoluntary_ctxt_switches"]-ss[0]["nonvoluntary_ctxt_switches"])

    result["longest_gaps"]=[]
    for ix in np.argsort(gaps)[-8:][::-1]:
        a,b=map(int,recv[ix:ix+2])
        near=[r for r in timing if r["end_ns"]>=a and r["start_ns"]<=b]
        per_kind={}
        for r in near:
            k=r["kind"]
            per_kind[k]=max(per_kind.get(k,0),(r["end_ns"]-r["start_ns"])/1e6)
        result["longest_gaps"].append(dict(gap_ms=gaps[ix],start_ns=int(a),end_ns=int(b),
            source_tx={k:sum(s[k+"_tx_ns"] is not None and a<s[k+"_tx_ns"]<b for s in source)
                       for k in ("base","platform","joint")},
            published_in_gap=sum(a<r["end_ns"]<b for r in publishes.values()),
            nearby_max_ms=per_kind))

    # Real IK at the received pose using the frozen geometry, after ROS processes exit.
    from pathlib import Path
    sys.path.insert(0,str(Path(__file__).resolve().parent.parent/"ccsv_online_v2_1"))
    import bootstrap_v2
    from reuse import Analytical6PusKinematicsBaseline
    import yaml
    kin=Analytical6PusKinematicsBaseline().kin
    h=yaml.safe_load(bootstrap_v2.DEFAULT_GEOMETRY.read_text())["geometry"]["nominal_height_m"]
    q_errors,p_errors,angle_errors=[],[],[]
    previous_anchor=-1
    anchor_rewinds=0
    any_future_anchor=False
    for r in packets:
        anchor_rewinds+=r["anchor_ns"]<previous_anchor
        any_future_anchor |= r["anchor_ns"]>r["stamp_ns"]
        previous_anchor=r["anchor_ns"]
        rot=Rotation.from_quat(r["quat_BP_xyzw"])
        q=np.asarray(kin.inverse_kinematics(np.r_[r["p_BP_m"],rot.as_euler("xyz")]))
        q_errors.append(float(np.max(np.abs(q-r["q_pred_m"]))))
        if r.get("state_valid") is True:
            t=(r["stamp_ns"]-window["epoch_ns"])/1e9
            p_errors.append(float(np.linalg.norm(np.asarray(r["p_BP_m"])-[0,0,h+.0015*np.sin(2*np.pi*t)]))*1e6)
            truth=Rotation.from_rotvec([0,0,.04*np.sin(np.pi*t)])
            angle_errors.append((truth.inv()*rot).magnitude()*1e3)
    result["async_consistency"]=dict(
        max_ik_recompute_error_m=max(q_errors,default=None),
        nominal_translation_error_um=descriptive(p_errors),
        nominal_attitude_error_mrad=descriptive(angle_errors),
        anchor_rewinds=anchor_rewinds,future_anchor=any_future_anchor)
    checks["async_consistency"]=(bool(q_errors) and max(q_errors)<=1e-10 and
                                 not any_future_anchor and not anchor_rewinds)

    result["recovery"]={}
    if profile=="faults":
        for key,start,end in window["faults"]:
            interval=[r for r in packets if start<=r["receive_ns"]<end]
            if key=="joint":
                field="joint_tx_ns"
                invalid=next((r for r in interval if r["encoder_stale"] is True),None)
                deadline_ms=170
                weight_fields=("w_cv","w_rot","w_trans")
            else:
                field="platform_tx_ns" if key=="P" else None
                invalid=next((r for r in interval if r["sensor_health"]==("base_imu_only" if key=="P" else "no_imu")),None)
                deadline_ms=50
                weight_fields=("w_rot","w_trans")
            fields=(field,) if field else ("base_tx_ns","platform_tx_ns")
            last=max(r[f] for r in source for f in fields if r[f] is not None and r[f]<start)
            first=min(r[f] for r in source for f in fields if r[f] is not None and r[f]>=end)
            recovered=next((r for r in packets if r["receive_ns"]>=first and r["state_valid"] is True
                             and r["stamp_ns"]>=first
                             and (key!="joint" or r["anchor_ns"]>=first)),None)
            down=(invalid["receive_ns"]-last)/1e6 if invalid else None
            up=(recovered["receive_ns"]-first)/1e6 if recovered else None
            invalid_holds=[r for r in interval if invalid and r["receive_ns"]>=invalid["receive_ns"]]
            safe=bool(invalid_holds) and all(r["state_valid"] is False and
                        all(r[w]==0 for w in weight_fields) for r in invalid_holds)
            result["recovery"][key]=dict(degrade_from_last_tx_ms=down,recover_from_first_tx_ms=up,
                                          degraded_weights_correct=safe, pass_=down is not None and
                                          down<=deadline_ms and up is not None and up<=50 and safe)
        # The whole fault window intentionally violates normal source/validity/rate
        # constraints; keep them in report but grade the explicit fault contract.
        fault_checks=("schema","sequence_order","packet_loss","async_consistency","child_exit")
        nominal=[r for r in packets if not any(
            a<=r["receive_ns"]<b+50_000_000 for _,a,b in window["faults"])]
        metrics["invalid_outside_fault_and_recovery_windows"]=sum(
            r["state_valid"] is not True or r["ik_valid"] is not True for r in nominal)
        checks["valid_outside_faults"]=bool(nominal) and metrics["invalid_outside_fault_and_recovery_windows"]==0
        result["status"]="PASS" if checks["valid_outside_faults"] and all(checks[k] for k in fault_checks) and all(
                r["pass_"] for r in result["recovery"].values()) else "FAIL"
    else:
        result["status"]="PASS" if all(checks.values()) else "FAIL"

    fields=["receive_ns","stamp_ns","sequence","anchor_ns","interval_ms","state_to_receive_ms",
            "state_valid","ik_valid","encoder_stale","imu_stale","sensor_health","mode",
            "w_cv","w_rot","w_trans","compute_ns","sink_callback_ns","error"]
    csv_path=out/"received.csv"
    if csv_path.exists():
        return result
    with csv_path.open("x") as f:
        writer=csv.DictWriter(f,fieldnames=fields,extrasaction="ignore")
        writer.writeheader()
        for i,r in enumerate(rows):
            row=dict(r)
            if i:
                row["interval_ms"]=(r["receive_ns"]-rows[i-1]["receive_ns"])/1e6
            if "stamp_ns" in r:
                row["state_to_receive_ms"]=(r["receive_ns"]-r["stamp_ns"])/1e6
            writer.writerow(row)
    return result
