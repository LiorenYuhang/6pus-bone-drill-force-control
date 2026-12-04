"""Analyze 50 Hz consumption, paired future encoder feedback and control impact."""
from __future__ import annotations

import argparse
from bisect import bisect_right
from collections import Counter, defaultdict
import csv
import json
from pathlib import Path
import os

import numpy as np
from scipy.spatial.transform import Rotation
from protocol import METHODS, PERIOD_NS, freshness


def read(path):
    if not path.is_file():
        return []
    with path.open() as f:
        return [json.loads(line) for line in f if line.strip()]


def describe(values):
    a = np.asarray(values, dtype=float)
    if not len(a):
        return dict(n=0,p50=None,p95=None,p99=None,max=None)
    return dict(n=len(a),p50=float(np.percentile(a,50)),p95=float(np.percentile(a,95)),
                p99=float(np.percentile(a,99)),max=float(a.max()))


def sample_grid(snapshots, ticks):
    times = [r["receive_ns"] for r in snapshots]
    for tick in ticks:
        i = bisect_right(times, tick)-1
        packet = snapshots[i]["packet"] if i>=0 else None
        yield tick, packet, freshness(packet,tick)


def pair(cycles, snapshots, feedback, actuator, stop):
    """One common prediction per axis of the immediate next encoder batch."""
    by_seq={row["packet"]["shadow_sequence"]:row["packet"] for row in snapshots if row["packet"] is not None}
    by_anchor=defaultdict(list)
    for cycle in cycles:
        if not cycle["valid"]:
            continue
        packet=by_seq[cycle["snapshot_sequence"]]
        if packet["methods"] is not None:
            by_anchor[packet["encoder_cycle"]].append((cycle["consume_ns"], packet))
    for msg in feedback:
        raw=msg["raw"]
        sequence=raw["uart_cycle_sequence"]
        if sequence-1 not in by_anchor or any(raw["fault_codes"]):
            continue
        stamps=raw["per_axis_rx_done_monotonic_ns"]
        if len(stamps)!=6 or min(stamps)<=0 or max(stamps)>msg["monotonic_ns"]:
            continue
        pool=by_anchor[sequence-1]
        ready=[v[0] for v in pool]
        for axis, stamp in enumerate(stamps):
            if stamp >= stop:
                continue
            j=bisect_right(ready, stamp-1)-1
            if j<0:
                continue
            consumed, packet=pool[j]
            if not packet["anchor_ns"] <= packet["stamp_ns"] <= consumed < stamp < msg["monotonic_ns"]:
                continue
            value = (actuator["operating_home_stroke_m"][axis] +
                     (raw["raw_steps"][axis]-actuator["operating_home_raw_steps"][axis])*actuator["meters_per_step"])
            q={key: packet["methods"][key]["q_pred_m"][axis] for key in METHODS}
            yield dict(axis=axis+1,anchor_cycle=sequence-1,target_cycle=sequence,state_ns=packet["stamp_ns"],
                       consume_ns=consumed,target_rx_ns=stamp,target_ready_ns=msg["monotonic_ns"],
                       lead_from_consume_ms=(stamp-consumed)*1e-6,q_meas_m=value,
                       **{key+"_q_m":v for key,v in q.items()})


def statistics(rows):
    result={}
    for key in METHODS:
        data=np.asarray([(r[key+"_q_m"]-r["q_meas_m"])*1e6 for r in rows])
        result[key]=dict(rmse_um=float(np.sqrt(np.mean(data**2))) if len(data) else None,
                         mae_um=float(np.mean(np.abs(data))) if len(data) else None,
                         bias_um=float(np.mean(data)) if len(data) else None,
                         p95_abs_um=float(np.percentile(np.abs(data),95)) if len(data) else None)
    c=result["ccsv"]["rmse_um"]
    improvement={k:100*(1-c/result[k]["rmse_um"]) if c is not None and result[k]["rmse_um"] else None
                 for k in METHODS if k!="ccsv"}
    return dict(common_axes=len(rows),distinct_target_batches=len({r["target_cycle"] for r in rows}),
                lead_ms=describe([r["lead_from_consume_ms"] for r in rows]),methods=result,
                ccsv_reduction_pct=improvement,
                dual_gyro_vs_encoder_cv_pct=100*(1-result["dual_gyro"]["rmse_um"]/result["encoder_cv"]["rmse_um"])
                if result["encoder_cv"]["rmse_um"] else None)


def drift(cycles, by_seq):
    valid=[(c["consume_ns"],by_seq[c["snapshot_sequence"]]["methods"]) for c in cycles
           if c["valid"] and by_seq[c["snapshot_sequence"]]["methods"] is not None]
    if not valid:
        return {}
    result={}
    t=np.array([(t-valid[0][0])*1e-9 for t,_ in valid])
    for k in METHODS:
        p=np.array([m[k]["p_BP_m"] for _,m in valid])
        rot=Rotation.from_quat([m[k]["quat_BP_xyzw"] for _,m in valid])
        start=p[t<1].mean(axis=0)
        finish=p[t>t[-1]-1].mean(axis=0)
        deviation=np.linalg.norm(p-start,axis=1)*1e6
        angles=(rot[0].inv()*rot).magnitude()*180/np.pi
        result[k]=dict(position_from_first_second_um=describe(deviation),terminal_displacement_um=(1e6*(finish-start)).tolist(),
                       rotation_from_first_deg=describe(angles))
    return result


def proc_stats(rows, start, end):
    group=defaultdict(list)
    for r in rows:
        if not r.get("unavailable") and start<=r["ns"]<end:
            group[r["role"]].append(r)
    result={}
    hz=os.sysconf("SC_CLK_TCK")
    for role,grouped in group.items():
        a,b=grouped[0],grouped[-1]
        dt=(b["ns"]-a["ns"])*1e-9
        if dt<=0 or a["process_start_ticks"]!=b["process_start_ticks"]:
            continue
        result[role]=dict(samples=len(grouped),duration_s=dt,pid=a["pid"],start_ticks=a["process_start_ticks"],
                          cpu_pct_one_logical_cpu=100*(b["cpu_ticks"]-a["cpu_ticks"])/(hz*dt),
                          involuntary_switches_per_s=(b["nonvoluntary_ctxt_switches"]-a["nonvoluntary_ctxt_switches"])/dt,
                          voluntary_switches_per_s=(b["voluntary_ctxt_switches"]-a["voluntary_ctxt_switches"])/dt,
                          main_thread_runqueue_wait_ms=(b["runqueue_wait_ns"]-a["runqueue_wait_ns"])*1e-6
                          if a["runqueue_wait_ns"] is not None and b["runqueue_wait_ns"] and b["runqueue_wait_ns"]>=a["runqueue_wait_ns"] else None)
    return result


def control_timing(path, session, lo, hi, timeline):
    if not path or not path.is_file():
        return dict(status="UNAVAILABLE")
    rows=[]
    with path.open() as f:
        for line in f:
            try:
                row=json.loads(line)
            except json.JSONDecodeError:
                if not line.endswith("\n"):   # Existing live log can be mid-write.
                    break
                raise
            raw=row.get("raw",row)
            start=raw.get("cycle_start_ns",raw.get("start_ns"))
            if type(start) is int:
                rows.append((start,raw.get("cycle_end_ns",raw.get("end_ns")),raw.get("wake_lateness_ns")))
    result={"status":"UNAVAILABLE","path":str(path)}
    for name,start,stop in (("baseline",session["baseline_start_ns"],session["baseline_end_ns"]),
                            ("shadow",lo,hi)):
        data=sorted(((t,e,w) for t,e,w in rows if start<=t<stop),key=lambda row:row[0])
        if not data:
            continue
        result["status"]="AVAILABLE"
        result[name]=dict(ticks=len(data),cycle_gap_ms=describe([(b[0]-a[0])*1e-6 for a,b in zip(data,data[1:])]),
                          cycle_work_ms=describe([(e-t)*1e-6 for t,e,_ in data if isinstance(e,int) and e>=t]),
                          wake_lateness_ms=describe([w*1e-6 for _,_,w in data if isinstance(w,int)]))
        if name=="shadow":
            grid=list(sample_grid(timeline,(x[0] for x in data)))
            result[name]["available_at_existing_control_ticks"]=sum(reason is None for _,_,reason in grid)/len(grid)
    return result


def csv_write(path, rows, fields=None):
    with path.open("x",newline="") as f:
        if fields is not None or rows:
            writer=csv.DictWriter(f,fieldnames=fields or list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)


def analyze(session_dir, out, trace=None):
    session=json.loads((session_dir/"session.json").read_text())
    obs=session_dir/"observer"
    health=json.loads((obs/"health.json").read_text())
    est=json.loads((session_dir/"estimator/health.json").read_text())
    lo,hi=(health[k] for k in ("measurement_start_ns","measurement_end_ns"))
    snapshots=read(obs/"snapshots.jsonl")
    errors=read(obs/"snapshot_error.jsonl")
    obs_cycles=read(obs/"cycles.jsonl")
    raw=read(obs/"feedback.jsonl")
    existing_cycle=set()
    feedback=[]
    for row in raw:
        key=row["raw"]["uart_cycle_sequence"]
        if key not in existing_cycle:
            existing_cycle.add(key)
            feedback.append(row)
    timeline=sorted(snapshots+[dict(receive_ns=r["receive_ns"],packet=None) for r in errors],
                    key=lambda r:r["receive_ns"])
    cycles=sorted(obs_cycles,key=lambda c:c["consume_ns"])
    planned=health["planned_cycles"]
    grid=list(sample_grid(timeline,range(lo,hi,PERIOD_NS)))
    valid=[row for row in cycles if row["valid"]]
    expected=[(t,pkt) for t,pkt,reason in grid if reason is None]
    reasons=Counter(c["reason"] for c in cycles if not c["valid"])
    if planned>len(cycles):
        reasons["missed_observer_tick"]=planned-len(cycles)
    reasons_grid=Counter(reason for _,_,reason in grid if reason is not None)
    candidates=list(pair(cycles,snapshots,feedback,session["actuator"],hi))
    observed_axes=sum(
        lo<=axis<hi
        for r in feedback if not any(r["raw"]["fault_codes"])
        for axis in r["raw"]["per_axis_rx_done_monotonic_ns"] if 0<axis<=r["monotonic_ns"])
    paired=statistics(candidates)
    received_samples=[dict(valid=True,consume_ns=r["receive_ns"],snapshot_sequence=r["packet"]["shadow_sequence"])
                      for r in snapshots if lo<=r["receive_ns"]<hi and
                      freshness(r["packet"],r["receive_ns"]) is None]
    received_candidates=list(pair(received_samples,snapshots,feedback,session["actuator"],hi))
    at_receipt=statistics(received_candidates)
    at_receipt["fraction_of_recorded_axes"]=len(received_candidates)/observed_axes if observed_axes else None
    paired["recorded_nonfaulted_axes_in_window"]=observed_axes
    paired["fraction_of_recorded_axes"]=len(candidates)/observed_axes if observed_axes else None
    by_seq={r["packet"]["shadow_sequence"]:r["packet"] for r in snapshots}
    control=read(session_dir/"process.jsonl")
    base_cpu=proc_stats(control,session["baseline_start_ns"],session["baseline_end_ns"])
    active_cpu=proc_stats(control,lo,hi)
    duplicate_valid=len(valid)-len({row["snapshot_sequence"] for row in valid})
    timing=control_timing(trace or (Path(session["control_trace"]) if session["control_trace"] else None),
                          session,lo,hi,timeline)
    if session["source"]=="mock":
        evidence="MOCK_SOFTWARE_ONLY"
    elif not snapshots or not feedback or not health["completed_window"]:
        evidence="LIVE_INPUT_UNVERIFIED"
    else:
        evidence="HARDWARE_DATA_READ_ONLY"
    report=dict(evidence=evidence, scenario=session["scenario"], hardware_write_count=0,
                input_counts=est["counts"],input_rates=est.get("input_rates"),graph=read(obs/"graph.jsonl"),writer=dict(estimator=est["writer"],observer=health["writer"]),
                cycles=dict(planned=planned, observed=len(cycles),valid=len(valid),valid_fraction=len(valid)/planned,
                            expected_grid_valid=len(expected),expected_grid_valid_fraction=len(expected)/planned,
                            reused_valid_snapshots=duplicate_valid,invalid_reasons=reasons,expected_invalid_reasons=reasons_grid,
                            actual_valid_age_ms=describe([r["state_age_ms"] for r in valid]),
                            expected_valid_age_ms=describe([(t-pkt["stamp_ns"])*1e-6 for t,pkt in expected]),
                            observer_wake_lateness_ms=describe([(r["consume_ns"]-r["planned_ns"])*1e-6 for r in cycles])),
                paired_prediction=paired, paired_snapshot_at_receipt=at_receipt,
                received_snapshot_axes={str(i):statistics([r for r in received_candidates if r["axis"]==i]) for i in range(1,7)},
                per_axis={str(i):statistics([r for r in candidates if r["axis"]==i])
                                                                    for i in range(1,7)},
                static_drift=drift(cycles,by_seq) if session["scenario"]=="static" else None,
                cpu=dict(baseline=base_cpu,shadow=active_cpu,
                         paired_control_delta_pct_points={k:active_cpu[k]["cpu_pct_one_logical_cpu"]-base_cpu[k]["cpu_pct_one_logical_cpu"]
                           for k in session["control_pid"] if k in base_cpu and k in active_cpu
                           and base_cpu[k]["start_ticks"]==active_cpu[k]["start_ticks"]}),
                control_timing=timing)
    out.mkdir(parents=True,exist_ok=False)
    (out/"summary.json").write_text(json.dumps(report,indent=2,ensure_ascii=False,allow_nan=False)+"\n")
    cycle_rows=[]
    for c in cycles:
        row={k:v for k,v in c.items() if k!="stream"}
        q=by_seq.get(row["snapshot_sequence"])
        sources=row.pop("imu_source_ns") or {}
        axes=row.pop("encoder_rx_ns") or []
        row.update(base_source_ns=sources.get("B"),platform_source_ns=sources.get("P"),
                   encoder_oldest_ns=min(axes,default=None),encoder_cycle=q["encoder_cycle"] if q else None)
        for method in METHODS:
            vals=q["methods"][method]["q_pred_m"] if q and q["methods"] else [None]*6
            row.update({f"{method}_axis_{axis+1}_m":v for axis,v in enumerate(vals)})
        cycle_rows.append(row)
    csv_write(out/"cycles.csv",cycle_rows)
    csv_write(out/"expected_cycles.csv", [
        dict(planned_ns=t, valid=reason is None, reason=reason,
             snapshot_sequence=pkt["shadow_sequence"] if pkt else None,
             state_stamp_ns=pkt["stamp_ns"] if pkt else None,
             state_age_ms=(t-pkt["stamp_ns"])*1e-6 if pkt else None,
             base_source_ns=pkt["imu_source_ns"]["B"] if pkt else None,
             platform_source_ns=pkt["imu_source_ns"]["P"] if pkt else None,
             oldest_encoder_rx_ns=min(pkt["encoder_rx_ns"]) if pkt and pkt["encoder_rx_ns"] else None)
        for t,pkt,reason in grid])
    csv_write(out/"paired_samples.csv",candidates,
              fields=list(candidates[0]) if candidates else
              ["axis","anchor_cycle","target_cycle","state_ns","consume_ns","target_rx_ns","target_ready_ns",
               "lead_from_consume_ms","q_meas_m",*(f"{k}_q_m" for k in METHODS)])
    csv_write(out/"paired_snapshot_samples.csv",received_candidates,
              fields=list(received_candidates[0]) if received_candidates else
              ["axis","anchor_cycle","target_cycle","state_ns","consume_ns","target_rx_ns","target_ready_ns",
               "lead_from_consume_ms","q_meas_m",*(f"{k}_q_m" for k in METHODS)])
    return report


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("session",type=Path)
    p.add_argument("--out",type=Path,required=True)
    p.add_argument("--control-trace",type=Path)
    a=p.parse_args()
    analyze(a.session,a.out,a.control_trace)


if __name__=="__main__":
    main()
