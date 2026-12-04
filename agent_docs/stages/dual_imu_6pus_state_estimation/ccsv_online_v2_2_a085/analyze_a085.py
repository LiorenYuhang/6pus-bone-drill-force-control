"""Score A08.5 force-cycle snapshots with encoder-measured motion boundaries."""
import argparse
from bisect import bisect_left
import json
from pathlib import Path
import sys

import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.with_name("ccsv_online_v2_2_a083")))
from analyze_a083 import read, score, csv_write, DEFAULT_GEOMETRY, vector_stats
from analyze_a082 import force_cycles, verified_cycles, availability
from analyze import statistics
from protocol import METHODS


def motion_boundaries(records, lo, quiet_until, stop):
    physical = [(max(r["raw"]["per_axis_rx_done_monotonic_ns"]),r["raw"]["raw_steps"])
                for r in records if not any(r["raw"]["fault_codes"])]
    physical.sort()
    times = np.array([t for t,_ in physical],np.int64)
    steps = np.asarray([q for _,q in physical])
    width = 200_000_000
    span = np.zeros_like(steps)
    for i,t in enumerate(times):
        first = bisect_left(times,t-width)
        span[i] = np.ptp(steps[first:i+1],axis=0)
    quiet = (times >= lo+width) & (times < quiet_until)
    if not np.any(quiet):
        raise ValueError("no observed quiet encoder baseline")
    threshold = np.max(span[quiet],axis=0)+2
    moving = (np.count_nonzero(span > threshold,axis=1) >= 2) & (times>=lo) & (times<stop)
    streaks = np.flatnonzero(moving[:-2] & moving[1:-1] & moving[2:])
    if not len(streaks):
        return times, steps, threshold, None, None
    start = int(times[streaks[0]])
    last = int(times[streaks[-1]+2])
    # End is only reported if there is at least 0.5 s of actual subsequent
    # low-motion feedback, rather than assuming that the last sample was rest.
    end = last if int(times[times<stop][-1])-last >= 500_000_000 else None
    return times,steps,threshold,start,end


def phase_summary(control):
    rows = [r for r in read(control/"tracking.jsonl") if r["phase"]=="final_hold"]
    import itertools
    longest = max(((g[-1]["ns"]-g[0]["ns"])*1e-9 for valid,b in
                   itertools.groupby(rows,key=lambda r:r.get("experiment_hold_settled"))
                   if valid and (g:=list(b))),default=0)
    return dict(recorded_cycles=len(rows),longest_continuous_settle_s=longest,
                settled_cycles=sum(bool(r.get("experiment_hold_settled")) for r in rows),
                invalid_encoder_velocity_cycles=sum(not r.get("experiment_hold_velocity",{}).get("valid",True)
                                                    for r in rows))


def analyze(session, out):
    base = json.loads((session/"analysis/summary.json").read_text())
    lo,hi = base["window_ns"]
    control,obs = session/"force/control",session/"observer"
    cues = {r["event"]:r["notification_ack_ns"] or r["cue_ns"] for r in read(session/"disturbance_cues.jsonl")}
    source_dir, = (session/"force/raw").iterdir()
    feedback = {}
    for r in read(obs/"feedback.jsonl"):
        feedback.setdefault(r["raw"]["uart_cycle_sequence"],r)
    axis_feedback = [[] for _ in range(6)]
    for r in feedback.values():
        raw = r["raw"]
        stamps = raw["per_axis_rx_done_monotonic_ns"]
        if (len(stamps)==6 and not any(raw["fault_codes"]) and
                0<min(stamps)<=max(stamps)<=r["monotonic_ns"]):
            for axis, stamp in enumerate(stamps):
                axis_feedback[axis].append(stamp)
    all_feedback = dict(feedback)
    for r in read(source_dir/"joint_feedback.jsonl"):
        all_feedback.setdefault(r["raw"]["uart_cycle_sequence"],r)
    onset_min = min(cues["start"],lo+2_000_000_000)
    after_end = hi+10_000_000_000
    times,steps,threshold,onset,end = motion_boundaries(all_feedback.values(),lo,onset_min,after_end)
    native,_ = force_cycles(control/"child_perf_cycles.jsonl","hardware")
    snaps = read(obs/"snapshots.jsonl")
    by_seq = {r["packet"]["shadow_sequence"]:r for r in snaps}
    on = [r for r in read(control/"a082_force_cycles.jsonl") if r["experiment_phase"]=="shadow_on"]
    actual,longest = verified_cycles(on,by_seq,{r["force_sequence"]:r for r in native})
    sections = {"static":[(lo,hi)]}
    if onset is not None and onset < hi:
        stop = min(end or hi,hi)
        turn = min(onset+400_000_000,stop)
        sections = {"static":[(lo,onset)],"transition":[(onset,turn)],
                    "sustained":[(turn,stop)],"recovery":[(stop,hi)]}
    actuator = yaml.safe_load(DEFAULT_GEOMETRY.read_text())["actuator"]
    result,pairs = score(actual,snaps,tuple(feedback.values()),actuator,lo,hi,sections)
    assert len(pairs)==base["force_cycle_start"]["prediction"]["common_axes"]
    assert len(pairs)==sum(r["common_axes"] for r in result["segments"].values())
    flat, tagged = [], []
    weights = {r["cycle_start_ns"]:r["snapshot"] for r in on if r["valid"]}
    imus = {side:read(obs/f"imu_{side}.jsonl") for side in ("base","platform")}
    for name,[(a,b)] in sections.items():
        sub = [r for r in pairs if a <= r["target_rx_ns"] < b]
        tagged.extend(dict(segment=name,**r) for r in sub)
        segment = result["segments"][name]
        segment["duration_s"] = (b-a)*1e-9
        picks = [v for t,v in weights.items() if a<=t<b]
        segment["w_trans_positive"] = sum(p["w_trans"]>0 for p in picks)
        segment["valid_weighted_cycles"] = len(picks)
        segment["w_trans_max"] = max((p["w_trans"] for p in picks),default=None)
        if picks:
            segment["xyz_estimate_peak_to_peak_mm"] = (np.ptp([p["p_BP_m"] for p in picks],axis=0)*1000).tolist()
        segment["availability"] = availability([r for r in actual if a<=r["consume_ns"]<b],by_seq)
        segment["w_trans_strata"] = {key:statistics([r for r in sub if
                                                    (weights[r["consume_ns"]]["w_trans"]>0)==flag])
                                    for key,flag in (("zero",False),("positive",True))}
        segment["imu"] = {side:{fld:vector_stats(rows,fld,valid,(a,b)) for fld,valid in
                                 (("gyro_rad_s","gyro_available"),("accel_m_s2","accel_available"))}
                          for side,rows in imus.items()}
        segment["encoder_range_steps"] = np.ptp(steps[(times>=a)&(times<b)],axis=0).tolist() if np.any((times>=a)&(times<b)) else None
        segment["by_axis"] = {}
        for j in range(1,7):
            stat = statistics([r for r in sub if r["axis"]==j])
            n = sum(a<=t<b for t in axis_feedback[j-1])
            stat.update(recorded_nonfaulted_axes=n,coverage=stat["common_axes"]/n if n else None)
            segment["by_axis"][str(j)] = stat
        for axis, group in [("all",segment),*segment["by_axis"].items()]:
            for name_method,m in group["methods"].items():
                flat.append(dict(segment=name,axis=axis,method=name_method,common_axes=group["common_axes"],
                                 possible_axes=group["recorded_nonfaulted_axes"],coverage=group["coverage"],**m))
    terminal = json.loads((session/"force/experiment_report.json").read_text())
    output = dict(window_ns=[lo,hi], cues_ns=cues, measured_motion_start_ns=onset,
                  measured_motion_end_ns=end, quiet_band_plus_two_steps=threshold.tolist(),
                  phase_intervals_ns=sections,prediction=result,baseline=base,
                  force_terminal={k:terminal[k] for k in ("outcome","error","all_mode0_exit_confirmed","serial_closed")},
                  final_hold=phase_summary(control),max_consecutive_invalid=longest)
    out.mkdir(parents=True,exist_ok=False)
    csv_write(out/"segment_metrics.csv",flat)
    csv_write(out/"segmented_pairs.csv",tagged)
    (out/"summary.json").write_text(json.dumps(output,indent=2,allow_nan=False)+"\n")
    charts(out,lo,hi,times,steps,weights,imus,sections,result)


def charts(out,lo,hi,times,steps,weights,imus,sections,result):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    rel = lambda ts:(np.asarray(ts,dtype=np.int64)-lo)*1e-9
    fig,axs = plt.subplots(4,1,figsize=(11,9),sharex=True,layout="constrained")
    ok = (times>=lo) & (times<hi+8_000_000_000)
    if np.any(ok):
        for j in range(6):
            axs[0].step(rel(times[ok]),(steps[ok,j]-steps[ok,j][0])*25,where="post",label=str(j+1),lw=.85)
    axs[0].legend(ncol=6)
    for side, rows in imus.items():
        data = [r for r in rows if lo<=r["receive_ns"]<hi and r["gyro_available"] and None not in r["gyro_rad_s"]]
        axs[1].plot(rel([r["receive_ns"] for r in data]),np.linalg.norm([r["gyro_rad_s"] for r in data],axis=1),label=side,lw=.8)
    axs[1].legend()
    t=rel(list(weights))
    if weights:
        poses=np.array([v["p_BP_m"] for v in weights.values()])
        for j,axis in enumerate("XYZ"):
            axs[2].plot(t,(poses[:,j]-poses[0,j])*1e3,label=axis)
        for key in ("w_cv","w_rot","w_trans"):
            axs[3].plot(t,[v[key] for v in weights.values()],label=key)
        axs[2].legend()
        axs[3].legend()
    for ax,label in zip(axs,("Encoder change (µm)","Gyro norm (rad/s)","Estimated p change (mm)","Weight")):
        for name,[(a,b)] in sections.items():
            if name in ("transition","sustained"):
                ax.axvspan(*rel([a,b]),color={"transition":"tab:orange","sustained":"tab:red"}[name],alpha=.12)
        ax.axvline((hi-lo)*1e-9,ls="--",c="gray")
        ax.set_ylabel(label)
        ax.grid(alpha=.2)
    axs[-1].set_xlabel("Time from Shadow ON (s)")
    fig.savefig(out/"motion_xyz_weights.png",dpi=150)
    plt.close(fig)
    fig,axs=plt.subplots(len(sections),1,figsize=(10,3*len(sections)),sharex=True,layout="constrained",squeeze=False)
    for (name,segment),ax in zip(result["segments"].items(),axs.flat):
        x=np.arange(7)
        for j,method in enumerate(METHODS):
            v=[d["methods"][method]["rmse_um"] for d in (segment,*segment["by_axis"].values())]
            ax.bar(x+(j-1)*.24,[np.nan if a is None else a for a in v],width=.23,label=method)
        ax.set(title=f'{name} (n={segment["common_axes"]})',ylabel="RMSE (µm)")
        ax.grid(alpha=.2,axis="y")
    axs[0,0].legend(ncol=3)
    axs[-1,0].set_xticks(np.arange(7),["All",*"123456"])
    fig.savefig(out/"segmented_axis_rmse.png",dpi=150)
    plt.close(fig)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("session",type=Path)
    p.add_argument("--out",type=Path,required=True)
    args=p.parse_args()
    analyze(args.session,args.out)
