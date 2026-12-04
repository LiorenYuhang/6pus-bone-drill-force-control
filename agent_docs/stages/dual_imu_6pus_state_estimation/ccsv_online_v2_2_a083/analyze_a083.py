"""Stratify the original causal score by operator cue and check measured motion."""
import argparse
import json
from pathlib import Path
import sys

import numpy as np
import yaml
from scipy.spatial.transform import Rotation

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.with_name("ccsv_online_v2_2_a082")))
from analyze_a082 import (availability, choose_phases, cycle_stats, force_cycles, read, score,
                           verified_cycles, DEFAULT_GEOMETRY, METHODS)
from analyze import csv_write, describe, statistics


def inside(stamp, interval):
    return interval[0] <= stamp < interval[1]


def vector_stats(rows, key, flag, limits):
    a = np.asarray([r[key] for r in rows if inside(r["receive_ns"], limits)
                    and r[flag] and None not in r[key]])
    if not len(a):
        return dict(n=0, centered_vector_rms=None, median_norm=None)
    return dict(n=len(a), centered_vector_rms=float(np.sqrt(np.mean(np.sum((a-a.mean(axis=0))**2, axis=1)))),
                median_norm=float(np.median(np.linalg.norm(a, axis=1))))


def observable_motion_onset(feedback, encoder, quiet, dynamic):
    """Find sustained, multi-axis motion beyond the measured quiet code range."""
    baseline = [[q for t,q in samples if inside(t,quiet)] for samples in encoder]
    if not all(baseline):
        return None
    bands = [(min(q)-2,max(q)+2) for q in baseline]
    streak = []
    for row in feedback.values():
        raw = row["raw"]
        t = max(raw["per_axis_rx_done_monotonic_ns"])
        if not inside(t,dynamic):
            continue
        exceeded = sum(not a <= x <= b for x,(a,b) in zip(raw["raw_steps"],bands))
        if exceeded >= 2 and not any(raw["fault_codes"]):
            streak.append(t)
            if len(streak) == 3:
                return streak[0]
        else:
            streak.clear()
    return None


def split_scoring(session, out):
    obs = session/"observer"
    control = session/"force/control"
    official = session/"analysis/summary.json"
    health = json.loads((obs/"health.json").read_text())
    run = json.loads((session/"force/experiment_report.json").read_text())
    record = json.loads((control/"a082_force_recording.json").read_text())
    if any(not w["closed"] or w["dropped"] or w["error"] for w in (record,health["writer"])):
        raise ValueError("raw record is incomplete")
    plan = json.loads((session/"plan.json").read_text())
    lo, planned_end = health["measurement_start_ns"],health["measurement_end_ns"]
    partial = not health["completed_window"]
    if partial:
        event = json.loads((control/"parent_fault.json").read_text())
        hi = min(planned_end,event["ns"])
    else:
        hi = planned_end
    cues = {x["event"]: x for x in read(session/"disturbance_cues.jsonl")}
    start = cues["start"]["notification_ack_ns"] or cues["start"]["cue_ns"]
    stop_cue = cues.get("stop", {})
    stop = min(hi,stop_cue.get("notification_ack_ns") or stop_cue.get("cue_ns") or hi)
    if not lo < start < stop <= hi:
        raise ValueError("disturbance cues do not bound a usable observed interval")
    windows = dict(before_cue=(lo,start), disturbance_cue_window=(start,stop))
    if stop < hi:
        windows["after_cue"] = (stop,hi)
    snapshots = read(obs/"snapshots.jsonl")
    by_seq = {r["packet"]["shadow_sequence"]:r for r in snapshots}
    raw_cycles = [r for r in read(control/"a082_force_cycles.jsonl") if
                  r["experiment_phase"] != "shadow_on" or r["cycle_start_ns"] < hi]
    groups = choose_phases(raw_cycles, plan["off_seconds"], lo, hi)
    native, _ = force_cycles(control/"child_perf_cycles.jsonl", "hardware")
    on = groups["shadow_on"]
    native_by_seq = {r["force_sequence"]:r for r in native}
    ticks, longest = verified_cycles(on, by_seq, native_by_seq)
    feedback = {}
    for row in read(obs/"feedback.jsonl"):
        feedback.setdefault(row["raw"]["uart_cycle_sequence"], row)
    actuator = yaml.safe_load(DEFAULT_GEOMETRY.read_text())["actuator"]
    result, pairs = score(ticks, snapshots, tuple(feedback.values()), actuator, lo, hi,
                          {key:[inter] for key,inter in windows.items()})
    if official.is_file():
        baseline = json.loads(official.read_text())
        assert result["common_axes"] == baseline["force_cycle_start"]["prediction"]["common_axes"]
    else:
        timing = {}
        for name, rows in groups.items():
            if rows:
                first = rows[0]["cycle_start_ns"]
                limits = (lo,hi) if name == "shadow_on" else (first, first+round(plan["off_seconds"]*1e9))
                timing[name] = cycle_stats(rows,native_by_seq,limits)
            else:
                timing[name] = None
        baseline = dict(evidence="PARTIAL_REAL_FORCE" if partial else "REAL_FORCE",
                        observer_window_completed=not partial, force_exit=run["outcome"],
                        force_error=run.get("error"), mode0_exit_confirmed=run["all_mode0_exit_confirmed"],
                        window_ns=[lo,hi], timing=timing,
                        force_cycle_start=dict(availability=availability(ticks,by_seq),prediction=result))
    assert sum(v["common_axes"] for v in result["segments"].values()) == len(pairs)
    imu = {side:read(obs/f"imu_{side}.jsonl") for side in ("base","platform")}
    enc = [
        [(r["raw"]["per_axis_rx_done_monotonic_ns"][j],r["raw"]["raw_steps"][j])
         for r in feedback.values() if not any(r["raw"]["fault_codes"])]
        for j in range(6)
    ]
    metrics, score_rows, timing_rows = {}, [], []
    weights_at_consume = {r["cycle_start_ns"]:r["snapshot"]["w_trans"] for r in on if r["valid"]}
    for key, interval in windows.items():
        selected = [r for r in pairs if inside(r["target_rx_ns"], interval)]
        consumed = [r for r in ticks if inside(r["consume_ns"], interval)]
        good = [r for r in on if r["valid"] and inside(r["cycle_start_ns"], interval)]
        packets = [r["snapshot"] for r in good]
        weights = [r["w_trans"] for r in packets]
        scores = result["segments"][key]
        scores["by_w_trans_activation"] = {
            label: statistics([r for r in selected if
                               (weights_at_consume[r["consume_ns"]] > 0) == active])
            for label, active in (("zero",False),("positive",True))}
        scores["axes"] = {}
        for axis in range(1,7):
            judged = statistics([r for r in selected if r["axis"]==axis])
            total = sum(inside(t, interval) for t,_ in enc[axis-1])
            judged.update(recorded_nonfaulted_axes=total,
                          coverage=judged["common_axes"]/total if total else None)
            scores["axes"][str(axis)] = judged
        scores_for_csv = {"all":scores, **scores["axes"]}
        for axis, stats in scores_for_csv.items():
            for method in METHODS:
                score_rows.append(dict(segment=key, axis=axis, method=method,
                                       common_axes=stats["common_axes"],
                                       total_axes=stats["recorded_nonfaulted_axes"],
                                       coverage=stats["coverage"], **stats["methods"][method]))
        for r in selected:
            timing_rows.append(dict(segment=key, **r))
        phase_rows = [r for r in on if inside(r["cycle_start_ns"], interval)]
        tr = dict(work_ms=describe([(r["cycle_end_ns"]-r["cycle_start_ns"])*1e-6 for r in phase_rows]),
                  gap_ms=describe(np.diff([r["cycle_start_ns"] for r in phase_rows])*1e-6))
        posture = {}
        if packets:
            p = np.asarray([r["p_BP_m"] for r in packets])
            ang = Rotation.from_quat([r["quat_BP_xyzw"] for r in packets])
            posture = dict(estimated_translation_ptp_um=(np.ptp(p,axis=0)*1e6).tolist(),
                           relative_rotation_from_first_deg=describe((ang[0].inv()*ang).magnitude()*180/np.pi))
        metrics[key] = dict(duration_s=(interval[1]-interval[0])*1e-9,
                            prediction=scores, availability=availability(consumed, by_seq), force=tr,
                            w_trans=describe(weights), w_trans_positive=int(np.count_nonzero(weights)),
                            w_cv=describe([r["w_cv"] for r in packets]),
                            w_rot=describe([r["w_rot"] for r in packets]),
                            estimator_modes={mode:sum(r["mode"]==mode for r in packets)
                                             for mode in sorted({r["mode"] for r in packets})},
                            encoder=[dict(n=len(a), min_steps=min(a) if a else None, max_steps=max(a) if a else None)
                                     for stream in enc
                                     for a in ([n for t,n in stream if inside(t,interval)],)],
                            imu={side:dict(gyro=vector_stats(rows,"gyro_rad_s","gyro_available",interval),
                                           accel=vector_stats(rows,"accel_m_s2","accel_available",interval))
                                 for side,rows in imu.items()}, **posture)
    onset = observable_motion_onset(feedback,enc,(lo,start),(start,stop))
    motion = None
    motion_pairs = []
    if onset is not None:
        measured, _ = score(ticks, snapshots, tuple(feedback.values()), actuator, lo, hi,
                             {"measured_motion":[(onset,stop)]})
        motion = measured["segments"]["measured_motion"]
        motion_pairs = [r for r in pairs if onset <= r["target_rx_ns"] < stop]
        motion["axes"] = {}
        for axis in range(1,7):
            stats = statistics([r for r in motion_pairs if r["axis"]==axis])
            total = sum(onset <= t < stop for t,_ in enc[axis-1])
            stats.update(recorded_nonfaulted_axes=total,
                         coverage=stats["common_axes"]/total if total else None)
            motion["axes"][str(axis)] = stats
        for axis, stats in [["all",motion],*motion["axes"].items()]:
            for method in METHODS:
                score_rows.append(dict(segment="measured_motion", axis=axis, method=method,
                                       common_axes=stats["common_axes"],
                                       total_axes=stats["recorded_nonfaulted_axes"],
                                       coverage=stats["coverage"], **stats["methods"][method]))
    out.mkdir(parents=True,exist_ok=False)
    csv_write(out/"segmented_scores.csv",score_rows)
    csv_write(out/"segmented_causal_pairs.csv",timing_rows)
    csv_write(out/"measured_motion_causal_pairs.csv",motion_pairs)
    summary = dict(underlying_a082=baseline, cue_times_ns=cues, observed_window_ns=[lo,hi],
                   measured_motion_onset_ns=onset, measured_motion_prediction=motion,
                   analysis_windows=windows, on_force_max_consecutive_invalid=longest, by_segment=metrics)
    (out/"summary.json").write_text(json.dumps(summary,indent=2,allow_nan=False)+"\n")
    plot(out, lo, hi, start, stop, on, enc, imu, metrics, groups,onset)
    return summary


def plot(out, lo, hi, start, stop, on, enc, imu, metrics, groups,onset):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    def relative(times):
        return (np.asarray(times,dtype=np.int64)-lo)*1e-9

    def mark(axis):
        axis.axvspan(*relative([start,stop]), color="#f1c272", alpha=.22)
        if onset is not None:
            axis.axvline(relative([onset])[0],color="#58421e",linestyle="--",linewidth=.85)
        axis.grid(alpha=.24)

    fig, axes = plt.subplots(5,1,figsize=(12,12),sharex=True,layout="constrained")
    for j, rows in enumerate(enc,1):
        data = [(t,q) for t,q in rows if lo <= t < hi]
        if data:
            times, q = zip(*data)
            axes[0].plot(relative(times),(np.asarray(q)-q[0])*25,label=f"Axis {j}",lw=1)
    axes[0].legend(ncol=6)
    for side, rows in imu.items():
        for i,key,flag in ((1,"gyro_rad_s","gyro_available"),(2,"accel_m_s2","accel_available")):
            data = [(r["receive_ns"],np.linalg.norm(r[key])) for r in rows
                    if lo <= r["receive_ns"] < hi and r[flag] and None not in r[key]]
            if data:
                times,y = zip(*data)
                axes[i].plot(relative(times),y,label=side,lw=.75)
    axes[1].legend()
    axes[2].legend()
    good = [r for r in on if r["valid"]]
    if good:
        t = relative([r["cycle_start_ns"] for r in good])
        pos = np.asarray([r["snapshot"]["p_BP_m"] for r in good])
        for j, key in enumerate("XYZ"):
            axes[3].plot(t,(pos[:,j]-pos[0,j])*1000,label=key,lw=.8)
        for key in ("w_cv","w_rot","w_trans"):
            axes[4].plot(t,[r["snapshot"][key] for r in good],label=key,lw=.9)
        axes[3].legend()
        axes[4].legend()
    for ax, label in zip(axes,("Encoder change (µm)", "Gyro norm (rad/s)", "Accel norm (m/s²)",
                                "Estimated relative p (mm)","Published weight")):
        ax.set_ylabel(label)
        mark(ax)
    axes[-1].set_xlabel("Seconds from observed ON start")
    fig.savefig(out/"observed_motion_and_weights.png",dpi=150)
    plt.close(fig)

    fig,axes = plt.subplots(len(metrics),1,figsize=(10,3*len(metrics)),sharex=True,
                            layout="constrained",squeeze=False)
    for (segment,g), ax in zip(metrics.items(), axes.flat):
        stats = g["prediction"]
        x = np.arange(7)
        for j,method in enumerate(METHODS):
            vals = [v["methods"][method]["rmse_um"] for v in [stats,*stats["axes"].values()]]
            ax.bar(x+(j-1)*.24,[np.nan if val is None else val for val in vals],width=.23,label=method)
        ax.set(title=f'{segment} (n={stats["common_axes"]})',ylabel="RMSE (µm)")
        ax.grid(alpha=.25,axis="y")
    axes[0,0].legend(ncol=3)
    axes[-1,0].set_xticks(np.arange(7),["Overall",*"123456"])
    fig.savefig(out/"rmse_by_segment_and_axis.png",dpi=150)
    plt.close(fig)

    fig,axs = plt.subplots(4,1,figsize=(11,9),sharex=True,layout="constrained")
    for name, batch in groups.items():
        t = [r["cycle_start_ns"] for r in batch]
        axs[0].plot(relative(t[1:]),np.diff(t)*1e-6,".",ms=2,label=name)
        axs[1].plot(relative(t),[(r["cycle_end_ns"]-r["cycle_start_ns"])*1e-6 for r in batch],".",ms=2)
    axs[0].legend()
    axs[2].plot(relative([r["cycle_start_ns"] for r in good]),[r["state_age_ns"]*1e-6 for r in good],".",ms=2)
    axs[3].step(relative([r["cycle_start_ns"] for r in on]),[int(r["valid"]) for r in on],where="post",lw=.8)
    for ax,label in zip(axs,("Force gap (ms)","Force work (ms)","Valid state age (ms)","State valid")):
        ax.set_ylabel(label)
        mark(ax)
    axs[-1].set(yticks=(0,1),xlabel="Seconds from observed ON start")
    fig.savefig(out/"force_timing_age_and_validity.png",dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session",type=Path)
    parser.add_argument("--out",type=Path,required=True)
    args=parser.parse_args()
    split_scoring(args.session,args.out)
