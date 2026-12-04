"""Score the snapshots actually copied by the instrumented Force cycle."""
import argparse
from collections import Counter
import json
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.with_name(n)) for n in
                ("ccsv_online_v2_2_a081", "ccsv_online_v2_2_a08", "ccsv_online_v2_1_a072")]
from analyze_a081 import availability, force_cycles, force_timing, score
from analyze import csv_write, describe, read, sample_grid
from bootstrap_v2 import DEFAULT_GEOMETRY
from protocol import METHODS, freshness

PHASES = ("off_before", "shadow_on", "off_after")


def verified_cycles(rows, by_seq, native):
    """Link cycle and DDS provenance without substituting a later snapshot."""
    output, longest, streak, previous = [], 0, 0, None
    for r in rows:
        seq = r["uart_cycle_sequence"]
        t = r["cycle_start_ns"]
        n = native[seq]
        if r["stock_cycle_start_ns"] != n["cycle_start_ns"] or not (
            t <= n["cycle_start_ns"] <= n["cycle_end_ns"] <= r["stock_return_ns"] <= r["cycle_end_ns"]
        ):
            raise ValueError(f"cycle {seq} does not match the original Force cycle trace")
        if r["source"] != "REAL_HARDWARE":
            raise ValueError("A08.2 requires the real Force stream")
        if previous is not None and seq <= previous:
            raise ValueError("Force cycle sequences must increase")
        packet = r["snapshot"]
        snapshot_seq = packet["shadow_sequence"] if packet is not None else None
        if packet is None:
            if r["valid"]:
                raise ValueError("valid Force row has no captured snapshot")
        else:
            match = by_seq.get(snapshot_seq)
            if match is None or packet != match["packet"] or not (
                match["receive_ns"] == r["snapshot_receive_ns"] <= r["snapshot_available_ns"] <= t
            ):
                raise ValueError(f"cycle {seq} has unverifiable snapshot provenance")
            reason = freshness(packet, t)
            if (r["reason"] != reason or r["valid"] != (reason is None)
                    or r["state_age_ns"] != t-packet["stamp_ns"]):
                raise ValueError(f"cycle {seq} disagrees with original freshness")
        streak = 0 if r["valid"] else 1 if previous is None or seq != previous+1 else streak+1
        longest = max(longest, streak)
        previous = seq
        output.append(dict(consume_ns=t, valid=r["valid"], reason=r["reason"],
                           snapshot_sequence=snapshot_seq))
    return output, longest


def choose_phases(rows, off_s, lo, hi, off_after_s=None):
    # Warmup and sidecar termination stay separate from the two OFF windows.
    groups = {name: [r for r in rows if r["experiment_phase"] == name
                     and r["force_phase"] == "stabilize"] for name in PHASES}
    for name, seconds in (("off_before",off_s),("off_after",off_s if off_after_s is None else off_after_s)):
        if groups[name]:
            end = groups[name][0]["cycle_start_ns"] + round(seconds*1e9)
            groups[name] = [r for r in groups[name] if r["cycle_start_ns"] < end]
    if any(not lo <= r["cycle_start_ns"] < hi for r in groups["shadow_on"]):
        raise ValueError("Force ON samples lie outside the observed window")
    return groups


def cycle_stats(rows, native_by_sequence, limits):
    timed = [dict(cycle_start_ns=r["cycle_start_ns"], cycle_end_ns=r["cycle_end_ns"],
                  force_sequence=r["uart_cycle_sequence"],
                  wake_lateness_ns=max(0, r["cycle_start_ns"]-r["expected_start_ns"])) for r in rows]
    timing = force_timing(timed, limits)
    timing["shadow_read_us"] = describe([r["snapshot_read_ns"]*1e-3 for r in rows
                                         if r["snapshot_read_ns"] is not None])
    timing["stock_work_ms"] = describe([
        (n["cycle_end_ns"]-n["cycle_start_ns"])*1e-6
        for r in rows for n in (native_by_sequence[r["uart_cycle_sequence"]],)])
    return timing


def charts(groups, summaries, out):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import numpy as np

    start = min(r["cycle_start_ns"] for rows in groups.values() for r in rows)
    rel = lambda ns: (ns-start)*1e-9
    fig, ax = plt.subplots(3, 1, sharex=True, figsize=(10, 7), layout="constrained")
    for name, rows in groups.items():
        ticks = [r["cycle_start_ns"] for r in rows]
        ax[0].plot([rel(t) for t in ticks[1:]], np.diff(ticks)*1e-6, ".", ms=2, label=name)
        ax[1].plot([rel(t) for t in ticks],
                   [(r["cycle_end_ns"]-t)*1e-6 for r, t in zip(rows, ticks)], ".", ms=2)
        valid = [r for r in rows if r["valid"]]
        ax[2].plot([rel(r["cycle_start_ns"]) for r in valid],
                   [(r["cycle_start_ns"]-r["snapshot"]["stamp_ns"])*1e-6 for r in valid], ".", ms=2)
    for axis, label in zip(ax, ("Cycle gap (ms)", "Force cycle work (ms)", "Valid CCSV age (ms)")):
        axis.set_ylabel(label)
        axis.grid(alpha=.25)
    ax[0].legend()
    ax[-1].set_xlabel("Seconds from first OFF cycle")
    fig.savefig(out/"force_timing_and_age.png", dpi=150)
    plt.close(fig)

    fig, axes = plt.subplots(2, 1, figsize=(10, 7), sharex=True, layout="constrained")
    for axis, name in zip(axes, ("force_cycle_start", "independent_50hz")):
        p = summaries[name]["prediction"]
        x = np.arange(7)
        groups = [p, *(p["by_axis"][str(i)] for i in range(1, 7))]
        for i, method in enumerate(METHODS):
            values = [g["methods"][method]["rmse_um"] for g in groups]
            axis.bar(x+(i-1)*.25, [np.nan if v is None else v for v in values], width=.24, label=method)
        axis.set(title=f'{name.replace("_", " ")} | n={p["common_axes"]}',
                 ylabel="Paired RMSE (µm)")
        axis.grid(alpha=.25, axis="y")
    axes[0].legend()
    axes[-1].set_xticks(np.arange(7), ["All", *"123456"])
    fig.savefig(out/"paired_rmse.png", dpi=150)
    plt.close(fig)


def analyze(session, out):
    import yaml

    plan = json.loads((session/"plan.json").read_text())
    obs = session/"observer"
    control = session/"force/control"
    health = json.loads((obs/"health.json").read_text())
    if (not health["completed_window"] or not health["writer"]["closed"]
            or health["writer"]["error"] or health["writer"]["dropped"]):
        raise ValueError("observer record is incomplete")
    lo, hi = health["measurement_start_ns"], health["measurement_end_ns"]
    rows = read(control/"a082_force_cycles.jsonl")
    recorder = json.loads((control/"a082_force_recording.json").read_text())
    if not recorder["closed"] or recorder["error"] or recorder["dropped"]:
        raise ValueError("Force snapshot record is incomplete")
    original, _ = force_cycles(control/"child_perf_cycles.jsonl", "hardware")
    native = {r["force_sequence"]: r for r in original}
    off_lengths = {"off_before":plan["off_seconds"],"off_after":plan.get("off_after_seconds",plan["off_seconds"])}
    groups = choose_phases(rows, off_lengths["off_before"], lo, hi, off_lengths["off_after"])
    if any(not data for data in groups.values()):
        raise ValueError("complete OFF/ON/OFF Force traces are required")
    snapshots = read(obs/"snapshots.jsonl")
    by_seq = {r["packet"]["shadow_sequence"]: r for r in snapshots}
    actual, longest = verified_cycles(groups["shadow_on"], by_seq, native)
    feedback = {}
    for row in read(obs/"feedback.jsonl"):
        feedback.setdefault(row["raw"]["uart_cycle_sequence"], row)
    independent = sorted(read(obs/"cycles.jsonl"), key=lambda r:r["consume_ns"])
    independent = [r for r in independent if lo <= r["consume_ns"] < hi]
    timeline = sorted(snapshots + [
        dict(receive_ns=r["receive_ns"], packet=None) for r in read(obs/"snapshot_error.jsonl")],
        key=lambda r:r["receive_ns"])
    comparison = Counter()
    for r, (_, packet, reason) in zip(actual, sample_grid(timeline, (r["consume_ns"] for r in actual))):
        comparison["cycles"] += 1
        comparison["same_validity"] += r["valid"] == (reason is None)
        comparison["same_snapshot"] += r["snapshot_sequence"] == (packet["shadow_sequence"] if packet else None)
    actuator = yaml.safe_load(DEFAULT_GEOMETRY.read_text())["actuator"]
    source = json.loads((control/"motion_child_report.json").read_text())
    summary = dict(evidence="REAL_FORCE_READ_ONLY_SHADOW", window_ns=[lo, hi],
                   force_exit=source["outcome"], mode0_exit_confirmed=source["all_mode0_exit_confirmed"],
                   force_max_consecutive_invalid=longest, observer_agreement_at_force_cutoff=dict(comparison),
                   timing={k: cycle_stats(v, native, (lo,hi) if k=="shadow_on" else (
                       v[0]["cycle_start_ns"], v[0]["cycle_start_ns"]+round(off_lengths[k]*1e9)))
                           for k,v in groups.items()})
    out.mkdir(parents=True, exist_ok=False)
    for name, ticks in (("force_cycle_start", actual), ("independent_50hz", independent)):
        metrics, pairs = score(ticks, snapshots, tuple(feedback.values()), actuator, lo, hi, {})
        stats = availability(ticks, by_seq)
        if name == "independent_50hz":
            stats["planned_cycles"] = health["planned_cycles"]
            stats["valid_fraction_of_planned"] = stats["valid"]/health["planned_cycles"]
        summary[name] = dict(availability=stats, prediction=metrics)
        csv_write(out/f"paired_{name}.csv", pairs, fields=list(pairs[0]) if pairs else [
            "axis","anchor_cycle","target_cycle","state_ns","consume_ns","target_rx_ns","target_ready_ns",
            "lead_from_consume_ms","q_meas_m",*(m+"_q_m" for m in METHODS)])
    csv_write(out/"force_off_on_off.csv", [
        dict(phase=name, force_sequence=r["uart_cycle_sequence"], start_ns=r["cycle_start_ns"],
             end_ns=r["cycle_end_ns"], wake_lateness_ns=max(0,r["cycle_start_ns"]-r["expected_start_ns"]),
             work_ms=(r["cycle_end_ns"]-r["cycle_start_ns"])*1e-6,
             snapshot_sequence=r["snapshot"]["shadow_sequence"] if r["snapshot"] else None,
             snapshot_age_ms=(r["cycle_start_ns"]-r["snapshot"]["stamp_ns"])*1e-6 if r["snapshot"] else None,
             snapshot_read_us=r["snapshot_read_ns"]*1e-3 if r["snapshot_read_ns"] is not None else None,
             valid=r["valid"] if name=="shadow_on" else None, invalid_reason=r["reason"])
        for name, data in groups.items() for r in data])
    (out/"summary.json").write_text(json.dumps(summary, indent=2, allow_nan=False)+"\n")
    charts(groups, summary, out)
    return summary


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    options = parser.parse_args()
    analyze(options.session, options.out)
