"""Align received Shadow snapshots to actual Force PID cycle entries and score causally."""
from collections import Counter
from pathlib import Path
import json
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.with_name("ccsv_online_v2_2_a08")))
from analyze import csv_write, describe, pair, read, sample_grid, statistics
from protocol import METHODS, freshness


def force_cycles(path, session_source):
    """Read the existing Mode-3 child PID trace, never UART or reference ticks."""
    if path is None or not path.is_file():
        return [], None
    if path.name not in {"child_perf_cycles.jsonl", "tracking.jsonl"}:
        raise ValueError("use the Force child's child_perf_cycles.jsonl or tracking.jsonl")
    tracking = path.name == "tracking.jsonl"
    rows = []
    with path.open() as file:
        for line in file:
            # A still-running controller can append the remainder later.
            if not line.endswith("\n"):
                break
            row = json.loads(line)
            if tracking:
                wanted = "MOCK" if session_source == "mock" else "REAL_HARDWARE"
                if row.get("source") != wanted:
                    raise ValueError(f"Force tracking source must be {wanted}")
                start = row["target_timestamp_ns"]
                end = start + round(row["cycle_ms"] * 1e6)
            else:
                start, end = row["cycle_start_ns"], row["cycle_end_ns"]
            seq = row["uart_cycle_sequence"]
            if not all(type(value) is int for value in (start, end, seq)) or not 0 < start <= end:
                raise ValueError("invalid Force PID cycle record")
            if rows and (start <= rows[-1]["cycle_start_ns"] or seq <= rows[-1]["force_sequence"]):
                raise ValueError("Force trace must contain one ordered run, with unique cycle sequences")
            rows.append(dict(cycle_start_ns=start, cycle_end_ns=end, force_sequence=seq,
                             pid_input_cycle_seq=row.get("pid_input_cycle_seq"),
                             wake_lateness_ns=row.get("wake_lateness_ns")))
    return rows, "tracking_cycle_ms" if tracking else "child_perf_callback"


def force_timing(rows, limits):
    start, end = limits
    data = [row for row in rows if start <= row["cycle_start_ns"] < end]
    gaps = [(b["cycle_start_ns"] - a["cycle_start_ns"]) * 1e-6 for a, b in zip(data, data[1:])]
    work = [(row["cycle_end_ns"] - row["cycle_start_ns"]) * 1e-6 for row in data]
    wakes = [row["wake_lateness_ns"] * 1e-6 for row in data if row["wake_lateness_ns"] is not None]
    return dict(ticks=len(data), window_s=(end-start)*1e-9,
                first_to_last_hz=(len(data)-1)/(sum(gaps)*1e-3) if gaps else None,
                first_tick_from_window_start_ms=(data[0]["cycle_start_ns"]-start)*1e-6 if data else None,
                window_end_from_last_tick_ms=(end-data[-1]["cycle_start_ns"])*1e-6 if data else None,
                sequence_missing=sum(b["force_sequence"]-a["force_sequence"]-1
                                     for a, b in zip(data, data[1:])),
                gap_ms=describe(gaps), work_ms=describe(work),
                wake_lateness_ms=describe(wakes))


def align_force(rows, timeline):
    ticks = (row["cycle_start_ns"] for row in rows)
    return [
        dict(**row, consume_ns=tick, valid=reason is None, reason=reason,
             snapshot_sequence=packet["shadow_sequence"] if packet else None)
        for row, (tick, packet, reason) in zip(rows, sample_grid(timeline, ticks))
    ]


def score(reads, snapshots, feedback, config, lo, hi, sections):
    rows = [row for row in pair(reads, snapshots, feedback, config, hi) if lo <= row["target_rx_ns"]]
    possible = [
        (raw["uart_cycle_sequence"], axis+1, stamp)
        for record in feedback for raw in (record["raw"],)
        if len(raw["per_axis_rx_done_monotonic_ns"]) == 6 and not any(raw["fault_codes"])
        and 0 < min(raw["per_axis_rx_done_monotonic_ns"])
        and max(raw["per_axis_rx_done_monotonic_ns"]) <= record["monotonic_ns"]
        for axis, stamp in enumerate(raw["per_axis_rx_done_monotonic_ns"]) if lo <= stamp < hi
    ]
    by_axis = {}
    for axis in range(1, 7):
        by_axis[str(axis)] = statistics([row for row in rows if row["axis"] == axis])
    stats = statistics(rows)
    stats.update(status="AVAILABLE" if rows else "NO_CAUSAL_PAIR",
                 recorded_nonfaulted_axes=len(possible),
                 coverage=len(rows)/len(possible) if possible else None, by_axis=by_axis)
    stats["segments"] = {}
    for label, windows in sections.items():
        inside = lambda t: any(a <= t < b for a, b in windows)
        picked = [row for row in rows if inside(row["target_rx_ns"])]
        denom = sum(inside(stamp) for _, _, stamp in possible)
        stats["segments"][label] = dict(**statistics(picked), recorded_nonfaulted_axes=denom,
                                        coverage=len(picked)/denom if denom else None)
    return stats, rows


def availability(reads, by_seq):
    valid = [row for row in reads if row["valid"]]
    return dict(cycles=len(reads), valid=len(valid), valid_fraction=len(valid)/len(reads) if reads else None,
                state_age_ms=describe([(r["consume_ns"] - by_seq[r["snapshot_sequence"]]["packet"]["stamp_ns"])
                                       * 1e-6 for r in valid]),
                invalid_reasons=dict(Counter(row["reason"] for row in reads if not row["valid"])))


def force_table(rows, by_seq, pairs, feedback):
    targets = {(row["consume_ns"], row["axis"]): row for row in pairs}
    for row in rows:
        # Lookup uses the original observer's recorded availability, not the
        # time at which a Force tracking row was flushed to disk.
        snap = by_seq.get(row["snapshot_sequence"])
        p = snap["packet"] if snap else {}
        t = row["consume_ns"]
        methods = p.get("methods") or {}
        target = feedback.get(p["encoder_cycle"]+1, {}).get("raw", {}) if snap else {}
        axis_rx = target.get("per_axis_rx_done_monotonic_ns", [])
        yield dict(**row, snapshot_receive_ns=snap["receive_ns"] if snap else None,
                   snapshot_state_ns=p.get("stamp_ns"),
                   state_age_ms=(t-p["stamp_ns"])*1e-6 if snap else None,
                   encoder_anchor_cycle=p.get("encoder_cycle"), encoder_anchor_ns=p.get("anchor_ns"),
                   base_source_ns=p.get("imu_source_ns", {}).get("B"),
                   platform_source_ns=p.get("imu_source_ns", {}).get("P"),
                   **{f"{method}_axis_{i}_m": methods[method]["q_pred_m"][i-1] if method in methods else None
                      for method in METHODS for i in range(1, 7)},
                   **{f"next_axis_{i}_rx_ns": axis_rx[i-1] if len(axis_rx) == 6 else None
                      for i in range(1, 7)},
                   **{f"next_axis_{i}_lead_ms": (axis_rx[i-1]-t)*1e-6 if len(axis_rx) == 6 else None
                      for i in range(1, 7)},
                   **{f"target_axis_{i}_rx_ns": targets.get((t, i), {}).get("target_rx_ns")
                      for i in range(1, 7)},
                   **{f"target_axis_{i}_lead_ms": targets.get((t, i), {}).get("lead_from_consume_ms")
                      for i in range(1, 7)})


def analyze(session, out, trace=None, dynamic=()):
    config = json.loads((session / "session.json").read_text())
    obs = session / "observer"
    health = json.loads((obs / "health.json").read_text())
    lo, hi = (health[k] for k in ("measurement_start_ns", "measurement_end_ns"))
    sections = {"dynamic": [(lo+round(a*1e9), lo+round(b*1e9)) for a, b in dynamic]} if dynamic else {}
    if any(not lo <= a < b <= hi for windows in sections.values() for a, b in windows):
        raise ValueError("dynamic segments must lie inside the observation window")
    snapshots = read(obs / "snapshots.jsonl")
    by_seq = {row["packet"]["shadow_sequence"]: row for row in snapshots}
    timeline = sorted(snapshots + [
        dict(receive_ns=row["receive_ns"], packet=None) for row in read(obs / "snapshot_error.jsonl")
    ], key=lambda row: row["receive_ns"])
    feedback = {}
    for row in read(obs / "feedback.jsonl"):
        feedback.setdefault(row["raw"]["uart_cycle_sequence"], row)
    force, timing_kind = force_cycles(trace, config["source"])
    in_window = [row for row in force if lo <= row["cycle_start_ns"] < hi]
    aligned = align_force(in_window, timeline)
    branch = {
        "independent_50hz": sorted(read(obs / "cycles.jsonl"), key=lambda row: row["consume_ns"]),
        "snapshot_at_receipt": [
            dict(consume_ns=r["receive_ns"], snapshot_sequence=r["packet"]["shadow_sequence"],
                 valid=(reason := freshness(r["packet"], r["receive_ns"])) is None, reason=reason)
            for r in snapshots if lo <= r["receive_ns"] < hi
        ],
        "force_cycle_start": aligned,
    }
    timing = {name: force_timing(force, limits) for name, limits in (
        ("off_before", config.get("off_before_ns", [lo, lo])),
        ("shadow_on", [lo, hi]), ("off_after", config.get("off_after_ns", [hi, hi])))}
    estimator = json.loads((session / "estimator" / "health.json").read_text())
    report = dict(
        source=config["source"], window_ns=[lo, hi], completed_window=health["completed_window"],
        force=dict(status="ALIGNED_READ_ONLY" if aligned else "UNAVAILABLE",
                   trace=str(trace) if trace else None, timing_source=timing_kind, timing=timing),
        raw_imu={side: sum(lo <= r["receive_ns"] < hi for r in read(obs / f"imu_{side}.jsonl"))
                 for side in ("base", "platform")},
        shadow_hardware_write_count=estimator["hardware_write_count"] + health["hardware_write_count"])
    out.mkdir(parents=True, exist_ok=False)
    for name, reads in branch.items():
        counts = availability(reads, by_seq)
        metrics, rows = score(reads, snapshots, tuple(feedback.values()), config["actuator"], lo, hi, sections)
        if not reads and name == "force_cycle_start":
            metrics["status"] = "UNAVAILABLE"
            metrics["coverage"] = None
        report[name] = dict(availability=counts, prediction=metrics)
        csv_write(out / f"paired_{name}.csv", rows, fields=list(rows[0]) if rows else [
            "axis", "anchor_cycle", "target_cycle", "state_ns", "consume_ns", "target_rx_ns",
            "target_ready_ns", "lead_from_consume_ms", "q_meas_m", *(k+"_q_m" for k in METHODS)])
        if name == "force_cycle_start":
            csv_write(out / "force_aligned_cycles.csv", list(force_table(aligned, by_seq, rows, feedback)))
    independent = report["independent_50hz"]["availability"]
    independent["planned_cycles"] = health["planned_cycles"]
    independent["valid_fraction_of_planned"] = independent["valid"]/health["planned_cycles"]
    with (out / "summary.json").open("x") as file:
        json.dump(report, file, indent=2, allow_nan=False)
        file.write("\n")
    return report


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--force-trace", type=Path)
    parser.add_argument("--dynamic", action="append", default=[], metavar="START:END",
                        help="mark one interval in seconds from the observation start")
    args = parser.parse_args()
    trace = args.force_trace
    if trace is None:
        saved = json.loads((args.session / "session.json").read_text()).get("force_trace")
        trace = Path(saved) if saved else None
    analyze(args.session, args.out, trace, [tuple(map(float, x.split(":"))) for x in args.dynamic])
