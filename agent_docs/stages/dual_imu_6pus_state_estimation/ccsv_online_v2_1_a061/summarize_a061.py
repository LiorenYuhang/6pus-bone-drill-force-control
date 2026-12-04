"""Summarize equal-duration ROS 2 trials and calculate latency by chain segment."""
import argparse
from collections import defaultdict
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

MODES = ("single", "multi", "process")
PROFILES = ("nominal", "load4", "pinned_nominal", "pinned_load4")
DISPLAY = ("Nominal", "4 CPU workers", "Pinned nominal", "Pinned 4 CPU workers")
CONTROL = {"single": "SingleThreadedExecutor", "multi": "MultiThreadedExecutor + state lock",
           "process": "SingleThreadedExecutor + encoder process"}


def milliseconds(report, name, key="p99"):
    return report["duration_ms"].get(name, {}).get(key)


def csv_file(path, rows):
    with path.open("x", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def summarize(out, runs):
    samples, transport, roles, tail = [], [], [], []
    for (mode, profile), path in runs.items():
        rep = json.loads((path / "report.json").read_text())
        probe = json.loads((path / "transport_report.json").read_text())
        w = json.loads((path / "window.json").read_text())
        duration = (w["end_ns"] - w["start_ns"]) * 1e-9
        metrics = rep["metrics"]
        row = dict(mode=mode, profile=profile, seconds=duration, status=rep["status"],
                   received_hz=metrics["output_received_hz"], max_gap_ms=metrics["gap_max_ms"],
                   boundary_max_gap_ms=metrics["boundary_inclusive_gap_max_ms"], gap_p99_ms=metrics["gap_p99_ms"],
                   min_packets_per_s=metrics["lowest_full_1s_outputs"],
                   invalid=metrics["invalid_nominal_packets"],
                   missing_sequence=metrics["missing_sequence"], duplicate_sequence=metrics["duplicate_sequences"],
                   nonmonotonic_state_stamp=metrics["nonmonotonic_state_stamp"],
                   state_to_receive_p99_ms=metrics["state_to_receive_p99_ms"],
                   source_base_hz=metrics["source_hz"]["base"], source_platform_hz=metrics["source_hz"]["platform"],
                   source_encoder_hz=metrics["source_hz"]["joint"],
                   base_callback_p99_ms=milliseconds(rep, "imu_callback/B"),
                   platform_callback_p99_ms=milliseconds(rep, "imu_callback/P"),
                   joint_callback_p99_ms=milliseconds(rep, "joint_callback"),
                   joint_callback_max_ms=milliseconds(rep, "joint_callback", "max"),
                   geometry_p99_ms=milliseconds(rep, "geometry"),
                   interval_p99_ms=milliseconds(rep, "interval_scoring"),
                   credibility_p99_ms=milliseconds(rep, "credibility"),
                   worker_p99_ms=milliseconds(rep, "encoder_worker"),
                   worker_max_ms=milliseconds(rep, "encoder_worker", "max"),
                   commit_p99_ms=milliseconds(rep, "encoder_commit"),
                   fusion_p99_ms=rep["reported_fusion_ms"]["p99"],
                   rmw_publish_p99_ms=milliseconds(rep, "rmw_publish"),
                   decode_p99_ms=rep["subscriber_decode_ms"]["p99"],
                   worker_pending_replacements=(probe["worker_health"] or {}).get("replaced_pending"),
                   worker_stale_results=(probe["worker_health"] or {}).get("rejected_too_late"),
                   failed_checks=",".join(key for key, ok in rep["checks"].items() if not ok))
        samples.append(row)
        for channel, segments in probe["timing"].items():
            for segment, values in segments.items():
                transport.append(dict(mode=mode, profile=profile, channel=channel, segment=segment, **values))
        with (path / "source.jsonl").open() as log:
            source = [json.loads(line) for line in log]
        tx_imu = {r["stamp_ros_ns"]: r[r["source"] + "_tx_ns"] for r in source
                  if r["source"] in ("base", "platform") and r["stamp_ros_ns"] is not None}
        tx_joint = {r["cycle"]: r["joint_tx_ns"] for r in source if r["source"] == "joint" and r["joint_tx_ns"] is not None}
        delays = defaultdict(list)
        with (path / "callbacks.jsonl").open() as log:
            for r in map(json.loads, log):
                if not w["start_ns"] <= r["start_ns"] < w["end_ns"]:
                    continue
                if r["kind"] == "imu_callback" and (sent := tx_imu.get(r["header_ns"])) is not None:
                    delays[r["side"]].append((r["start_ns"] - sent) * 1e-6)
                elif r["kind"] == "joint_callback" and (sent := tx_joint.get(r["cycle"])) is not None:
                    delays["encoder"].append((r["start_ns"] - sent) * 1e-6)
        for channel, values in delays.items():
            transport.append(dict(mode=mode, profile=profile, channel=channel, segment="source_send_to_callback_ms",
                                  count=len(values), p50=np.percentile(values, 50),
                                  p99=np.percentile(values, 99), max=max(values)))
        for channel, values in rep["source_schedule_delay_ms"].items():
            transport.append(dict(mode=mode, profile=profile, channel=channel, segment="source_schedule_delay_ms", **values))
        for name, values in probe["encoder_worker_chain"].items():
            transport.append(dict(mode=mode, profile=profile, channel="worker", segment=name, **values))
        for role, values in rep["process_cpu"].items():
            roles.append(dict(mode=mode, profile=profile, role=role, percent_one_logical_core=values["cpu_percent"],
                              voluntary_switches=values["voluntary_switches"],
                              involuntary_switches=values["involuntary_switches"]))
        if probe["worker_health"]:
            with (path / "callbacks.jsonl").open() as log:
                events = (json.loads(line) for line in log)
                cpu = sum(r["thread_cpu_ns"] for r in events
                          if r["kind"] == "encoder_worker" and w["start_ns"] <= r["start_ns"] < w["end_ns"])
            roles.append(dict(mode=mode, profile=profile, role="encoder_worker_measured_compute",
                              percent_one_logical_core=cpu / (duration*1e9) * 100,
                              voluntary_switches=None, involuntary_switches=None))

        with (path / "received_with_transport.csv").open() as sample:
            by_receive = {int(r["receive_ns"]): r for r in csv.DictReader(sample)}
        for gap in rep["longest_gaps"]:
            end = by_receive.get(gap["end_ns"], {})
            def delta(a, b):
                return (int(a) - int(b)) * 1e-6 if a and b else None
            received_ns = end.get("rmw_received_realtime_ns")
            received_mono = (int(received_ns) - int(end["ros_clock_offset_ns"])) if received_ns else None
            tail.append(dict(mode=mode, profile=profile, gap_ms=gap["gap_ms"],
                             gap_start_ns=gap["start_ns"], gap_end_ns=gap["end_ns"],
                             new_base_inside=gap["source_tx"]["base"], publishes_inside=gap["published_in_gap"],
                             receiving_pub_to_dds_ms=delta(received_ns, end.get("rmw_source_realtime_ns")),
                             receiving_dds_to_ready_ms=delta(end.get("executor_ready_ns"), received_mono),
                             receiving_ready_to_take_ms=delta(end.get("take_start_ns"), end.get("executor_ready_ns")),
                             joint_callback_max_ms=gap["nearby_max_ms"].get("joint_callback"),
                             encoder_worker_max_ms=gap["nearby_max_ms"].get("encoder_worker")))
    csv_file(out / "a061_matrix.csv", samples)
    csv_file(out / "a061_transport.csv", transport)
    csv_file(out / "a061_process_cpu.csv", roles)
    csv_file(out / "a061_tail_intervals.csv", tail)
    return samples


def plots(out, samples):
    indexed = {(r["mode"], r["profile"]): r for r in samples}
    figure, axes = plt.subplots(2, 2, figsize=(13, 8), layout="constrained")
    for index, (field, label, limit) in enumerate((
        ("received_hz", "Independent receive rate (Hz)", 198),
        ("max_gap_ms", "Maximum receive gap (ms)", 20),
        ("gap_p99_ms", "Receive gap P99 (ms)", 10),
        ("min_packets_per_s", "Fewest packets in a complete second", 195)
    )):
        ax = axes.flat[index]
        for m, mode in enumerate(MODES):
            values = [indexed[mode, p][field] for p in PROFILES]
            ax.bar(np.arange(len(PROFILES)) + (m - 1) * 0.23, values, width=0.22, label=CONTROL[mode])
            for x, v in zip(np.arange(len(PROFILES)) + (m - 1) * 0.23, values):
                ax.annotate(f"{v:.1f}", (x, v), xytext=(0, 3), textcoords="offset points", ha="center", fontsize=7)
        if field in ("max_gap_ms", "gap_p99_ms"):
            ax.set_yscale("symlog", linthresh=limit)
        ax.axhline(limit, linestyle="--", color="black", linewidth=1)
        ax.set(xticks=np.arange(len(PROFILES)), xticklabels=DISPLAY, ylabel=label)
        if field == "received_hz":
            ax.set_ylim(0, 235)
            ax.axhline(202, linestyle="--", color="black", linewidth=1)
        if field == "min_packets_per_s":
            ax.set_ylim(0, 212)
        ax.grid(axis="y", alpha=0.25)
    axes[0, 0].legend(fontsize=8, loc="upper center", frameon=False)
    figure.savefig(out / "a061_architecture_comparison.png", dpi=160)
    plt.close(figure)


def load_delivery(out, runs):
    figure, (rate_ax, gap_ax) = plt.subplots(2, 1, figsize=(11, 6), sharex=True, layout="constrained")
    for mode, color in (("single", "#38598b"), ("process", "#c8553d")):
        run = runs[mode, "load4"]
        window = json.loads((run / "window.json").read_text())
        with (run / "received.csv").open() as source:
            stamps = np.array([int(r["receive_ns"]) for r in csv.DictReader(source)], dtype=np.int64)
        seconds = (stamps - window["start_ns"]) * 1e-9
        bins = np.arange((window["end_ns"] - window["start_ns"]) // 1_000_000_000 + 1)
        per_second = np.histogram(seconds, bins=bins)[0]
        rate_ax.stairs(per_second, bins, color=color, label=CONTROL[mode])
        gap_ms = np.diff(stamps) * 1e-6
        gap_ax.plot(seconds[1:], gap_ms, color=color, alpha=0.55, linewidth=0.6)
        at = np.argmax(gap_ms)
        gap_ax.scatter(seconds[at+1], gap_ms[at], color=color, zorder=3)
        gap_ax.annotate(f"{gap_ms[at]:.2f} ms", (seconds[at+1], gap_ms[at]), xytext=(4, 5),
                        textcoords="offset points", color=color)
    rate_ax.axhline(195, color="black", linestyle="--", linewidth=1)
    rate_ax.set(ylabel="Independent receive packets / s", title="Four CPU workers, no affinity")
    rate_ax.legend(loc="lower right", fontsize=9)
    gap_ax.axhline(20, color="black", linestyle="--", linewidth=1)
    gap_ax.set(ylabel="Inter-arrival gap (ms)", xlabel="Time in the fixed measurement window (s)")
    for ax in (rate_ax, gap_ax):
        ax.grid(alpha=0.25)
    figure.savefig(out / "a061_load_delivery.png", dpi=160)
    plt.close(figure)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--runs", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    paths = {(m, p): args.runs / f"trial_{m}_{p}" for m in MODES for p in PROFILES}
    args.out.mkdir(parents=True, exist_ok=False)
    samples = summarize(args.out, paths)
    if len({row["seconds"] for row in samples}) != 1:
        raise RuntimeError("architecture comparison must use equal windows")
    plots(args.out, samples)
    load_delivery(args.out, paths)


if __name__ == "__main__":
    main()
