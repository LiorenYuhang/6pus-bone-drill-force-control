"""Grade the frozen A07 pair and summarize all methods on its common rows."""
from __future__ import annotations

import argparse
from collections import Counter, defaultdict
import csv
import json
from pathlib import Path

from replay_a07 import METHODS, PLAN, key, read_jsonl
from paired_acceptance import grade
import numpy as np

DISPLAY = ("Encoder CV", "Dual gyro", "Dual inertial", "Accel 0.25", "Accel 0.50",
           "Accel 0.75", "Legacy accel", "Offline CCSV", "Online 2.1 CCSV")


def write_csv(path, rows):
    with path.open("x", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def gap_bin(milliseconds):
    return ("<20", "20-<25", "25-<35", ">=35")[int(np.searchsorted([20, 25, 35], milliseconds, side="right"))]


def axis_horizon_bin(milliseconds):
    return ("<15", "15-<20", "20-<30", ">=30")[int(np.searchsorted([15, 20, 30], milliseconds, side="right"))]


def summary_rows(groups):
    for (split, group, axis), rows in sorted(groups.items(), key=lambda v: (v[0][0], v[0][1], str(v[0][2]))):
        errors = np.array([item[1] for item in rows])
        rmse = np.sqrt(np.mean(errors ** 2, axis=0))
        for i, method in enumerate(METHODS):
            err = errors[:, i]
            yield dict(split=split, group=group, axis=axis, method=method,
                       n=len(rows), sessions=len({item[0] for item in rows}), rmse_um=rmse[i],
                       mae_um=np.mean(np.abs(err)), bias_um=np.mean(err),
                       p95_abs_um=np.percentile(np.abs(err), 95),
                       gain_vs_cv_pct=100.0 * (1.0 - rmse[i] / rmse[0]) if rmse[0] else "",
                       gain_vs_dual_gyro_pct=100.0 * (1.0 - rmse[i] / rmse[1]) if rmse[1] else "")


def session_comparisons(metrics):
    indexed = {(r["split"], r["group"], r["method"]): r for r in metrics
               if r["axis"] == "all" and r["split"] in ("session", "session_motion", "session_gap", "session_axis_horizon")}
    subgroups = defaultdict(list)
    for split, group, method in indexed:
        if method == "online_ccsv":
            category = group.split("/", 1)[-1] if split != "session" else "all"
            subgroups[split, category].append(group)
    rng = np.random.default_rng(20261202)
    for (split, category), groups in sorted(subgroups.items()):
        for candidate in ("online_ccsv", "dual_inertial", "legacy_accel"):
            refs = tuple(m for m in METHODS if m != candidate) if candidate == "online_ccsv" else ("dual_gyro",)
            for control in refs:
                tested = np.array([indexed[split, g, candidate]["rmse_um"] for g in groups])
                base = np.array([indexed[split, g, control]["rmse_um"] for g in groups])
                delta = tested - base
                mean_control = np.mean(base)
                # Resample the session pairs, never the autocorrelated axis rows.
                ci = ("", "")
                if len(groups) > 1:
                    simulated = np.mean(delta[rng.integers(len(groups), size=(20000, len(groups)))], axis=1)
                    ci = np.percentile(simulated, [2.5, 97.5])
                yield dict(split=split, group=category, candidate=candidate, control=control, sessions=len(groups),
                           paired_axes=sum(indexed[split, g, candidate]["n"] for g in groups),
                           mean_candidate_rmse_um=np.mean(tested), mean_control_rmse_um=mean_control,
                           paired_delta_um=np.mean(delta), median_delta_um=np.median(delta),
                           descriptive_bootstrap_low_um=ci[0], descriptive_bootstrap_high_um=ci[1],
                           gain_pct=100.0 * (1.0 - np.mean(tested) / mean_control) if mean_control else "",
                           wins=int(np.sum(delta < -1e-9)), ties=int(np.sum(abs(delta) <= 1e-9)),
                           losses=int(np.sum(delta > 1e-9)), session_ids=",".join(groups))


def plots(path, metrics, comparisons):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    rows = {(r["split"], r["group"], r["axis"], r["method"]): r["rmse_um"] for r in metrics}
    sessions = sorted({g for s, g, ax, m in rows if s == "session"})
    palette = plt.get_cmap("tab10")
    fig, axs = plt.subplots(2, 1, figsize=(13, 10), layout="constrained")
    for i, (method, label) in enumerate(zip(METHODS, DISPLAY)):
        session_values = [rows["session", name, "all", method] for name in sessions]
        axs[0].plot(sessions, session_values, "o-", markersize=4, label=label, color=palette(i))
        values = [np.mean([rows["session", name, axis, method] for name in sessions]) for axis in range(1, 7)]
        axs[1].plot(range(1, 7), values, "o-", markersize=4, label=label, color=palette(i))
    axs[0].set(title="Held-out encoder prediction by session", ylabel="RMSE (µm)")
    axs[0].tick_params(axis="x", rotation=25)
    axs[0].legend(ncol=3, fontsize=9)
    axs[1].set(title="Equal-session mean RMSE by actuator", xlabel="Actuator", ylabel="RMSE (µm)", xticks=range(1, 7))
    for ax in axs:
        ax.grid(alpha=0.25)
    fig.savefig(path / "a07_overall_and_axes.png", dpi=160)
    plt.close(fig)

    fig, axs = plt.subplots(1, 2, figsize=(13, 5), layout="constrained")
    for ax, name, bins, title in [
        (axs[0], "session_motion", ["static_reference", "dynamic_reference"], "Reference motion class"),
        (axs[1], "session_gap", ["<20", "20-<25", "25-<35", ">=35"], "Encoder batch interval (ms)"),
    ]:
        for index, method in enumerate(("online_ccsv", "dual_inertial", "legacy_accel")):
            rv = [next((r for r in comparisons if r["split"] == name and r["group"] == b and
                        r["candidate"] == method and r["control"] == "dual_gyro"), None) for b in bins]
            ax.bar(np.arange(len(bins)) + (index - 1) * 0.24,
                   [np.nan if row is None else row["gain_pct"] for row in rv], width=0.22,
                   label=DISPLAY[METHODS.index(method)], color=palette(METHODS.index(method)))
        ax.set(title=title, ylabel="Equal-session RMSE improvement vs dual gyro (%)",
               xticks=np.arange(len(bins)), xticklabels=[b.replace("_reference", "") for b in bins])
        ax.set_yscale("symlog", linthresh=10)
        ax.axhline(0, color="black", linewidth=0.8)
        ax.grid(axis="y", alpha=0.25)
    axs[0].legend(fontsize=8)
    fig.savefig(path / "a07_gap_and_motion.png", dpi=160)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--replay", type=Path, required=True)
    parser.add_argument("--plan", type=Path, default=PLAN)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    frozen = read_jsonl(args.plan / "labels.jsonl")
    plan = {key(row): row for row in frozen}
    online, offline, capture = (read_jsonl(args.replay / (f + ".jsonl")) for f in ("online", "offline", "capture"))
    report = grade(frozen, online, offline, capture)
    args.out.mkdir(parents=True, exist_ok=False)
    (args.out / "frozen_grade.json").write_text(json.dumps(report, indent=2) + "\n")
    del capture

    online_index = {key(row): row for row in online}
    offline_index = {key(row): row for row in offline}
    matched = set()
    counts = defaultdict(Counter)
    groups = defaultdict(list)
    for row in read_jsonl(args.replay / "paired.jsonl"):
        k = key(row)
        label = plan[k]
        assert row["q_meas_m"] == label["q_meas_m"] and row["state_ns"] == label["state_ns"]
        assert k not in matched
        matched.add(k)
        predictions = row["predictions_m"]
        for method, index in (("online_ccsv", online_index), ("offline_ccsv", offline_index)):
            export = index[k]
            assert (method in predictions) == export["valid"]
            if export["valid"]:
                assert predictions[method] == export["q_pred_m"]
        run = row["run"]
        motion = row["motion"]
        gap = gap_bin((row["ready_ns"] - row["anchor_ns"]) * 1e-6)
        horizon = axis_horizon_bin((row["target_rx_ns"] - row["anchor_ns"]) * 1e-6)
        strata = [("session", run), ("pooled", "all"), ("motion", motion), ("gap", gap),
                  ("axis_horizon", horizon), ("session_motion", run + "/" + motion),
                  ("session_gap", run + "/" + gap), ("session_axis_horizon", run + "/" + horizon)]
        complete = set(predictions) == set(METHODS)
        for stratum in strata:
            counts[stratum]["planned"] += 1
            counts[stratum]["common"] += complete
        if not complete:
            continue
        err = np.array([(predictions[m] - label["q_meas_m"]) * 1e6 for m in METHODS])
        assert np.isfinite(err).all()
        for split, group in strata:
            groups[split, group, "all"].append((run, err))
            groups[split, group, row["axis"] + 1].append((run, err))
    assert matched == set(plan)
    for name, entry in report["cases"].items():
        assert entry["common"] == counts["session", name]["common"]
    metrics = list(summary_rows(groups))
    comparisons = list(session_comparisons(metrics))
    write_csv(args.out / "paired_metrics.csv", metrics)
    write_csv(args.out / "ten_session_metrics.csv", [row for row in metrics if row["split"] == "session"])
    write_csv(args.out / "paired_session_comparisons.csv", comparisons)
    write_csv(args.out / "coverage_by_stratum.csv", [
        dict(split=split, group=group, n_planned=c["planned"], n_common=c["common"],
             common_fraction=c["common"] / c["planned"])
        for (split, group), c in sorted(counts.items())])
    plots(args.out, metrics, comparisons)
    print("Frozen A07:", report["status"], "common:", counts["pooled", "all"]["common"], "/", len(plan))


if __name__ == "__main__":
    main()
