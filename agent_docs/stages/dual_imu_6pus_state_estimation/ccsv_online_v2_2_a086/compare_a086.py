"""Compare four predictors on the existing Force-cycle causal pairs by session."""

import argparse
import csv
import json
from pathlib import Path

import numpy as np


METHODS = ("encoder_cv", "dual_gyro", "ccsv", "ccsv_no_trans")
LABELS = ("Encoder CV", "Dual Gyro", "CCSV Full", "CCSV w/o Translation")
PHASES = ("static", "transition", "sustained", "recovery", "all")
CONTRASTS = (
    ("dual_gyro_vs_cv", "dual_gyro", "encoder_cv", "Dual Gyro vs CV"),
    ("adaptive_vs_gyro", "ccsv_no_trans", "dual_gyro", "CCSV w/o Translation vs Dual Gyro"),
    ("translation_only", "ccsv", "ccsv_no_trans", "Full vs w/o Translation"),
    ("full_vs_gyro", "ccsv", "dual_gyro", "Full vs Dual Gyro"),
    ("full_vs_cv", "ccsv", "encoder_cv", "Full vs CV"),
)


def read_csv(path):
    with path.open(newline="") as stream:
        return list(csv.DictReader(stream))


def write_csv(path, rows):
    with path.open("x", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def stats(errors):
    if not len(errors):
        return dict(rmse_um=None, mae_um=None, bias_um=None, p95_abs_um=None)
    return dict(rmse_um=float(np.sqrt(np.mean(errors ** 2))),
                mae_um=float(np.mean(np.abs(errors))), bias_um=float(np.mean(errors)),
                p95_abs_um=float(np.quantile(np.abs(errors), .95)))


def compare(session):
    rows = read_csv(session / "translation_ablation/paired_output_ablation.csv")
    prior_metrics = read_csv(session / "a085_analysis/segment_metrics.csv")
    source = json.loads((session / "a085_analysis/summary.json").read_text())
    known = {(r["segment"], r["axis"], r["method"]): r for r in prior_metrics}
    keys = {(r["target_cycle"], r["axis"]) for r in rows}
    if len(keys) != len(rows) or len(rows) != source["prediction"]["common_axes"]:
        raise ValueError(f"{session.name}: target-axis pairs differ from native scoring")
    for row in rows:
        state, consume, response, ready = (int(row[k]) for k in
            ("state_ns", "consume_ns", "target_rx_ns", "target_ready_ns"))
        if not state <= consume < response <= ready or not 1 <= int(row["axis"]) <= 6:
            raise ValueError(f"{session.name}: invalid target-axis causal order: {row}")
    error = np.array([[float(r[f"{m}_q_m"]) - float(r["q_meas_m"]) for m in METHODS]
                      for r in rows]).reshape(-1, len(METHODS)) * 1e6
    if not np.all(np.isfinite(error)):
        raise ValueError(f"{session.name}: nonfinite prediction error")
    phase = np.array([r["segment"] for r in rows])
    axis = np.array([r["axis"] for r in rows])
    w_trans = np.array([float(r["w_trans"]) for r in rows])
    metrics, gains = [], []
    for name in PHASES:
        phase_mask = np.ones(len(rows), dtype=bool) if name == "all" else phase == name
        for actuator in ("all", "1", "2", "3", "4", "5", "6"):
            selected = phase_mask if actuator == "all" else phase_mask & (axis == actuator)
            if name == "all":
                possible = sum(int(known.get((p, actuator, "ccsv"), {}).get("possible_axes", 0))
                               for p in PHASES[:-1])
            else:
                possible = int(known.get((name, actuator, "ccsv"), {}).get("possible_axes", 0))
            count = int(np.count_nonzero(selected))
            base = dict(session=session.name, segment=name, axis=actuator, common_axes=count,
                        possible_axes=possible, coverage=count / possible if possible else None)
            if count > possible:
                raise ValueError(f"{session.name}: matched pairs exceed recorded axes")
            scored = {method: stats(error[selected, i]) for i, method in enumerate(METHODS)}
            for method, values in scored.items():
                old = known.get((name, actuator, method))
                if old and (int(old["common_axes"]) != count or any(
                    (v is None and old[k] != "") or
                    (v is not None and not np.isclose(v, float(old[k]), atol=1e-9, rtol=1e-12))
                    for k, v in values.items()
                )):
                    raise ValueError(f"{session.name}: recomputed native metrics changed: {name}/{actuator}/{method}")
                metrics.append(dict(**base, method=method, **values))
            for key, candidate, baseline, _ in CONTRASTS:
                cand, ref = (scored[m]["rmse_um"] for m in (candidate, baseline))
                gains.append(dict(**base, contrast=key, w_trans_positive_axes=int(np.sum(w_trans[selected] > 0)),
                                  rmse_decrease_um=None if ref is None else ref - cand,
                                  rmse_decrease_pct=100 * (1 - cand / ref) if ref else None))
    return metrics, gains


def charts(out, metrics, gains):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    runs = list(dict.fromkeys(r["session"] for r in metrics))
    axes = ("all", "1", "2", "3", "4", "5", "6")
    for run in runs:
        fig, panels = plt.subplots(len(PHASES), 1, figsize=(10, 10), sharex=True, layout="constrained")
        for phase, ax in zip(PHASES, panels):
            selected = [r for r in metrics if r["session"] == run and r["segment"] == phase]
            count = next(r["common_axes"] for r in selected if r["axis"] == "all")
            for i, (method, label) in enumerate(zip(METHODS, LABELS)):
                values = {r["axis"]: r["rmse_um"] for r in selected if r["method"] == method}
                ax.bar(np.arange(len(axes)) + (i - 1.5)*.2,
                       [np.nan if values[a] is None else values[a] for a in axes], .19, label=label)
            ax.set(title=f"{phase}  |  {count:,} common axes", ylabel="RMSE (µm)")
            ax.grid(alpha=.2, axis="y")
            if not count:
                ax.text(.5, .5, "No paired samples", color=".4", ha="center", transform=ax.transAxes)
        panels[0].legend(ncol=4, fontsize=8, loc="upper right")
        panels[-1].set_xticks(range(len(axes)), ["Overall", *axes[1:]])
        fig.suptitle(run)
        fig.savefig(out / f"{run}_rmse.png", dpi=155)
        plt.close(fig)

    fig, panels = plt.subplots(3, 1, figsize=(11, 8), sharex=True, layout="constrained")
    for ax, (key, _, _, label) in zip(panels, CONTRASTS[:3]):
        width = .72 / len(runs)
        for i, run in enumerate(runs):
            selected = {r["segment"]: r["rmse_decrease_pct"] for r in gains
                        if r["session"] == run and r["axis"] == "all" and r["contrast"] == key}
            x = np.arange(len(PHASES)) + (i - (len(runs) - 1)/2) * width
            available = [(t, selected[p]) for t, p in zip(x, PHASES) if selected[p] is not None]
            ax.bar([t for t, _ in available], [v for _, v in available], width*.92, label=f"{i+1}  {run}")
            ax.scatter([t for t, v in available if v == 0], [0 for _, v in available if v == 0],
                       marker="_", color=f"C{i}", zorder=3)
        ax.axhline(0, color=".35", lw=.6)
        ax.set(title=label, ylabel="RMSE decrease (%)")
        ax.grid(alpha=.2, axis="y")
    panels[0].legend(fontsize=7, ncol=2)
    panels[-1].set_xticks(range(len(PHASES)), PHASES)
    fig.savefig(out / "algorithm_gains.png", dpi=170)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sessions", nargs="+", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    metrics, gains = [], []
    for session in args.sessions:
        run_metrics, run_gains = compare(session)
        metrics.extend(run_metrics)
        gains.extend(run_gains)
    args.out.mkdir(parents=True, exist_ok=False)
    write_csv(args.out / "four_method_metrics.csv", metrics)
    write_csv(args.out / "paired_gains.csv", gains)
    charts(args.out, metrics, gains)


if __name__ == "__main__":
    main()
