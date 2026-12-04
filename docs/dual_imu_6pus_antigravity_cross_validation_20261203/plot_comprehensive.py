"""Generate Figure 4: Comprehensive cross-session, per-axis, and per-phase algorithm comparison."""
from __future__ import annotations

import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

HERE = Path(__file__).resolve().parent


def read_csv(path: Path) -> list[dict]:
    with path.open("r", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def main() -> None:
    metrics = read_csv(HERE / "metrics_by_session_phase_axis.csv")
    gains = read_csv(HERE / "paired_gains_summary.csv")

    fig, axes = plt.subplots(2, 2, figsize=(13.5, 9.0), layout="constrained")

    # (0,0) Session-level sustained & static RMSE across 4 methods
    sessions_lbl = [("A085", "sustained", "A085\nSustained"),
                    ("A086_3", "sustained", "A086_3\nSustained"),
                    ("A086_1", "sustained", "A086_1\nSustained"),
                    ("A086_2", "static", "A086_2\nStatic")]
    methods = [("encoder_cv", "Encoder CV"), ("dual_gyro", "Dual Gyro"), ("ccsv", "CCSV Full")]
    x = np.arange(len(sessions_lbl))
    w = 0.25
    for j, (mkey, mname) in enumerate(methods):
        vals = []
        for s, ph, _ in sessions_lbl:
            r = [float(row["rmse_um"]) for row in metrics
                 if row["session"] == s and row["phase"] == ph and row["axis"] == "all" and row["method"] == mkey]
            vals.append(r[0] if r else 0.0)
        axes[0, 0].bar(x + (j - 1) * w, vals, w, label=mname)
    axes[0, 0].set_xticks(x)
    axes[0, 0].set_xticklabels([t[2] for t in sessions_lbl])
    axes[0, 0].set_ylabel("6-Axis Prediction RMSE (µm)")
    axes[0, 0].set_title("Cross-Session Prediction RMSE (Causal Common Pairs)")
    axes[0, 0].legend(fontsize=8)
    axes[0, 0].grid(axis="y", alpha=0.3)

    # (0,1) Relative improvement (%) over Encoder CV and Dual Gyro
    sust_gains = [g for g in gains if g["phase"] == "sustained"]
    xg = np.arange(len(sust_gains))
    w2 = 0.26
    axes[0, 1].bar(xg - w2, [float(g["gyro_vs_cv_pct"]) for g in sust_gains], w2, label="Dual Gyro vs CV")
    axes[0, 1].bar(xg, [float(g["ccsv_vs_cv_pct"]) for g in sust_gains], w2, label="CCSV Full vs CV")
    axes[0, 1].bar(xg + w2, [float(g["ccsv_vs_gyro_pct"]) for g in sust_gains], w2, label="CCSV Full vs Dual Gyro")
    axes[0, 1].axhline(0.0, color="k", lw=0.8)
    axes[0, 1].set_xticks(xg)
    axes[0, 1].set_xticklabels([g["session"] for g in sust_gains])
    axes[0, 1].set_ylabel("RMSE Reduction (%)")
    axes[0, 1].set_title("Relative Improvement in Sustained Motion (%)")
    axes[0, 1].legend(fontsize=8)
    axes[0, 1].grid(axis="y", alpha=0.3)

    # (1,0) Per-axis RMSE in A085 sustained
    ax_ids = ["1", "2", "3", "4", "5", "6"]
    xa = np.arange(6)
    for j, (mkey, mname) in enumerate(methods):
        vals = [
            float([row["rmse_um"] for row in metrics
                   if row["session"] == "A085" and row["phase"] == "sustained" and row["axis"] == a and row["method"] == mkey][0])
            for a in ax_ids
        ]
        axes[1, 0].bar(xa + (j - 1) * w, vals, w, label=mname)
    axes[1, 0].set_xticks(xa)
    axes[1, 0].set_xticklabels([f"Axis {a}" for a in ax_ids])
    axes[1, 0].set_ylabel("RMSE (µm)")
    axes[1, 0].set_title("A085 Sustained Per-Axis RMSE (n=2,576)")
    axes[1, 0].legend(fontsize=8)
    axes[1, 0].grid(axis="y", alpha=0.3)

    # (1,1) Per-axis RMSE in A086_3 sustained
    for j, (mkey, mname) in enumerate(methods):
        vals = [
            float([row["rmse_um"] for row in metrics
                   if row["session"] == "A086_3" and row["phase"] == "sustained" and row["axis"] == a and row["method"] == mkey][0])
            for a in ax_ids
        ]
        axes[1, 1].bar(xa + (j - 1) * w, vals, w, label=mname)
    axes[1, 1].set_xticks(xa)
    axes[1, 1].set_xticklabels([f"Axis {a}" for a in ax_ids])
    axes[1, 1].set_ylabel("RMSE (µm)")
    axes[1, 1].set_title("A086_3 Sustained Per-Axis RMSE (n=2,074)")
    axes[1, 1].legend(fontsize=8)
    axes[1, 1].grid(axis="y", alpha=0.3)

    fig.savefig(HERE / "fig4_comprehensive_comparison.png", dpi=160)
    plt.close(fig)
    print("Saved fig4_comprehensive_comparison.png")


if __name__ == "__main__":
    main()
