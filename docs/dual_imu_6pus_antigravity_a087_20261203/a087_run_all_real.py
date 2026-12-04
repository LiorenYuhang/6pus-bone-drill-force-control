"""Run frozen a087_analyze on all 5 real A08.7 hardware sessions and generate plots."""
from __future__ import annotations

from concurrent.futures import ProcessPoolExecutor
import csv
from pathlib import Path
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

HERE = Path(__file__).resolve().parent
AUDIT_DIR = HERE.parent / "dual_imu_6pus_antigravity_v3_1_audit_20261203"
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(AUDIT_DIR))

import audit_common  # noqa: E402
import a087_analyze  # noqa: E402

A087_SESSIONS = {
    "A087_static": "ccsv_a087_run1_static_20261203_133730",
    "A087_dyn1": "ccsv_a087_run2_dyn1b_20261203_133950",
    "A087_dyn2": "ccsv_a087_run3_dyn2_20261203_134050",
    "A087_dyn3": "ccsv_a087_run4_dyn3_20261203_134155",
    "A087_basepush": "ccsv_a087_run5_basepush_20261203_134300",
}

audit_common.SESSIONS.update(A087_SESSIONS)
a087_analyze.SESSIONS.update(A087_SESSIONS)


def _eval_one(sname: str):
    audit_common.SESSIONS.update(A087_SESSIONS)
    a087_analyze.SESSIONS.update(A087_SESSIONS)
    return a087_analyze.evaluate_session(sname)


def main() -> None:
    snames = list(A087_SESSIONS.keys())
    with ProcessPoolExecutor(max_workers=5) as ex:
        res_list = list(ex.map(_eval_one, snames))

    all_slider, all_fk = [], []
    for sr, fr in res_list:
        all_slider.extend(sr)
        all_fk.extend(fr)

    with (HERE / "a087_real_slider_metrics.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(all_slider[0].keys()))
        w.writeheader()
        w.writerows(all_slider)

    with (HERE / "a087_real_fk_pose_reference.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(all_fk[0].keys()))
        w.writeheader()
        w.writerows(all_fk)

    print("=== A08.7 Real Hardware 6-Axis Slider Prediction ===")
    for r in all_slider:
        if r["phase"] in ("sustained", "static", "all"):
            print(f"  {r['session']:13s} {r['phase']:9s} (blk={r['n_blocks']:2d}, neff={r['n_eff_blocks']:5.2f}) {r['method']:12s}: RMSE={r['rmse_um']:7.3f} (MAE={r['mae_um']:6.2f}, Bias={r['bias_um']:+6.2f}, P95={r['p95_um']:6.2f}) | /CV={r['gain_vs_cv_pct']:+6.2f}% {r['ci95_vs_cv']} | /Gyro={r['gain_vs_gyro_pct']:+5.2f}% {r['ci95_vs_gyro']}")

    print("\n=== A08.7 Real Hardware 6-DOF FK Pose Reference (Kinematic Reference Only) ===")
    for r in all_fk:
        if r["phase"] in ("sustained", "static", "all"):
            print(f"  {r['session']:13s} {r['phase']:9s} {r['method']:12s}: Pos3D={r['pos_3d_rmse_mm']:.4f}mm (x={r['x_mm']},y={r['y_mm']},z={r['z_mm']}), Rot3D={r['rot_3d_rmse_mrad']:.4f}mrad")

    # Plot Figure 1: Slider RMSE across 5 runs
    fig, axes = plt.subplots(1, 2, figsize=(13.5, 5.2), layout="constrained")
    methods = ("encoder_cv", "dual_gyro", "platform_acc", "v32_adaptive")
    mlbls = ("Encoder CV", "Dual Gyro", "Platform Acc", "V3.2 Adaptive")
    run_cfg = [
        ("A087_static", "static", "Static"),
        ("A087_dyn1", "sustained", "Dyn 1"),
        ("A087_dyn2", "sustained", "Dyn 2"),
        ("A087_dyn3", "sustained", "Dyn 3"),
        ("A087_basepush", "all", "Base Push"),
    ]
    x = np.arange(len(run_cfg))
    w = 0.2
    for j, (m, ml) in enumerate(zip(methods, mlbls)):
        vals = [float([r["rmse_um"] for r in all_slider if r["session"] == s and r["phase"] == ph and r["method"] == m][0]) for s, ph, _ in run_cfg]
        axes[0].bar(x + (j - 1.5) * w, vals, w, label=ml)
    axes[0].set_xticks(x)
    axes[0].set_xticklabels([t[2] for t in run_cfg])
    axes[0].set_ylabel("6-Axis Prediction RMSE (µm)")
    axes[0].set_title("A08.7 Real Hardware: 6-Axis Slider Prediction RMSE")
    axes[0].legend(fontsize=8)
    axes[0].grid(axis="y", alpha=0.3)

    # Right panel: Gain vs Encoder CV (%) with 95% CI
    for j, (m, ml) in enumerate(zip(methods[1:], mlbls[1:])):
        pts, elo, ehi = [], [], []
        for s, ph, _ in run_cfg:
            r = [row for row in all_slider if row["session"] == s and row["phase"] == ph and row["method"] == m][0]
            pt = float(r["gain_vs_cv_pct"])
            lo, hi = [float(v) for v in r["ci95_vs_cv"].strip("[]").split(",")]
            pts.append(pt)
            elo.append(max(0.0, pt - lo))
            ehi.append(max(0.0, hi - pt))
        axes[1].errorbar(x + (j - 1.0) * 0.18, pts, yerr=[elo, ehi], fmt="o", capsize=4, label=ml)
    axes[1].axhline(0.0, color="k", ls="--", lw=1.0)
    axes[1].set_xticks(x)
    axes[1].set_xticklabels([t[2] for t in run_cfg])
    axes[1].set_ylabel("RMSE Reduction vs Encoder CV (%)")
    axes[1].set_title("A08.7 Gain vs Encoder CV (Stationary Bootstrap 95% CI)")
    axes[1].legend(fontsize=8)
    axes[1].grid(alpha=0.3)

    fig.savefig(HERE / "a087_fig1_slider_results.png", dpi=160)
    plt.close(fig)

    # Plot Figure 2: 6-DOF FK Pose Reference (Pos3D & Rot3D)
    fig, axes = plt.subplots(1, 2, figsize=(13.0, 4.8), layout="constrained")
    for j, (m, ml) in enumerate(zip(methods, mlbls)):
        pvals = [float([r["pos_3d_rmse_mm"] for r in all_fk if r["session"] == s and r["phase"] == ph and r["method"] == m][0]) for s, ph, _ in run_cfg]
        rvals = [float([r["rot_3d_rmse_mrad"] for r in all_fk if r["session"] == s and r["phase"] == ph and r["method"] == m][0]) for s, ph, _ in run_cfg]
        axes[0].bar(x + (j - 1.5) * w, pvals, w, label=ml)
        axes[1].bar(x + (j - 1.5) * w, rvals, w, label=ml)
    for ax, ttl, yl in ((axes[0], "6-DOF FK Reference: 3D Position RMSE", "Position RMSE (mm)"), (axes[1], "6-DOF FK Reference: 3D Rotation RMSE", "Rotation RMSE (mrad)")):
        ax.set_xticks(x)
        ax.set_xticklabels([t[2] for t in run_cfg])
        ax.set_ylabel(yl)
        ax.set_title(ttl)
        ax.legend(fontsize=8)
        ax.grid(axis="y", alpha=0.3)
    fig.savefig(HERE / "a087_fig2_fk_pose_reference.png", dpi=160)
    plt.close(fig)
    print("Saved a087_fig1_slider_results.png and a087_fig2_fk_pose_reference.png")


if __name__ == "__main__":
    main()
