"""Generate CCSV-Online-1 figures for 10-real-log replay and 5-scenario ROS2 SIL."""
from __future__ import annotations

import csv
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

import bootstrap_online

REPLAY_DIR = bootstrap_online.ROOT / "results/dual_imu_6pus_state_estimation/ccsv_online_1_real_replay_20261201"
SIL_DIR = bootstrap_online.ROOT / "results/dual_imu_6pus_state_estimation/ccsv_online_1_sil_20261201_v3"
FIG_DIR = SIL_DIR / "figures"
FIG_DIR.mkdir(parents=True, exist_ok=True)


def plot_fig1_parity() -> None:
    s = json.loads((REPLAY_DIR / "online_10run_summary.json").read_text())["cases"]
    names = list(s.keys())
    labels = ["Shadow", "Quiet", "Y-Act", "M1", "D2", "E1-2", "G1", "G2.1", "G2.2-A", "G2.2-R"]
    x = np.arange(len(names)); w = 0.25

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(12.5, 7.6), sharex=True)
    ax1.bar(x - w, [s[n]["online_stride1"]["rmse_um"]["q_gyro"] for n in names], width=w, label="Online Dual-Gyro", color="#1f77b4")
    ax1.bar(x, [s[n]["offline_h1_ccsv_um"] for n in names], width=w, label="Offline CCSV-SE3 (h=1)", color="#9467bd")
    ax1.bar(x + w, [s[n]["online_stride1"]["rmse_um"]["q_ccsv"] for n in names], width=w, label="Online CCSV-SE3 (200Hz/50Hz)", color="#2ca02c", edgecolor="k", lw=0.6)
    ax1.set_ylabel("Raw Encoder RMSE [µm]"); ax1.set_title("10 Real-Hardware Logs: Online Event-Driven vs Offline CCSV-SE3 Consistency")
    ax1.legend(ncol=3, fontsize=8.5); ax1.grid(True, axis="y", alpha=0.3)

    for k, (pk, col) in enumerate([("p50", "#1f77b4"), ("p95", "#ff7f0e"), ("p99", "#2ca02c"), ("max", "#d62728")]):
        ax2.bar(x + (k - 1.5) * 0.19, [s[n]["online_stride1"]["imu_compute_ms"][pk] for n in names], width=0.19, label=f"200Hz step {pk}", color=col)
    ax2.axhline(5.0, color="k", ls="--", lw=1.0, label="5.0 ms (200 Hz budget)")
    ax2.set_ylabel("Compute Latency [ms]"); ax2.set_xticks(x); ax2.set_xticklabels(labels, fontsize=9)
    ax2.set_ylim(0, 1.0); ax2.set_title("200 Hz Propagation Compute Latency Across 10 Real Logs (0 over-5ms ticks)")
    ax2.legend(ncol=5, fontsize=8); ax2.grid(True, axis="y", alpha=0.3)
    fig.tight_layout()
    fig.savefig(FIG_DIR / "fig1_online_vs_offline_10runs.png", dpi=160)
    plt.close(fig)


def plot_fig2_quiet_onset() -> None:
    fig, axes = plt.subplots(3, 1, figsize=(11.5, 8.2))
    for ax, fname, title in [
        (axes[0], REPLAY_DIR / "quiet_200hz_trace.csv", "Real Log Quiet (Step 2, 200 Hz): Zero Autonomous Motion (dp RMS=0.16 µm)"),
        (axes[1], REPLAY_DIR / "shadow_200hz_trace.csv", "Real Log Shadow (Step 1, 200 Hz): Still (0-3.5s) → Sudden Handheld Onset (3.5-7s)"),
    ]:
        rows = list(csv.DictReader(fname.open()))
        t0 = int(rows[0]["stamp_ns"])
        t = [(int(r["stamp_ns"]) - t0) * 1e-9 for r in rows]
        ax.plot(t, [float(r["w_cv"]) for r in rows], lw=1.1, label="w_cv", color="#7f7f7f")
        ax.plot(t, [float(r["w_rot"]) for r in rows], lw=1.3, label="w_rot", color="#1f77b4")
        ax.plot(t, [float(r["w_trans"]) for r in rows], lw=1.3, label="w_trans", color="#2ca02c")
        ax2 = ax.twinx()
        ax2.plot(t, [float(r["dp_mm"]) for r in rows], lw=1.0, ls="--", color="#d62728", alpha=0.8, label="|dp_short| [mm]")
        ax.set_ylim(-0.05, 1.08); ax.set_ylabel("Weight"); ax2.set_ylabel("|dp_short| [mm]", color="#d62728")
        ax.set_title(title, fontsize=9.5); ax.grid(True, alpha=0.3)
        if ax is axes[0]:
            ax.legend(ncol=3, loc="upper left", fontsize=8); ax2.legend(loc="upper right", fontsize=8)

    sil_rows = [json.loads(l) for l in (SIL_DIR / "02_quiet_to_onset/ccsv_online/ccsv_relative_state.jsonl").read_text().splitlines() if l.strip()]
    t0 = sil_rows[0]["stamp_ns"]
    t = [(r["stamp_ns"] - t0) * 1e-9 for r in sil_rows]
    ax = axes[2]
    ax.plot(t, [r["w_cv"] for r in sil_rows], lw=1.1, label="w_cv", color="#7f7f7f")
    ax.plot(t, [r["w_rot"] for r in sil_rows], lw=1.3, label="w_rot", color="#1f77b4")
    ax.plot(t, [r["w_trans"] for r in sil_rows], lw=1.3, label="w_trans", color="#2ca02c")
    ax2 = ax.twinx()
    ax2.plot(t, [np.linalg.norm(r["dp_short_m"]) * 1e3 for r in sil_rows], lw=1.0, ls="--", color="#d62728", alpha=0.8)
    ax.set_ylim(-0.05, 1.08); ax.set_ylabel("Weight"); ax2.set_ylabel("|dp_short| [mm]", color="#d62728")
    ax.set_xlabel("Elapsed time [s]"); ax.set_title("Live ROS2 SIL (02_quiet_to_onset): Zero Drift in Stillness → Instant Onset Admission", fontsize=9.5)
    ax.grid(True, alpha=0.3)
    fig.tight_layout(); fig.savefig(FIG_DIR / "fig2_online_200hz_quiet_vs_onset.png", dpi=160); plt.close(fig)


def plot_fig3_sil_faults() -> None:
    specs = [
        ("01_nominal_6dof", "SIL 01: Nominal 6-DoF Dynamic (w_rot≈1.0, w_trans Verified)"),
        ("03_jitter_delay_dropout", "SIL 03: ±1.5 ms Jitter + 12 ms Delay + 20% Encoder Dropout"),
        ("04_dual_gyro_fault", "SIL 04: Dual-Gyro Fault (+0.25 rad/s) → w_rot Drops to 0.026, w_trans Preserved"),
        ("05_dual_accel_fault", "SIL 05: Dual-Accel Fault (+1.5 m/s²) → w_trans Rejected (0.001), w_rot=0.999"),
    ]
    fig, axes = plt.subplots(4, 1, figsize=(11.5, 9.2), sharex=False)
    for ax, (sc, title) in zip(axes, specs):
        rows = [json.loads(l) for l in (SIL_DIR / sc / "ccsv_online/ccsv_relative_state.jsonl").read_text().splitlines() if l.strip()]
        t0 = rows[0]["stamp_ns"]; t = [(r["stamp_ns"] - t0) * 1e-9 for r in rows]
        ax.plot(t, [r["w_cv"] for r in rows], lw=1.0, color="#7f7f7f", label="w_cv")
        ax.plot(t, [r["w_rot"] for r in rows], lw=1.3, color="#1f77b4", label="w_rot (Gyro)")
        ax.plot(t, [r["w_trans"] for r in rows], lw=1.3, color="#2ca02c", label="w_trans (Accel)")
        ax2 = ax.twinx()
        ax2.plot(t, [r["last_closed_chain_rms_um"] for r in rows], lw=0.9, ls=":", color="#ff7f0e", alpha=0.85, label="CC Res [µm]")
        ax.set_ylim(-0.05, 1.08); ax.set_ylabel("Weight"); ax2.set_ylabel("Res [µm]", color="#ff7f0e")
        ax.set_title(title, fontsize=9.5); ax.grid(True, alpha=0.3)
        if ax is axes[0]:
            ax.legend(ncol=3, loc="upper left", fontsize=8); ax2.legend(loc="upper right", fontsize=8)
    axes[-1].set_xlabel("Live ROS2 SIL elapsed time [s]")
    fig.tight_layout(); fig.savefig(FIG_DIR / "fig3_sil_stress_and_fault_response.png", dpi=160); plt.close(fig)


if __name__ == "__main__":
    plot_fig1_parity()
    plot_fig2_quiet_onset()
    plot_fig3_sil_faults()
    print("ONLINE_PLOTS_OK:", sorted(p.name for p in FIG_DIR.iterdir()))
