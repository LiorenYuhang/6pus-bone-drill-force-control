"""Generate CCSV-Online-2 comparison, transient fault-recovery & disconnect plots."""
from __future__ import annotations

import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

import bootstrap_v2

BASE = bootstrap_v2.ROOT / "results/dual_imu_6pus_state_estimation/ccsv_online_2_validation_20261202_v2"
FIG_DIR = BASE / "figures"
FIG_DIR.mkdir(parents=True, exist_ok=True)


def plot_fig1_v1_vs_v2() -> None:
    cases = json.loads((BASE / "real_replay_10runs/online_v2_10run_summary.json").read_text())["cases"]
    names = list(cases.keys())
    labels = ["Shadow", "Quiet", "Y-Act", "M1", "D2", "E1-2", "G1", "G2.1", "G2.2-A", "G2.2-R"]
    x = np.arange(len(names)); w = 0.25

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(12.5, 7.6), sharex=True)
    ax1.bar(x - w, [cases[n]["v2"]["rmse_um"]["q_gyro"] for n in names], width=w, label="Dual-Gyro (200Hz/50Hz)", color="#1f77b4")
    ax1.bar(x, [cases[n]["v1_ccsv_um"] for n in names], width=w, label="CCSV-Online-1 (v1)", color="#9467bd")
    ax1.bar(x + w, [cases[n]["v2"]["rmse_um"]["q_ccsv"] for n in names], width=w, label="CCSV-Online-2 (Hardened)", color="#2ca02c", edgecolor="k", lw=0.6)
    ax1.set_ylabel("Raw Encoder RMSE [µm]"); ax1.set_title("10 Real-Hardware Logs: CCSV-Online-1 vs CCSV-Online-2 (Strict Anchor-Causal)")
    ax1.legend(ncol=3, fontsize=8.5); ax1.grid(True, axis="y", alpha=0.3)

    ax2.bar(x - 0.18, [cases[n]["v1_verify_p50_ms"] for n in names], width=0.34, label="v1 50Hz verify p50 [ms]", color="#ff7f0e")
    ax2.bar(x + 0.18, [cases[n]["v2"]["verify_compute_ms"]["p50"] for n in names], width=0.34, label="v2 50Hz verify p50 [ms]", color="#2ca02c")
    ax2b = ax2.twinx()
    ax2b.plot(x, [cases[n]["v2"]["substep_blocked_pct"] for n in names], "o--", color="#d62728", lw=1.3, label="v2 sub-step guard %")
    ax2.set_ylabel("50 Hz Verify Latency [ms]"); ax2b.set_ylabel("Sub-step Guard [%]", color="#d62728")
    ax2.set_xticks(x); ax2.set_xticklabels(labels, fontsize=9)
    ax2.set_title("50 Hz Verification Speedup & Sub-Step Quantization Guard Activity (Quiet = 100%)")
    ax2.legend(loc="upper left", fontsize=8); ax2b.legend(loc="upper right", fontsize=8); ax2.grid(True, axis="y", alpha=0.3)
    fig.tight_layout(); fig.savefig(FIG_DIR / "fig1_v1_vs_v2_10real_logs.png", dpi=160); plt.close(fig)


def _plot_sil_panel(ax, sc: str, title: str, shade: tuple[float, float] | None = None, show_leg: bool = False) -> None:
    p = BASE / "sil_7scenarios" / sc / "ccsv_online_v2/ccsv_relative_state.jsonl"
    rows = [json.loads(l) for l in p.read_text().splitlines() if l.strip()]
    t0 = rows[0]["stamp_ns"]; t = [(r["stamp_ns"] - t0) * 1e-9 for r in rows]
    if shade:
        ax.axvspan(shade[0], shade[1], color="#ffcccc", alpha=0.45, label="Fault / Drop Window")
    ax.plot(t, [r["w_cv"] for r in rows], lw=1.0, color="#7f7f7f", label="w_cv")
    ax.plot(t, [r["w_rot"] for r in rows], lw=1.4, color="#1f77b4", label="w_rot (Gyro)")
    ax.plot(t, [r["w_trans"] for r in rows], lw=1.4, color="#2ca02c", label="w_trans (Accel)")
    ax2 = ax.twinx()
    ax2.plot(t, [r["last_closed_chain_rms_um"] for r in rows], lw=0.9, ls=":", color="#ff7f0e", alpha=0.85, label="CC Res [µm]")
    ax.set_ylim(-0.05, 1.08); ax.set_ylabel("Weight"); ax2.set_ylabel("Res [µm]", color="#ff7f0e")
    ax.set_title(title, fontsize=9.5); ax.grid(True, alpha=0.3)
    if show_leg:
        ax.legend(ncol=4, loc="upper left", fontsize=8); ax2.legend(loc="upper right", fontsize=8)


def plot_fig2_and_fig3() -> None:
    fig, axes = plt.subplots(2, 1, figsize=(11.5, 6.4))
    _plot_sil_panel(axes[0], "04_transient_gyro_recovery",
                    "SIL 04: Transient Gyro Fault (+0.25 rad/s, 4-7s) → w_rot Drops to 0.02, Then Recovers", (4.0, 7.0), True)
    _plot_sil_panel(axes[1], "05_transient_accel_recovery",
                    "SIL 05: Transient Accel Fault (+1.5 m/s², 4-7s) → w_trans Rejected (0.005), Then Recovers", (4.0, 7.0), False)
    axes[-1].set_xlabel("Live ROS2 SIL elapsed time [s]")
    fig.tight_layout(); fig.savefig(FIG_DIR / "fig2_sil_transient_fault_recovery.png", dpi=160); plt.close(fig)

    fig, axes = plt.subplots(3, 1, figsize=(11.5, 8.2))
    _plot_sil_panel(axes[0], "06_single_imu_drop_recovery",
                    "SIL 06: Single-IMU Disconnect (Platform IMU Lost 4.5-6.5s) → Degraded Fallback → Recovery", (4.5, 6.5), True)
    _plot_sil_panel(axes[1], "07_dual_imu_drop_recovery",
                    "SIL 07: Dual-IMU Disconnect (Both IMUs Lost 4.5-6.0s) → Watchdog Fallback → Recovery", (4.5, 6.0), False)
    _plot_sil_panel(axes[2], "02_quiet_to_onset",
                    "SIL 02: Quiet Stillness (0-6s, Zero Drift) → Sudden Dynamic Onset Admission", None, False)
    axes[-1].set_xlabel("Live ROS2 SIL elapsed time [s]")
    fig.tight_layout(); fig.savefig(FIG_DIR / "fig3_sil_imu_disconnect_recovery.png", dpi=160); plt.close(fig)


if __name__ == "__main__":
    plot_fig1_v1_vs_v2()
    plot_fig2_and_fig3()
    print("V2_PLOTS_OK:", sorted(p.name for p in FIG_DIR.iterdir()))
