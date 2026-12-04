"""Generate publication-grade figures for CCSV-DIF 6-suite real-log benchmark."""
from __future__ import annotations

import csv
import json
from pathlib import Path
import sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "stage_c"))
from reuse_c import ROOT, Analytical6PusKinematicsBaseline

BASE = ROOT / "results/dual_imu_6pus_state_estimation/ccsv_dif_suite_20261201"
FIG_DIR = BASE / "figures"
FIG_DIR.mkdir(parents=True, exist_ok=True)


def _load(sub: str) -> dict:
    return json.loads((BASE / sub / "summary.json").read_text())["cases"]


def plot_fig1_jacobian() -> None:
    kin = Analytical6PusKinematicsBaseline(str(ROOT / "bone_ws/src/pus6_kinematics/config/6pus_geometry.yaml")).kin
    pose0 = np.array([0.0, 0.0, 0.1325, 0.0, 0.0, 0.0])
    J = np.zeros((6, 6))
    for i in range(6):
        dp = np.zeros(6); h = 1e-5 if i < 3 else 1e-4; dp[i] = h
        J[:, i] = (np.asarray(kin.inverse_kinematics(pose0 + dp)) - np.asarray(kin.inverse_kinematics(pose0 - dp))) / (2 * h)
    Jt, Jr = J[:, :3], J[:, 3:]
    C = np.abs((Jt / np.linalg.norm(Jt, axis=0, keepdims=True)).T @ (Jr / np.linalg.norm(Jr, axis=0, keepdims=True)))

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(10.5, 4.2))
    im = ax1.imshow(C, cmap="YlOrRd", vmin=0.0, vmax=1.0)
    ax1.set_xticks(range(3)); ax1.set_xticklabels(["Roll", "Pitch", "Yaw"])
    ax1.set_yticks(range(3)); ax1.set_yticklabels(["X", "Y", "Z"])
    for r in range(3):
        for c in range(3):
            ax1.text(c, r, f"{C[r,c]:.3f}", ha="center", va="center", color="black" if C[r,c] < 0.6 else "white", fontweight="bold")
    ax1.set_title("6PUS Closed-Chain |cos(J_trans, J_rot)|")
    fig.colorbar(im, ax=ax1, fraction=0.046, pad=0.04)

    sv_t = np.linalg.svd(Jt, compute_uv=False)
    sv_r = np.linalg.svd(Jr, compute_uv=False)
    ax2.bar([0, 1, 2], sv_t, width=0.55, color=["#2ca02c", "#1f77b4", "#1f77b4"])
    ax2.set_xticks([0, 1, 2]); ax2.set_xticklabels(["Z (90° orth.)", "X/Y (42.9°)", "X/Y (42.9°)"])
    ax2.set_ylabel("Slider sensitivity ||dq/dp|| [m/m]")
    ax2.set_title(f"Translational Singular Values (Jr sv={np.round(sv_r,3).tolist()})")
    ax2.grid(True, axis="y", alpha=0.3)
    fig.tight_layout()
    fig.savefig(FIG_DIR / "fig1_6pus_jacobian_subspaces.png", dpi=160)
    plt.close(fig)


def plot_fig2_10runs() -> None:
    p1, p2 = _load("01_primary"), _load("02_heldout_real")
    all_c = {**p1, **p2}
    names = ["shadow", "quiet", "y_active", "m1", "stage_d2", "stage_e1_2", "stage_g1", "stage_g21", "stage_g22_active", "stage_g22_real"]
    labels = ["Shadow*", "Quiet*", "Y-Act*", "M1*", "D2", "E1-2", "G1", "G2.1", "G2.2-A", "G2.2-R"]
    methods = [("fk_cv", "FK CV", "#999999"), ("dual_gyro", "Dual-Gyro", "#1f77b4"),
               ("dual_inertial", "Dual-Inertial", "#ff7f0e"), ("pilot_joint_lambda", "Pilot λ", "#9467bd"),
               ("ccsv_se3", "CCSV-SE3 (Ours)", "#2ca02c")]

    fig, axes = plt.subplots(2, 1, figsize=(13, 8.2), sharex=True)
    x = np.arange(len(names))
    w = 0.16
    for ax_i, (h, title) in enumerate([("1", "Primary Real-Time Horizon h=1 (~16 ms)"), ("4", "Long Dropout Horizon h=4 (~76 ms)")]):
        ax = axes[ax_i]
        for k, (mkey, mlbl, col) in enumerate(methods):
            vals = [all_c[n]["metrics"][h]["rmse_um"][mkey] for n in names]
            ax.bar(x + (k - 2) * w, vals, width=w, label=mlbl, color=col, edgecolor="black" if mkey == "ccsv_se3" else "none", lw=0.7)
        ax.axvline(3.5, color="k", ls="--", lw=1.0)
        ax.set_ylim(0, ax.get_ylim()[1] * 1.18)
        ax.text(1.5, ax.get_ylim()[1] * 0.90, "Primary 4 Runs (*)", ha="center", fontsize=9, fontweight="bold")
        ax.text(6.5, ax.get_ylim()[1] * 0.90, "6 Unseen Held-Out Real Runs", ha="center", fontsize=9, fontweight="bold")
        ax.set_ylabel("Raw Encoder RMSE [µm]"); ax.set_title(title); ax.grid(True, axis="y", alpha=0.3)
        if ax_i == 0:
            ax.legend(ncol=5, fontsize=8.5, loc="upper center", bbox_to_anchor=(0.5, 1.22))
    axes[-1].set_xticks(x); axes[-1].set_xticklabels(labels, fontsize=9)
    fig.tight_layout()
    fig.savefig(FIG_DIR / "fig2_10run_h1_h4_comparison.png", dpi=160)
    plt.close(fig)


def plot_fig3_traces() -> None:
    specs = [
        ("01_primary/quiet_credibility_h1.csv", "Quiet (Zero Disturbance): w_cv→0, w_trans=0 (Hold Protected)"),
        ("01_primary/shadow_credibility_h1.csv", "Shadow (Still 0-3.5s → Handheld 3.5-7s): Instant Onset Gate"),
        ("01_primary/m1_credibility_h1.csv", "M1 Multi-Segment Dynamic: Verified Dual-Accel Admitted (w_trans→1)"),
        ("06_fault_gyro/shadow_credibility_h1.csv", "Gyro Fault (+0.25 rad/s): Closed-Chain Refutes Gyro (w_rot→0)"),
    ]
    fig, axes = plt.subplots(4, 1, figsize=(11.5, 9.2), sharex=False)
    for ax, (rel, title) in zip(axes, specs):
        rows = list(csv.DictReader((BASE / rel).open()))
        if len(rows) > 400:
            rows = rows[:400]
        t0 = int(rows[0]["anchor_ns"])
        t = [(int(r["anchor_ns"]) - t0) * 1e-9 for r in rows]
        ax.plot(t, [float(r["w_cv"]) for r in rows], lw=1.2, label="w_cv (Hold↔CV)", color="#7f7f7f")
        ax.plot(t, [float(r["w_rot"]) for r in rows], lw=1.4, label="w_rot (Dual-Gyro)", color="#1f77b4")
        ax.plot(t, [float(r["w_trans"]) for r in rows], lw=1.4, label="w_trans (Dual-Accel)", color="#2ca02c")
        ax.set_ylim(-0.06, 1.08); ax.set_ylabel("Weight"); ax.set_title(title, fontsize=9.5)
        ax.grid(True, alpha=0.3)
        if ax is axes[0]:
            ax.legend(ncol=3, fontsize=8.5, loc="upper right")
    axes[-1].set_xlabel("Elapsed time in evaluated window [s]")
    fig.tight_layout()
    fig.savefig(FIG_DIR / "fig3_online_credibility_traces.png", dpi=160)
    plt.close(fig)


def plot_fig4_stress_and_faults() -> None:
    s3, s4, s5, s6 = _load("03_history60"), _load("04_imu_delay5"), _load("05_fault_accel"), _load("06_fault_gyro")
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13, 4.8))

    # Left: History 60ms & +5ms Delay at h=1 (~16ms)
    items1 = [
        ("Hist60\nShadow", s3["shadow"]), ("Hist60\nQuiet", s3["quiet"]),
        ("Hist60\nY-Act", s3["y_active"]), ("Delay5\nShadow", s4["shadow"]), ("Delay5\nY-Act", s4["y_active"]),
    ]
    x1 = np.arange(len(items1)); w = 0.20
    for k, (mk, ml, col) in enumerate([("fk_cv", "FK CV", "#999999"), ("dual_gyro", "Dual-Gyro", "#1f77b4"),
                                       ("pilot_joint_lambda", "Pilot λ", "#9467bd"), ("ccsv_se3", "CCSV-SE3 (Ours)", "#2ca02c")]):
        ax1.bar(x1 + (k - 1.5) * w, [c["metrics"]["1"]["rmse_um"][mk] for _, c in items1], width=w, label=ml, color=col)
    ax1.set_xticks(x1); ax1.set_xticklabels([l for l, _ in items1], fontsize=8.5)
    ax1.set_ylabel("Raw Encoder RMSE @ 16 ms [µm]"); ax1.set_title("Stress Tests: 60 ms History & +5 ms IMU Delay (h=1)")
    ax1.grid(True, axis="y", alpha=0.3); ax1.legend(fontsize=8)

    # Right: Channel Fault Injection at h=1 (~16ms)
    items2 = [
        ("Accel Fault\nShadow", s5["shadow"]), ("Accel Fault\nM1", s5["m1"]),
        ("Gyro Fault\nShadow", s6["shadow"]), ("Gyro Fault\nM1", s6["m1"]),
    ]
    x2 = np.arange(len(items2)); w2 = 0.16
    for k, (mk, ml, col) in enumerate([("fk_cv", "FK CV", "#999999"), ("dual_gyro", "Dual-Gyro", "#1f77b4"),
                                       ("dual_inertial", "Dual-Inertial", "#ff7f0e"),
                                       ("pilot_joint_lambda", "Pilot λ", "#9467bd"), ("ccsv_se3", "CCSV-SE3 (Ours)", "#2ca02c")]):
        ax2.bar(x2 + (k - 2) * w2, [c["metrics"]["1"]["rmse_um"][mk] for _, c in items2], width=w2, label=ml, color=col)
    ax2.set_xticks(x2); ax2.set_xticklabels([l for l, _ in items2], fontsize=8.5)
    ax2.set_ylabel("Raw Encoder RMSE @ 16 ms [µm]"); ax2.set_title("Separate Channel Fault Rejection (1.5 m/s² Accel / 0.25 rad/s Gyro)")
    ax2.grid(True, axis="y", alpha=0.3); ax2.legend(fontsize=8)

    fig.tight_layout()
    fig.savefig(FIG_DIR / "fig4_stress_and_fault_resilience.png", dpi=160)
    plt.close(fig)


if __name__ == "__main__":
    plot_fig1_jacobian()
    plot_fig2_10runs()
    plot_fig3_traces()
    plot_fig4_stress_and_faults()
    print("PLOTS_SAVED:", sorted(p.name for p in FIG_DIR.iterdir()))
