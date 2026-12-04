"""V2 Step 2: Acceleration fusion ablation at exact online state_ns with block-bootstrap 95% CI."""
from __future__ import annotations

import csv
from pathlib import Path
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial.transform import Rotation

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from v2_common import (  # noqa: E402
    SESSIONS,
    block_bootstrap_gain_ci,
    build_exact_replay_stream,
    compute_metrics,
    load_calibration,
    load_causal_pairs,
    load_geometry,
    make_kinematics,
)
from online_estimator_v2 import CcsvOnlineEstimatorV2  # noqa: E402
from ccsv_verifier_v2 import CcsvConfigV2  # noqa: E402
from model import pose as model_pose  # noqa: E402


def compute_quiet_g_B(cal: dict, events: list[tuple], pw) -> np.ndarray:
    C_B = np.asarray(cal["C_B_IB"], float)
    baB = np.asarray(cal["biases"]["accel_bias_B"], float)
    t_end = pw.motion_start_ns if pw.motion_start_ns else pw.on_end_ns
    samples = [C_B @ (ev[6] - baB) for ev in events if ev[1] == 0 and ev[2] == "B" and pw.on_start_ns <= ev[0] < t_end]
    return np.mean(samples, axis=0)


def run_ablation_mode(mode: str, cal: dict, geom: dict, events: list[tuple], pairs: list[dict], quiet_g_B: np.ndarray, kin) -> dict:
    est = CcsvOnlineEstimatorV2(cal, geom, CcsvConfigV2())
    C_B = np.asarray(cal["C_B_IB"], float)
    C_P = np.asarray(cal["C_P_IP"], float)
    baB = np.asarray(cal["biases"]["accel_bias_B"], float)
    baP = np.asarray(cal["biases"]["accel_bias_P"], float)

    pkts_by_stamp = {}
    extra_by_stamp = {}

    for ev in events:
        if ev[1] == 0:
            avail, _, side, src, h, g, a = ev
            a_use = a
            if mode == "base_acc" and side == "P":
                R_cur = est._live_state.R if est._live_state is not None else np.eye(3)
                a_use = baP + C_P.T @ (R_cur.T @ quiet_g_B)
            elif mode == "platform_acc" and side == "B":
                a_use = baB + C_B.T @ quiet_g_B

            pkt = est.on_imu(side, src, g, a_use, available_ns=avail, source_id_ns=h)
            if pkt is not None and est._anchor is not None and est._live_state is not None:
                st = int(pkt["stamp_ns"])
                pkts_by_stamp[st] = pkt
                el = (avail - est._anchor.anchor_ns) * 1e-9
                p_cv = est._anchor.p0 + el * est._anchor.v0
                p_acc, _ = model_pose(est._live_state, est.cal)
                R_gyro = est._live_rot_d.copy()
                extra_by_stamp[st] = (p_cv, p_acc, R_gyro)
        else:
            est.on_joint_feedback(ev[3])

    stamps_sorted = sorted(pkts_by_stamp.keys())
    errs_by_phase: dict[str, list[float]] = {"static": [], "transition": [], "sustained": [], "recovery": [], "all": []}
    blocks_by_phase: dict[str, list[int]] = {"static": [], "transition": [], "sustained": [], "recovery": [], "all": []}
    dp_sust = []

    t0_ns = pairs[0]["target_rx_ns"] if pairs else 0
    for p in pairs:
        st = p["state_ns"]
        pkt = pkts_by_stamp.get(st)
        if pkt is None:
            idx = int(np.searchsorted(stamps_sorted, st)) - 1
            if idx < 0:
                continue
            st = stamps_sorted[idx]
            pkt = pkts_by_stamp[st]
        p_cv, p_acc, R_gyro = extra_by_stamp[st]

        if mode == "ccsv_full":
            q_pred = pkt["q_pred_m"]
        elif mode == "gyro_only":
            q_pred = kin.inverse_kinematics(np.r_[p_cv, Rotation.from_matrix(R_gyro).as_euler("xyz")])
        else:
            q_pred = kin.inverse_kinematics(np.r_[p_acc, Rotation.from_matrix(R_gyro).as_euler("xyz")])

        e = float(q_pred[p["axis"] - 1]) - p["q_meas_m"]
        blk = int((p["target_rx_ns"] - t0_ns) // 1_000_000_000)  # 1-second blocks
        errs_by_phase[p["phase"]].append(e)
        errs_by_phase["all"].append(e)
        blocks_by_phase[p["phase"]].append(blk)
        blocks_by_phase["all"].append(blk)
        if p["phase"] == "sustained":
            dp_sust.append(float(np.linalg.norm(p_acc - p_cv) * 1e3))

    return dict(
        errs=errs_by_phase,
        blocks=blocks_by_phase,
        dp_sust_rms_mm=float(np.sqrt(np.mean(np.square(dp_sust)))) if dp_sust else float("nan"),
    )


def main() -> None:
    cal = load_calibration()
    geom = load_geometry()
    kin = make_kinematics()
    modes = ("gyro_only", "base_acc", "platform_acc", "dual_acc_nogate", "ccsv_full")
    rows = []

    for sname in ("A085", "A086_3", "A086_1", "A086_2"):
        print(f"V2 Step 2 on {sname}...")
        pairs, meta = load_causal_pairs(sname)
        events, _ = build_exact_replay_stream(sname)
        quiet_g_B = compute_quiet_g_B(cal, events, meta["phase_win"])

        mode_res = {m: run_ablation_mode(m, cal, geom, events, pairs, quiet_g_B, kin) for m in modes}
        gyro_res = mode_res["gyro_only"]

        for m in modes:
            for ph in ("static", "transition", "sustained", "recovery", "all"):
                e_arr = np.asarray(mode_res[m]["errs"][ph], dtype=float)
                if e_arr.size == 0:
                    continue
                met = compute_metrics(e_arr)
                g_arr = np.asarray(gyro_res["errs"][ph], dtype=float)
                blk_arr = np.asarray(mode_res[m]["blocks"][ph], dtype=np.int64)
                pct, ci_lo, ci_hi = block_bootstrap_gain_ci(e_arr, g_arr, blk_arr)
                rows.append(dict(
                    session=sname,
                    mode=m,
                    phase=ph,
                    n=met["n"],
                    rmse_um=round(met["rmse_um"], 4),
                    mae_um=round(met["mae_um"], 4),
                    bias_um=round(met["bias_um"], 4),
                    p95_um=round(met["p95_um"], 4),
                    gain_vs_gyro_pct=round(pct, 4),
                    ci95_lo_pct=round(ci_lo, 4) if np.isfinite(ci_lo) else "",
                    ci95_hi_pct=round(ci_hi, 4) if np.isfinite(ci_hi) else "",
                    dp_sust_rms_mm=round(mode_res[m]["dp_sust_rms_mm"], 4) if np.isfinite(mode_res[m]["dp_sust_rms_mm"]) else "",
                ))

    out_csv = HERE / "v2_step2_accel_ablation.csv"
    with out_csv.open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    print(f"Saved {out_csv}")

    # Plot Figure 1: Sustained RMSE & 95% CI gain vs Gyro Only
    fig, axes = plt.subplots(1, 2, figsize=(13, 5.2), layout="constrained")
    x = np.arange(len(modes))
    width = 0.35
    for j, sname in enumerate(("A085", "A086_3")):
        vals = [float([r["rmse_um"] for r in rows if r["session"] == sname and r["mode"] == m and r["phase"] == "sustained"][0]) for m in modes]
        axes[0].bar(x + (j - 0.5) * width, vals, width, label=sname)
    axes[0].set_xticks(x)
    axes[0].set_xticklabels(["Gyro\nOnly", "Base\nAcc", "Platform\nAcc", "Dual Acc\n(No Gate)", "CCSV\nFull"])
    axes[0].set_ylabel("6-Axis Prediction RMSE (µm)")
    axes[0].set_title("V2 Sustained RMSE at Exact Online state_ns")
    axes[0].legend()
    axes[0].grid(axis="y", alpha=0.3)

    ab_modes = ("base_acc", "platform_acc", "dual_acc_nogate", "ccsv_full")
    xa = np.arange(len(ab_modes))
    for j, sname in enumerate(("A085", "A086_3")):
        pts, err_lo, err_hi = [], [], []
        for m in ab_modes:
            r = [row for row in rows if row["session"] == sname and row["mode"] == m and row["phase"] == "sustained"][0]
            pt = float(r["gain_vs_gyro_pct"])
            lo = float(r["ci95_lo_pct"])
            hi = float(r["ci95_hi_pct"])
            pts.append(pt)
            err_lo.append(max(0.0, pt - lo))
            err_hi.append(max(0.0, hi - pt))
        axes[1].errorbar(xa + (j - 0.5) * 0.2, pts, yerr=[err_lo, err_hi], fmt="o", capsize=4, label=sname)
    axes[1].axhline(0.0, color="k", ls="--", lw=1.0)
    axes[1].set_xticks(xa)
    axes[1].set_xticklabels(["Base\nAcc", "Platform\nAcc", "Dual Acc\n(No Gate)", "CCSV\nFull"])
    axes[1].set_ylabel("RMSE Reduction vs Gyro Only (%)")
    axes[1].set_title("1s Block-Bootstrap 95% CI vs Gyro Only")
    axes[1].legend()
    axes[1].grid(alpha=0.3)

    fig.savefig(HERE / "v2_fig1_accel_ablation.png", dpi=160)
    plt.close(fig)
    print("Saved v2_fig1_accel_ablation.png")


if __name__ == "__main__":
    main()
