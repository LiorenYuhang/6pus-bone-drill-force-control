"""V3 Experiment 2: Full ablation comparison at exact state_ns + Fixed/Moving-Base regime benchmark."""
from __future__ import annotations

from concurrent.futures import ProcessPoolExecutor
import csv
import math
from pathlib import Path
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial.transform import Rotation
from scipy.stats import wilcoxon

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from v3_common import (  # noqa: E402
    SESSIONS,
    block_bootstrap_gain_ci,
    build_exact_replay_stream,
    compute_metrics,
    load_calibration,
    load_causal_pairs,
    load_geometry,
)
from v3_estimator import V3AdaptiveEstimator, V3Config  # noqa: E402


MODES = {
    "platform_acc": V3Config(accel_mode="platform_acc", use_online_bias=False, use_time_sync=False, use_closed_chain=True, use_ccsv_gate=False),
    "bias_comp": V3Config(accel_mode="platform_acc", use_online_bias=True, use_time_sync=False, use_closed_chain=True, use_ccsv_gate=False),
    "closed_chain_off": V3Config(accel_mode="adaptive", use_online_bias=True, use_time_sync=True, use_closed_chain=False, use_ccsv_gate=False),
    "v3_full_ungated": V3Config(accel_mode="adaptive", use_online_bias=True, use_time_sync=True, use_closed_chain=True, use_ccsv_gate=False),
    "v3_full_gated": V3Config(accel_mode="adaptive", use_online_bias=True, use_time_sync=True, use_closed_chain=True, use_ccsv_gate=True),
}


def run_v3_mode(args):
    sname, mname, cfg = args
    cal = load_calibration()
    geom = load_geometry()
    pairs, _ = load_causal_pairs(sname)
    events, _ = build_exact_replay_stream(sname)

    est = V3AdaptiveEstimator(cal, geom, cfg)
    pkts = {}
    for ev in events:
        if ev[1] == 0:
            avail, _, side, src, h, g, a = ev
            pkt = est.on_imu(side, src, g, a, available_ns=avail, source_id_ns=h)
            if pkt is not None:
                pkts[int(pkt["stamp_ns"])] = pkt
        else:
            est.on_joint_feedback(ev[3])

    stamps = sorted(pkts.keys())
    errs = {}
    alphas = []
    res_bas = []
    for p in pairs:
        st = p["state_ns"]
        pkt = pkts.get(st)
        if pkt is None:
            idx = int(np.searchsorted(stamps, st)) - 1
            if idx < 0:
                continue
            pkt = pkts[stamps[idx]]
        q_pred = float(pkt["q_pred_m"][p["axis"] - 1])
        errs[(p["target_cycle"], p["axis"])] = q_pred - p["q_meas_m"]
        alphas.append(float(pkt.get("alpha_B", 0.0)))
        if "res_ba_P_norm" in pkt:
            res_bas.append(float(pkt["res_ba_P_norm"]))

    return sname, mname, errs, float(np.mean(alphas)) if alphas else 0.0, float(np.mean(res_bas)) if res_bas else 0.0


def inject_base_disturbance(events: list[tuple], cal: dict, t_start_ns: int) -> list[tuple]:
    """Inject a physics-consistent 2.5 Hz rigid-body base motion into both IMU streams.

    Leaves relative 6PUS kinematics & encoders unchanged, testing base-disturbance rejection.
    """
    C_B = np.asarray(cal["C_B_IB"], float)
    C_P = np.asarray(cal["C_P_IP"], float)
    r_BP = np.array([0.0, 0.0, 0.1325])  # nominal platform separation
    freq = 2.5
    w_amp = np.array([0.22, 0.18, 0.0])
    a_amp = np.array([0.80, 0.60, 0.0])

    out = []
    for ev in events:
        if ev[1] != 0:
            out.append(ev)
            continue
        avail, _, side, src, h, g, a = ev
        t = (avail - t_start_ns) * 1e-9
        if t < 4.5:  # keep initial 4.5s quiet for static baseline
            out.append(ev)
            continue
        ph = 2.0 * math.pi * freq * (t - 4.5)
        w_b = np.array([w_amp[0] * math.sin(ph), w_amp[1] * math.cos(ph), 0.0])
        alpha_b = np.array([w_amp[0] * 2.0 * math.pi * freq * math.cos(ph), -w_amp[1] * 2.0 * math.pi * freq * math.sin(ph), 0.0])
        a_b = np.array([a_amp[0] * math.sin(ph), a_amp[1] * math.cos(ph), 0.0])

        if side == "B":
            g_new = g + C_B.T @ w_b
            a_new = a + C_B.T @ a_b
        else:
            # Rigid-body transport to platform (assuming small R_BP ~ I for disturbance injection)
            a_p = a_b + np.cross(alpha_b, r_BP) + np.cross(w_b, np.cross(w_b, r_BP))
            g_new = g + C_P.T @ w_b
            a_new = a + C_P.T @ a_p
        out.append((avail, 0, side, src, h, g_new, a_new))
    return out


def eval_moving_base_regime() -> list[dict]:
    cal = load_calibration()
    geom = load_geometry()
    pairs, meta = load_causal_pairs("A085")
    sust_pairs = [p for p in pairs if p["phase"] == "sustained"]
    events_fixed, _ = build_exact_replay_stream("A085")
    events_moving = inject_base_disturbance(events_fixed, cal, meta["phase_win"].on_start_ns)

    regime_cfgs = {
        "gyro_only": V3Config(accel_mode="gyro_only", use_online_bias=False, use_time_sync=False, use_closed_chain=True, use_ccsv_gate=False),
        "platform_acc": V3Config(accel_mode="platform_acc", use_online_bias=True, use_time_sync=True, use_closed_chain=True, use_ccsv_gate=False),
        "dual_acc": V3Config(accel_mode="dual_acc", use_online_bias=True, use_time_sync=True, use_closed_chain=True, use_ccsv_gate=False),
        "v3_adaptive": V3Config(accel_mode="adaptive", use_online_bias=True, use_time_sync=True, use_closed_chain=True, use_ccsv_gate=False),
    }

    rows = []
    for reg_name, evs in (("fixed_base", events_fixed), ("moving_base", events_moving)):
        for mname, cfg in regime_cfgs.items():
            est = V3AdaptiveEstimator(cal, geom, cfg)
            pkts = {}
            for ev in evs:
                if ev[1] == 0:
                    avail, _, side, src, h, g, a = ev
                    pkt = est.on_imu(side, src, g, a, available_ns=avail, source_id_ns=h)
                    if pkt is not None:
                        pkts[int(pkt["stamp_ns"])] = pkt
                else:
                    est.on_joint_feedback(ev[3])
            stamps = sorted(pkts.keys())
            errs, alphas = [], []
            for p in sust_pairs:
                st = p["state_ns"]
                pkt = pkts.get(st) or pkts[stamps[max(0, int(np.searchsorted(stamps, st)) - 1)]]
                errs.append(float(pkt["q_pred_m"][p["axis"] - 1]) - p["q_meas_m"])
                alphas.append(float(pkt.get("alpha_B", 0.0)))
            m = compute_metrics(np.asarray(errs))
            rows.append(dict(
                regime=reg_name,
                mode=mname,
                n=m["n"],
                sust_rmse_um=round(m["rmse_um"], 4),
                sust_mae_um=round(m["mae_um"], 4),
                mean_alpha_B=round(float(np.mean(alphas)), 4),
            ))
            print(f"Regime {reg_name:11s} | {mname:13s}: RMSE={m['rmse_um']:.4f} um, mean_alpha_B={np.mean(alphas):.4f}")
    return rows


def main() -> None:
    tasks = [(s, m, cfg) for s in SESSIONS for m, cfg in MODES.items()]
    with ProcessPoolExecutor(max_workers=8) as ex:
        raw_res = list(ex.map(run_v3_mode, tasks))

    by_sm = {(s, m): (errs, al, rba) for s, m, errs, al, rba in raw_res}

    rows = []
    for sname in SESSIONS:
        pairs, _ = load_causal_pairs(sname)
        t0_ns = pairs[0]["target_rx_ns"] if pairs else 0

        # Build online baseline error dicts
        on_errs = {
            "encoder_cv": {(p["target_cycle"], p["axis"]): p["encoder_cv_q_m"] - p["q_meas_m"] for p in pairs},
            "dual_gyro": {(p["target_cycle"], p["axis"]): p["dual_gyro_q_m"] - p["q_meas_m"] for p in pairs},
            "ccsv_full": {(p["target_cycle"], p["axis"]): p["ccsv_q_m"] - p["q_meas_m"] for p in pairs},
        }
        all_methods = ["encoder_cv", "dual_gyro", "ccsv_full"] + list(MODES.keys())

        for ph in ("static", "transition", "sustained", "recovery", "all"):
            sub = pairs if ph == "all" else [p for p in pairs if p["phase"] == ph]
            if not sub:
                continue
            keys = [(p["target_cycle"], p["axis"]) for p in sub]
            blks = np.array([int((p["target_rx_ns"] - t0_ns) // 1_000_000_000) for p in sub], dtype=np.int64)

            for mname in all_methods:
                if mname in on_errs:
                    edict, al, rba = on_errs[mname], 0.0, 0.0
                else:
                    edict, al, rba = by_sm[(sname, mname)]

                e_list, b_list, g_list, c_list = [], [], [], []
                for k, blk in zip(keys, blks):
                    if k in edict:
                        e_list.append(edict[k])
                        b_list.append(blk)
                        g_list.append(on_errs["dual_gyro"][k])
                        c_list.append(on_errs["encoder_cv"][k])

                e_arr = np.asarray(e_list, dtype=float)
                valid_mask = np.isfinite(e_arr)
                e_arr = e_arr[valid_mask]
                b_arr = np.asarray(b_list)[valid_mask]
                g_arr = np.asarray(g_list)[valid_mask]
                c_arr = np.asarray(c_list)[valid_mask]
                if e_arr.size == 0:
                    continue

                met = compute_metrics(e_arr)
                gain_gy, gy_lo, gy_hi = block_bootstrap_gain_ci(e_arr, g_arr, b_arr)
                gain_cv, cv_lo, cv_hi = block_bootstrap_gain_ci(e_arr, c_arr, b_arr)

                ublks = np.unique(b_arr)
                p_gy = float("nan")
                if len(ublks) >= 6 and mname != "dual_gyro":
                    d_gy = [np.sqrt(np.mean(g_arr[b_arr == b] ** 2)) - np.sqrt(np.mean(e_arr[b_arr == b] ** 2)) for b in ublks]
                    try:
                        p_gy = float(wilcoxon(d_gy).pvalue)
                    except Exception:
                        pass

                rows.append(dict(
                    session=sname,
                    phase=ph,
                    method=mname,
                    n=met["n"],
                    valid_frac=round(float(np.mean(valid_mask)), 4),
                    rmse_um=round(met["rmse_um"], 4),
                    mae_um=round(met["mae_um"], 4),
                    bias_um=round(met["bias_um"], 4),
                    p95_um=round(met["p95_um"], 4),
                    gain_vs_gyro_pct=round(gain_gy, 4),
                    ci95_vs_gyro=f"[{gy_lo:.3f}, {gy_hi:.3f}]" if np.isfinite(gy_lo) else "",
                    wilcoxon_p_vs_gyro=round(p_gy, 5) if np.isfinite(p_gy) else "",
                    gain_vs_cv_pct=round(gain_cv, 4),
                    ci95_vs_cv=f"[{cv_lo:.3f}, {cv_hi:.3f}]" if np.isfinite(cv_lo) else "",
                    mean_alpha_B=round(al, 4),
                    mean_res_ba_P=round(rba, 5),
                ))

    out_csv = HERE / "v3_exp2_ablations.csv"
    with out_csv.open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    print(f"Saved {out_csv}")

    reg_rows = eval_moving_base_regime()
    reg_csv = HERE / "v3_exp3_base_regimes.csv"
    with reg_csv.open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(reg_rows[0].keys()))
        w.writeheader()
        w.writerows(reg_rows)
    print(f"Saved {reg_csv}")

    # Plot Figure 2: V3 Ablations vs Dual Gyro (95% CI) on A085 & A086_3 sustained
    fig, axes = plt.subplots(1, 2, figsize=(13.5, 5.2), layout="constrained")
    comp_methods = ["ccsv_full", "platform_acc", "bias_comp", "v3_full_ungated", "v3_full_gated"]
    lbls = ["CCSV\nFull", "Platform\nAcc", "Bias\nComp", "V3\nUngated", "V3\nGated"]
    x = np.arange(len(comp_methods))
    for j, sname in enumerate(("A085", "A086_3")):
        pts, elo, ehi = [], [], []
        for m in comp_methods:
            r = [row for row in rows if row["session"] == sname and row["phase"] == "sustained" and row["method"] == m][0]
            pt = float(r["gain_vs_gyro_pct"])
            lo, hi = [float(v) for v in r["ci95_vs_gyro"].strip("[]").split(",")]
            pts.append(pt)
            elo.append(max(0.0, pt - lo))
            ehi.append(max(0.0, hi - pt))
        axes[0].errorbar(x + (j - 0.5) * 0.2, pts, yerr=[elo, ehi], fmt="o", capsize=4, label=sname)
    axes[0].axhline(0.0, color="k", ls="--", lw=1.0)
    axes[0].set_xticks(x)
    axes[0].set_xticklabels(lbls)
    axes[0].set_ylabel("RMSE Reduction vs Dual Gyro (%)")
    axes[0].set_title("Sustained Motion Gain vs Dual Gyro (1s Block-Bootstrap 95% CI)")
    axes[0].legend()
    axes[0].grid(alpha=0.3)

    # Right panel: Fixed-base vs Moving-base regime comparison
    reg_modes = ["gyro_only", "platform_acc", "dual_acc", "v3_adaptive"]
    xr = np.arange(len(reg_modes))
    w = 0.35
    for j, reg in enumerate(("fixed_base", "moving_base")):
        vals = [float([r["sust_rmse_um"] for r in reg_rows if r["regime"] == reg and r["mode"] == m][0]) for m in reg_modes]
        axes[1].bar(xr + (j - 0.5) * w, vals, w, label=reg.replace("_", " ").title())
    axes[1].set_xticks(xr)
    axes[1].set_xticklabels(["Gyro\nOnly", "Platform\nAcc", "Dual\nAcc", "V3\nAdaptive"])
    axes[1].set_ylabel("Sustained RMSE (µm)")
    axes[1].set_title("Base-Fixed (Real A08.5) vs Base-Moving (2.5 Hz Disturbance)")
    axes[1].legend()
    axes[1].grid(axis="y", alpha=0.3)

    fig.savefig(HERE / "v3_fig2_ablations_and_regimes.png", dpi=160)
    plt.close(fig)
    print("Saved v3_fig2_ablations_and_regimes.png")


if __name__ == "__main__":
    main()
