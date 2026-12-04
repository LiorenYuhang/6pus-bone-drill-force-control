"""V3.1 Exp 2: Independent contribution of Bias Comp, V3 Ungated, and Closed-Chain ON/OFF audit."""
from __future__ import annotations

from concurrent.futures import ProcessPoolExecutor
import csv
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

from v3_1_common import (  # noqa: E402
    SESSIONS,
    block_bootstrap_gain_ci,
    build_exact_replay_stream,
    compute_metrics,
    load_calibration,
    load_causal_pairs,
    load_geometry,
    make_kinematics,
)
from v3_estimator import V3AdaptiveEstimator, V3Config  # noqa: E402
from model import pose as model_pose  # noqa: E402

MODES = {
    "gyro_only": V3Config(accel_mode="gyro_only", use_online_bias=False, use_time_sync=False, use_closed_chain=True, use_ccsv_gate=False),
    "platform_acc": V3Config(accel_mode="platform_acc", use_online_bias=False, use_time_sync=False, use_closed_chain=True, use_ccsv_gate=False),
    "bias_comp": V3Config(accel_mode="platform_acc", use_online_bias=True, use_time_sync=False, use_closed_chain=True, use_ccsv_gate=False),
    "v3_ungated": V3Config(accel_mode="adaptive", use_online_bias=True, use_time_sync=True, use_closed_chain=True, use_ccsv_gate=False),
    "v3_gated": V3Config(accel_mode="adaptive", use_online_bias=True, use_time_sync=True, use_closed_chain=True, use_ccsv_gate=True),
    "closed_chain_off": V3Config(accel_mode="adaptive", use_online_bias=True, use_time_sync=True, use_closed_chain=False, use_ccsv_gate=False),
}


def eval_mode(args):
    sname, mname, cfg = args
    cal = load_calibration()
    geom = load_geometry()
    kin = make_kinematics()
    pairs, _ = load_causal_pairs(sname)
    events, _ = build_exact_replay_stream(sname)

    est = V3AdaptiveEstimator(cal, geom, cfg)
    pkts = {}
    extra = {}
    for ev in events:
        if ev[1] == 0:
            avail, _, side, src, h, g, a = ev
            pkt = est.on_imu(side, src, g, a, available_ns=avail, source_id_ns=h)
            if pkt is not None:
                st = int(pkt["stamp_ns"])
                pkts[st] = pkt
                if est._anchor is not None and est._live_state is not None:
                    p_acc, _ = model_pose(est._live_state, est.cal)
                    extra[st] = dict(p_acc=p_acc.copy(), R_gyro=est._live_rot_d.copy(), v0=est._anchor["v0"].copy(), nu0=est._anchor["nu0"].copy())
        else:
            est.on_joint_feedback(ev[3])

    stamps = sorted(pkts.keys())
    errs_st, errs_sa = {}, {}
    res_bas = []
    for p in pairs:
        st = p["state_ns"]
        pkt = pkts.get(st)
        if pkt is None:
            idx = int(np.searchsorted(stamps, st)) - 1
            if idx < 0:
                continue
            st = stamps[idx]
            pkt = pkts[st]
        key = (p["target_cycle"], p["axis"])
        errs_st[key] = float(pkt["q_pred_m"][p["axis"] - 1]) - p["q_meas_m"]

        if mname != "closed_chain_off" and mname != "v3_gated" and st in extra:
            ex = extra[st]
            lead_s = (p["consume_ns"] - p["state_ns"]) * 1e-9
            p_fwd = (ex["p_acc"] if mname != "gyro_only" else pkt_p_cv(est, st, ex))
            # Actually use v0, nu0 causal extrapolation for state_age
            p_fwd = ex["p_acc"] + lead_s * ex["v0"]
            R_fwd = Rotation.from_rotvec(lead_s * ex["nu0"]).as_matrix() @ ex["R_gyro"]
            q_fwd = kin.inverse_kinematics(np.r_[p_fwd, Rotation.from_matrix(R_fwd).as_euler("xyz")])
            errs_sa[key] = float(q_fwd[p["axis"] - 1]) - p["q_meas_m"]

        if "res_ba_P_norm" in pkt:
            res_bas.append(float(pkt["res_ba_P_norm"]))

    return sname, mname, errs_st, errs_sa, float(np.max(res_bas)) if res_bas else 0.0


def pkt_p_cv(est, st, ex):
    return ex["p_acc"]


def main() -> None:
    tasks = [(s, m, cfg) for s in SESSIONS for m, cfg in MODES.items()]
    with ProcessPoolExecutor(max_workers=8) as ex:
        res_list = list(ex.map(eval_mode, tasks))

    by_sm = {(s, m): (est, esa, rba) for s, m, est, esa, rba in res_list}

    rows = []
    bias_paired_rows = []
    for sname in SESSIONS:
        pairs, _ = load_causal_pairs(sname)
        t0_ns = pairs[0]["target_rx_ns"] if pairs else 0
        for ph in ("static", "sustained", "all"):
            sub = pairs if ph == "all" else [p for p in pairs if p["phase"] == ph]
            if not sub:
                continue
            keys = [(p["target_cycle"], p["axis"]) for p in sub]
            blks = np.array([int((p["target_rx_ns"] - t0_ns) // 1_000_000_000) for p in sub], dtype=np.int64)
            gy_dict = by_sm[(sname, "gyro_only")][0]
            pa_dict = by_sm[(sname, "platform_acc")][0]

            for mname in MODES:
                edict, _, rba_max = by_sm[(sname, mname)]
                e_arr = np.array([edict[k] for k in keys], dtype=float)
                g_arr = np.array([gy_dict[k] for k in keys], dtype=float)
                p_arr = np.array([pa_dict[k] for k in keys], dtype=float)
                met = compute_metrics(e_arr)
                g_gy, lo_gy, hi_gy = block_bootstrap_gain_ci(e_arr, g_arr, blks)
                g_pa, lo_pa, hi_pa = block_bootstrap_gain_ci(e_arr, p_arr, blks)

                ublks = np.unique(blks)
                p_val_gy, p_val_pa = float("nan"), float("nan")
                if len(ublks) >= 6:
                    if mname != "gyro_only":
                        try:
                            p_val_gy = float(wilcoxon([np.sqrt(np.mean(g_arr[blks == b] ** 2)) - np.sqrt(np.mean(e_arr[blks == b] ** 2)) for b in ublks]).pvalue)
                        except Exception:
                            pass
                    if mname in ("bias_comp", "v3_ungated"):
                        try:
                            p_val_pa = float(wilcoxon([np.sqrt(np.mean(p_arr[blks == b] ** 2)) - np.sqrt(np.mean(e_arr[blks == b] ** 2)) for b in ublks]).pvalue)
                        except Exception:
                            pass

                rows.append(dict(
                    session=sname, phase=ph, method=mname, n=met["n"],
                    rmse_um=round(met["rmse_um"], 4), mae_um=round(met["mae_um"], 4), bias_um=round(met["bias_um"], 4),
                    gain_vs_gyro_pct=round(g_gy, 4), ci95_vs_gyro=f"[{lo_gy:.3f}, {hi_gy:.3f}]", p_vs_gyro=round(p_val_gy, 5) if np.isfinite(p_val_gy) else "",
                    gain_vs_plat_acc_pct=round(g_pa, 4), ci95_vs_plat_acc=f"[{lo_pa:.3f}, {hi_pa:.3f}]", p_vs_plat_acc=round(p_val_pa, 5) if np.isfinite(p_val_pa) else "",
                    max_res_ba_P_mps2=round(rba_max, 5),
                ))
                if mname in ("bias_comp", "v3_ungated") and ph in ("sustained", "static"):
                    bias_paired_rows.append((sname, ph, mname, met["rmse_um"], g_pa, lo_pa, hi_pa, p_val_pa, rba_max))

    out_csv = HERE / "v3_1_exp2_ablations.csv"
    with out_csv.open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    print(f"Saved {out_csv}")
    print("\n=== Bias Comp & V3 Ungated vs Platform Acc (Incremental Contribution) ===")
    for item in bias_paired_rows:
        print(f"  {item[0]:6s} {item[1]:9s} {item[2]:10s}: RMSE={item[3]:.4f}, gain/PlatAcc={item[4]:+.4f}% [{item[5]:.3f}, {item[6]:.3f}] p={item[7]} (max|ba_res|={item[8]:.4f} m/s^2)")

    # Plot Figure 2: Bias Comp & V3 Ungated incremental gain over Platform Acc
    fig, ax = plt.subplots(figsize=(9.5, 4.8), layout="constrained")
    targets = [x for x in bias_paired_rows if (x[0] in ("A085", "A086_3", "A086_1") and x[1] == "sustained") or (x[0] == "A086_2" and x[1] == "static")]
    x = np.arange(len(targets))
    pts = [t[4] for t in targets]
    elo = [max(0.0, t[4] - t[5]) for t in targets]
    ehi = [max(0.0, t[6] - t[4]) for t in targets]
    ax.errorbar(x, pts, yerr=[elo, ehi], fmt="o", capsize=5, lw=1.6)
    ax.axhline(0.0, color="k", ls="--", lw=1.0)
    ax.set_xticks(x)
    ax.set_xticklabels([f"{t[0]}\n{t[2]}" for t in targets], rotation=25, ha="right")
    ax.set_ylabel("Incremental RMSE Reduction vs Platform Acc (%)")
    ax.set_title("Does Online Bias Comp Add Independent Value Over Platform Acc?")
    ax.grid(alpha=0.3)
    fig.savefig(HERE / "v3_1_fig2_bias_incremental.png", dpi=160)
    plt.close(fig)
    print("Saved v3_1_fig2_bias_incremental.png")


if __name__ == "__main__":
    main()
