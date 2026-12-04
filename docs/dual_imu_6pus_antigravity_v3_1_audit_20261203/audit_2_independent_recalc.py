"""Audit 2: Independent recalculation of time-compensation vs Dual-IMU contribution.

Decomposes:
1. Pure Time-Compensation / Staleness-Removal contribution:
   - Causal state_age (consume_ns - state_ns): strictly causal, zero future data.
   - Fixed lookahead (+12 ms fitted ONLY on A08.5, frozen on A08.6): target-horizon shift.
2. Pure Algorithmic contribution at EQUAL horizon (state_ns or consume_ns):
   - Dual Gyro vs Encoder CV
   - Platform Acc vs Dual Gyro
   - Bias Comp vs Platform Acc
3. Full statistics: RMSE, MAE, Bias, P95, 1s block-bootstrap 95% CI, and N_eff independent blocks.
"""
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

from audit_common import (  # noqa: E402
    SESSIONS,
    block_bootstrap_ci,
    build_raw_replay_stream,
    compute_metrics,
    load_calibration,
    load_raw_causal_pairs as load_causal_pairs,
    load_geometry,
    make_kinematics,
)
from ccsv_verifier_v2 import CcsvConfigV2  # noqa: E402
from estimation import GeometryStream  # noqa: E402
from fast_line import FastCausalLine  # noqa: E402
from initialization import endpoint_from_mechanical  # noqa: E402
from model import inputs, mechanical, pose as model_pose  # noqa: E402
from online_estimator_v2 import CcsvOnlineEstimatorV2  # noqa: E402
from reuse_c import extrinsics  # noqa: E402


def run_raw_platform_acc_replay(sname: str):
    """Independent replay of CcsvOnlineEstimatorV2 with Base Acc replaced by quiet gravity prior."""
    cal = load_calibration()
    geom = load_geometry()
    kin = make_kinematics()
    pairs, _ = load_causal_pairs(sname)
    events, _ = build_raw_replay_stream(sname)

    C_B = np.asarray(cal["C_B_IB"], float)
    baB = np.asarray(cal["biases"]["accel_bias_B"], float)

    # Compute quiet gravity in B frame strictly from initial static samples before motion_start
    # Using only first 2.0s of Shadow ON (causally available before any motion prompt)
    on_t0 = min(p["anchor_ns"] for p in pairs)
    quiet_samples = [
        C_B @ (ev[6] - baB)
        for ev in events
        if ev[1] == 0 and ev[2] == "B" and on_t0 <= ev[0] < on_t0 + 2_000_000_000
    ]
    quiet_g_B = np.mean(quiet_samples, axis=0)
    aB_static = baB + C_B.T @ quiet_g_B

    est = CcsvOnlineEstimatorV2(cal, geom, CcsvConfigV2())
    snap_cache = {}
    for ev in events:
        if ev[1] == 0:
            avail, _, side, src, h, g, a = ev
            a_use = aB_static if side == "B" else a
            pkt = est.on_imu(side, src, g, a_use, available_ns=avail, source_id_ns=h)
            if pkt is not None and est._anchor is not None and est._live_state is not None:
                st = int(pkt["stamp_ns"])
                an = est._anchor
                p_acc, _ = model_pose(est._live_state, est.cal)
                raw_eff = dict(gB=g, aB=aB_static, gP=est._live_raw["gP"], aP=est._live_raw["aP"]) if est._live_raw else None
                if raw_eff is not None:
                    _, _, v_acc, nu_gyro, _ = mechanical(est._live_state, est.cal, raw_eff)
                else:
                    v_acc, nu_gyro = an.v0, an.nu0
                snap_cache[st] = dict(
                    anchor_ns=an.anchor_ns,
                    p0=an.p0.copy(),
                    R0=an.R0.copy(),
                    v0=an.v0.copy(),
                    nu0=an.nu0.copy(),
                    p_acc=p_acc.copy(),
                    v_acc=v_acc.copy(),
                    R_gyro=est._live_rot_d.copy(),
                    nu_gyro=nu_gyro.copy(),
                )
        else:
            est.on_joint_feedback(ev[3])

    stamps = sorted(snap_cache.keys())
    matched = []
    for p in pairs:
        st = p["state_ns"]
        sc = snap_cache.get(st)
        if sc is None:
            idx = int(np.searchsorted(stamps, st)) - 1
            if idx < 0:
                continue
            sc = snap_cache[stamps[idx]]
            st = stamps[idx]
        matched.append((p, st, sc))

    # Evaluate 3 horizons:
    # 1) lead = 0 (at state_ns)
    # 2) causal_state_age = consume_ns - state_ns (at consume_ns, strictly causal)
    # 3) fixed_+12ms (fitted on A08.5 only, frozen on A08.6)
    horizons = [("at_state_ns_0ms", 0.0, False), ("causal_consume_ns", 0.0, True), ("frozen_lookahead_12ms", 0.012, False)]
    err_store = {}
    for hname, fixed_s, use_sa in horizons:
        for mname in ("encoder_cv", "dual_gyro", "platform_acc"):
            err_store[(hname, mname)] = []

        for p, st, sc in matched:
            ax = p["axis"] - 1
            qm = p["q_meas_m"]
            lead_s = (p["consume_ns"] - p["state_ns"]) * 1e-9 if use_sa else fixed_s
            el = (st - sc["anchor_ns"]) * 1e-9 + lead_s

            p_cv = sc["p0"] + el * sc["v0"]
            R_cv = Rotation.from_rotvec(el * sc["nu0"]).as_matrix() @ sc["R0"]
            p_pa = sc["p_acc"] + lead_s * sc["v0"]
            R_gy = Rotation.from_rotvec(lead_s * sc["nu0"]).as_matrix() @ sc["R_gyro"]

            q_cv = kin.inverse_kinematics(np.r_[p_cv, Rotation.from_matrix(R_cv).as_euler("xyz")])
            q_gy = kin.inverse_kinematics(np.r_[p_cv, Rotation.from_matrix(R_gy).as_euler("xyz")])
            q_pa = kin.inverse_kinematics(np.r_[p_pa, Rotation.from_matrix(R_gy).as_euler("xyz")])

            err_store[(hname, "encoder_cv")].append(float(q_cv[ax]) - qm)
            err_store[(hname, "dual_gyro")].append(float(q_gy[ax]) - qm)
            err_store[(hname, "platform_acc")].append(float(q_pa[ax]) - qm)

    return sname, matched, err_store


def main() -> None:
    with ProcessPoolExecutor(max_workers=4) as ex:
        results = list(ex.map(run_raw_platform_acc_replay, list(SESSIONS.keys())))

    metric_rows = []
    decomp_rows = []

    for sname, matched, err_store in results:
        t0_ns = matched[0][0]["target_rx_ns"] if matched else 0
        phases_arr = np.array([p["phase"] for p, _, _ in matched])
        blks_all = np.array([int((p["target_rx_ns"] - t0_ns) // 1_000_000_000) for p, _, _ in matched], dtype=np.int64)

        for ph in ("static", "sustained", "all"):
            mask = np.ones(len(matched), dtype=bool) if ph == "all" else (phases_arr == ph)
            if not np.any(mask):
                continue
            blks = blks_all[mask]

            for hname in ("at_state_ns_0ms", "causal_consume_ns", "frozen_lookahead_12ms"):
                for mname in ("encoder_cv", "dual_gyro", "platform_acc"):
                    e_arr = np.asarray(err_store[(hname, mname)], dtype=float)[mask]
                    met = compute_metrics(e_arr)
                    # Compare against encoder_cv at the SAME horizon, and against at_state_ns_0ms of SAME method
                    e_cv_same = np.asarray(err_store[(hname, "encoder_cv")], dtype=float)[mask]
                    e_gy_same = np.asarray(err_store[(hname, "dual_gyro")], dtype=float)[mask]
                    e_same_0ms = np.asarray(err_store[("at_state_ns_0ms", mname)], dtype=float)[mask]

                    ci_cv = block_bootstrap_ci(e_arr, e_cv_same, blks)
                    ci_gy = block_bootstrap_ci(e_arr, e_gy_same, blks)
                    ci_tc = block_bootstrap_ci(e_arr, e_same_0ms, blks)

                    metric_rows.append(dict(
                        session=sname,
                        role="dev" if sname == "A085" else "held_out",
                        phase=ph,
                        horizon=hname,
                        method=mname,
                        n=met["n"],
                        n_blocks=ci_cv["n_blocks"],
                        n_eff_blocks=ci_cv["n_eff_blocks"],
                        rmse_um=round(met["rmse_um"], 4),
                        mae_um=round(met["mae_um"], 4),
                        bias_um=round(met["bias_um"], 4),
                        p95_um=round(met["p95_um"], 4),
                        gain_vs_cv_same_h_pct=round(ci_cv["gain_pct"], 4),
                        ci95_vs_cv=f"[{ci_cv['ci_lo']:.3f}, {ci_cv['ci_hi']:.3f}]",
                        gain_vs_gyro_same_h_pct=round(ci_gy["gain_pct"], 4),
                        ci95_vs_gyro=f"[{ci_gy['ci_lo']:.3f}, {ci_gy['ci_hi']:.3f}]",
                        time_comp_gain_pct=round(ci_tc["gain_pct"], 4),
                        ci95_time_comp=f"[{ci_tc['ci_lo']:.3f}, {ci_tc['ci_hi']:.3f}]",
                    ))

            # Explicit decomposition summary for sustained (or static for A086_2)
            if (sname == "A086_2" and ph == "static") or (sname != "A086_2" and ph == "sustained"):
                e_cv0 = np.asarray(err_store[("at_state_ns_0ms", "encoder_cv")], dtype=float)[mask]
                e_gy0 = np.asarray(err_store[("at_state_ns_0ms", "dual_gyro")], dtype=float)[mask]
                e_pa0 = np.asarray(err_store[("at_state_ns_0ms", "platform_acc")], dtype=float)[mask]
                e_cv_c = np.asarray(err_store[("causal_consume_ns", "encoder_cv")], dtype=float)[mask]
                e_gy_c = np.asarray(err_store[("causal_consume_ns", "dual_gyro")], dtype=float)[mask]
                e_pa_c = np.asarray(err_store[("causal_consume_ns", "platform_acc")], dtype=float)[mask]

                tc_only = block_bootstrap_ci(e_cv_c, e_cv0, blks)
                gyro_at_c = block_bootstrap_ci(e_gy_c, e_cv_c, blks)
                pa_at_c = block_bootstrap_ci(e_pa_c, e_gy_c, blks)
                total_gain = block_bootstrap_ci(e_pa_c, e_cv0, blks)
                decomp_rows.append(dict(
                    session=sname, role="dev" if sname == "A085" else "held_out", phase=ph,
                    n=len(e_cv0), n_blocks=tc_only["n_blocks"], n_eff_blocks=tc_only["n_eff_blocks"],
                    cv_0ms_um=round(compute_metrics(e_cv0)["rmse_um"], 3),
                    pa_consume_um=round(compute_metrics(e_pa_c)["rmse_um"], 3),
                    total_gain_pct=round(total_gain["gain_pct"], 3),
                    total_ci95=f"[{total_gain['ci_lo']:.2f}, {total_gain['ci_hi']:.2f}]",
                    time_comp_only_pct=round(tc_only["gain_pct"], 3),
                    time_comp_ci95=f"[{tc_only['ci_lo']:.2f}, {tc_only['ci_hi']:.2f}]",
                    dual_gyro_at_consume_pct=round(gyro_at_c["gain_pct"], 3),
                    dual_gyro_ci95=f"[{gyro_at_c['ci_lo']:.2f}, {gyro_at_c['ci_hi']:.2f}]",
                    plat_acc_at_consume_pct=round(pa_at_c["gain_pct"], 3),
                    plat_acc_ci95=f"[{pa_at_c['ci_lo']:.2f}, {pa_at_c['ci_hi']:.2f}]",
                ))

    with (HERE / "audit_2_full_metrics.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(metric_rows[0].keys()))
        w.writeheader()
        w.writerows(metric_rows)

    with (HERE / "audit_3_contribution_decomposition.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(decomp_rows[0].keys()))
        w.writeheader()
        w.writerows(decomp_rows)

    print("Saved audit_2_full_metrics.csv and audit_3_contribution_decomposition.csv")
    for d in decomp_rows:
        print(d)

    # Plot Figure 1: Contribution Decomposition (Time Comp vs Dual Gyro vs Platform Acc)
    fig, axes = plt.subplots(1, 2, figsize=(13.5, 5.2), layout="constrained")
    dyn = [d for d in decomp_rows if d["phase"] == "sustained"]
    x = np.arange(len(dyn))
    w = 0.25
    axes[0].bar(x - w, [d["time_comp_only_pct"] for d in dyn], w, label="1. Causal Time Comp (state->consume)")
    axes[0].bar(x, [d["dual_gyro_at_consume_pct"] for d in dyn], w, label="2. Dual Gyro vs CV (at consume_ns)")
    axes[0].bar(x + w, [d["plat_acc_at_consume_pct"] for d in dyn], w, label="3. Platform Acc vs Dual Gyro (at consume_ns)")
    axes[0].set_xticks(x)
    axes[0].set_xticklabels([f"{d['session']}\n(n_blk={d['n_blocks']}, n_eff={d['n_eff_blocks']})" for d in dyn])
    axes[0].set_ylabel("RMSE Reduction (%)")
    axes[0].set_title("Strict Decomposition: Time Comp vs Dual-IMU Fusion")
    axes[0].legend(fontsize=8)
    axes[0].grid(axis="y", alpha=0.3)

    # Right panel: RMSE across horizons (0ms vs causal consume_ns vs frozen +12ms)
    h_keys = ["at_state_ns_0ms", "causal_consume_ns", "frozen_lookahead_12ms"]
    xh = np.arange(len(h_keys))
    for j, sname in enumerate(("A085", "A086_3", "A086_1")):
        vals = [float([r["rmse_um"] for r in metric_rows if r["session"] == sname and r["phase"] == "sustained" and r["horizon"] == h and r["method"] == "platform_acc"][0]) for h in h_keys]
        axes[1].plot(xh, vals, "o-", label=f"{sname} ({'Dev' if sname=='A085' else 'Held-out'})")
    axes[1].set_xticks(xh)
    axes[1].set_xticklabels(["state_ns\n(0 ms)", "Causal consume_ns\n(~7.5 ms)", "Frozen Lookahead\n(+12 ms)"])
    axes[1].set_ylabel("Sustained RMSE (µm)")
    axes[1].set_title("Frozen Parameter Validation: Dev (A08.5) -> Held-out (A08.6)")
    axes[1].legend()
    axes[1].grid(alpha=0.3)

    fig.savefig(HERE / "audit_fig1_decomposition.png", dpi=160)
    plt.close(fig)
    print("Saved audit_fig1_decomposition.png")


if __name__ == "__main__":
    main()
