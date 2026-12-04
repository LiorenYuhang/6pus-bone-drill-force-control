"""V3.1 Exp 1: Expanded time-compensation sweep on dev set (A08.5) & held-out validation (A08.6).

Also evaluates strictly causal Force-entry state_age compensation: lead_s = consume_ns - state_ns.
All methods (Encoder CV, Dual Gyro, Platform Acc, V3) are evaluated on identical samples & horizons.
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

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from v3_1_common import (  # noqa: E402
    SESSIONS,
    build_exact_replay_stream,
    compute_metrics,
    load_calibration,
    load_causal_pairs,
    load_geometry,
    make_kinematics,
)
from v3_estimator import V3AdaptiveEstimator, V3Config  # noqa: E402
from model import pose as model_pose  # noqa: E402


def eval_session_at_leads(sname: str):
    cal = load_calibration()
    geom = load_geometry()
    kin = make_kinematics()
    pairs, _ = load_causal_pairs(sname)
    events, _ = build_exact_replay_stream(sname)

    # Run Platform Acc (ungated) once to capture anchor, velocity, R_gyro, and state at every state_ns
    cfg = V3Config(accel_mode="platform_acc", use_online_bias=False, use_time_sync=True, use_closed_chain=True, use_ccsv_gate=False)
    est = V3AdaptiveEstimator(cal, geom, cfg)

    snap_cache = {}
    for ev in events:
        if ev[1] == 0:
            avail, _, side, src, h, g, a = ev
            pkt = est.on_imu(side, src, g, a, available_ns=avail, source_id_ns=h)
            if pkt is not None and est._anchor is not None and est._live_state is not None:
                st = int(pkt["stamp_ns"])
                an = est._anchor
                p_acc, _ = model_pose(est._live_state, est.cal)
                R_gyro = est._live_rot_d.copy()
                # Also compute mechanical velocity v_acc, nu_gyro for causal forward propagation
                snap_cache[st] = dict(
                    anchor_ns=an["anchor_ns"],
                    p0=an["p0"].copy(),
                    R0=an["R0"].copy(),
                    v0=an["v0"].copy(),
                    nu0=an["nu0"].copy(),
                    p_acc=p_acc.copy(),
                    R_gyro=R_gyro,
                )
        else:
            est.on_joint_feedback(ev[3])

    stamps = sorted(snap_cache.keys())
    leads_ms = [-4.0, -2.0, 0.0, 2.0, 4.0, 6.0, 8.0, 10.0, 12.0, 14.0, 16.0]

    # Pre-match each causal pair to its exact state_ns snapshot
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

    rows = []
    # Evaluate fixed leads + causal state_age (= consume_ns - state_ns)
    configs = [(f"fixed_{lm:+.0f}ms", lm * 1e-3, False) for lm in leads_ms]
    configs.append(("causal_state_age", 0.0, True))

    for label, fixed_lead_s, use_state_age in configs:
        for ph_target in ("sustained", "static", "all"):
            sub = [(p, st, sc) for p, st, sc in matched if (ph_target == "all" or p["phase"] == ph_target)]
            if not sub:
                continue
            e_cv, e_gy, e_pa = [], [], []
            for p, st, sc in sub:
                ax = p["axis"] - 1
                qm = p["q_meas_m"]
                lead_s = (p["consume_ns"] - p["state_ns"]) * 1e-9 if use_state_age else fixed_lead_s
                el = (st - sc["anchor_ns"]) * 1e-9 + lead_s

                p_cv = sc["p0"] + el * sc["v0"]
                R_cv = Rotation.from_rotvec(el * sc["nu0"]).as_matrix() @ sc["R0"]
                # Propagate p_acc, R_gyro forward by lead_s using anchor velocity & gyro rate
                p_pa = sc["p_acc"] + lead_s * sc["v0"]
                R_gy = Rotation.from_rotvec(lead_s * sc["nu0"]).as_matrix() @ sc["R_gyro"]

                q_cv = kin.inverse_kinematics(np.r_[p_cv, Rotation.from_matrix(R_cv).as_euler("xyz")])
                q_gy = kin.inverse_kinematics(np.r_[p_cv, Rotation.from_matrix(R_gy).as_euler("xyz")])
                q_pa = kin.inverse_kinematics(np.r_[p_pa, Rotation.from_matrix(R_gy).as_euler("xyz")])

                e_cv.append(float(q_cv[ax]) - qm)
                e_gy.append(float(q_gy[ax]) - qm)
                e_pa.append(float(q_pa[ax]) - qm)

            m_cv = compute_metrics(np.asarray(e_cv))
            m_gy = compute_metrics(np.asarray(e_gy))
            m_pa = compute_metrics(np.asarray(e_pa))
            rows.append(dict(
                session=sname,
                role="dev" if sname == "A085" else "held_out",
                phase=ph_target,
                comp_mode=label,
                lead_ms=round(float(np.mean([(p["consume_ns"] - p["state_ns"]) * 1e-6 for p, _, _ in sub])) if use_state_age else fixed_lead_s * 1e3, 3),
                n=m_cv["n"],
                cv_rmse_um=round(m_cv["rmse_um"], 4),
                gyro_rmse_um=round(m_gy["rmse_um"], 4),
                plat_acc_rmse_um=round(m_pa["rmse_um"], 4),
                gyro_vs_cv_pct=round((m_cv["rmse_um"] - m_gy["rmse_um"]) / m_cv["rmse_um"] * 100.0, 4),
                plat_vs_gyro_pct=round((m_gy["rmse_um"] - m_pa["rmse_um"]) / m_gy["rmse_um"] * 100.0, 4),
            ))
    return rows


def main() -> None:
    with ProcessPoolExecutor(max_workers=4) as ex:
        all_rows = [r for res in ex.map(eval_session_at_leads, list(SESSIONS.keys())) for r in res]

    out_csv = HERE / "v3_1_exp1_timesync_sweep.csv"
    with out_csv.open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(all_rows[0].keys()))
        w.writeheader()
        w.writerows(all_rows)
    print(f"Saved {out_csv}")

    # Print A085 dev sweep & held-out causal_state_age
    print("\n=== A085 Dev Sweep (Sustained) ===")
    for r in all_rows:
        if r["session"] == "A085" and r["phase"] == "sustained":
            print(f"  {r['comp_mode']:16s} (lead={r['lead_ms']:6.2f}ms): CV={r['cv_rmse_um']:6.2f}, Gyro={r['gyro_rmse_um']:6.2f}, PlatAcc={r['plat_acc_rmse_um']:6.2f} | Plat/Gyro={r['plat_vs_gyro_pct']:+.3f}%")

    print("\n=== Held-Out Validation: lead=0 vs causal_state_age vs fixed_+12ms ===")
    for s in ("A085", "A086_3", "A086_1", "A086_2"):
        ph = "static" if s == "A086_2" else "sustained"
        for cm in ("fixed_+0ms", "causal_state_age", "fixed_+12ms"):
            r = [x for x in all_rows if x["session"] == s and x["phase"] == ph and x["comp_mode"] == cm][0]
            print(f"  {s:6s} ({r['role']:8s}, {ph:9s}) {cm:16s}: CV={r['cv_rmse_um']:6.2f}, Gyro={r['gyro_rmse_um']:6.2f}, PlatAcc={r['plat_acc_rmse_um']:6.2f}")

    # Plot Figure 1: Expanded Sweep on Dev (A085) & Held-Out (A086_3, A086_1, A086_2)
    fig, axes = plt.subplots(1, 2, figsize=(13.5, 5.2), layout="constrained")
    leads = [-4.0, -2.0, 0.0, 2.0, 4.0, 6.0, 8.0, 10.0, 12.0, 14.0, 16.0]
    for mkey, mlbl, ls in (("cv_rmse_um", "Encoder CV", "o--"), ("gyro_rmse_um", "Dual Gyro", "s-"), ("plat_acc_rmse_um", "Platform Acc", "^:")):
        y = [float([r[mkey] for r in all_rows if r["session"] == "A085" and r["phase"] == "sustained" and r["comp_mode"] == f"fixed_{lm:+.0f}ms"][0]) for lm in leads]
        axes[0].plot(leads, y, ls, label=mlbl)
    axes[0].axvline(12.77, color="red", ls="--", lw=1.0, label="Mean (target_rx - state) = 12.8 ms")
    axes[0].axvline(7.48, color="green", ls=":", lw=1.2, label="Causal state_age = 7.5 ms")
    axes[0].set_xlabel("Forward Lead Compensation (ms)")
    axes[0].set_ylabel("Sustained RMSE (µm)")
    axes[0].set_title("Dev Set (A08.5): RMSE vs Prediction Lead (All Methods)")
    axes[0].legend(fontsize=8)
    axes[0].grid(alpha=0.3)

    for sname, ph, ls in (("A085", "sustained", "o-"), ("A086_3", "sustained", "s--"), ("A086_1", "sustained", "^:"), ("A086_2", "static", "d-.")):
        y = [float([r["plat_acc_rmse_um"] for r in all_rows if r["session"] == sname and r["phase"] == ph and r["comp_mode"] == f"fixed_{lm:+.0f}ms"][0]) for lm in leads]
        axes[1].plot(leads, y, ls, label=f"{sname} ({'Dev' if sname=='A085' else 'Held-out'}, {ph})")
    axes[1].set_xlabel("Forward Lead Compensation (ms)")
    axes[1].set_ylabel("Platform Acc RMSE (µm)")
    axes[1].set_title("Out-of-Sample Generalization Across Sessions")
    axes[1].legend(fontsize=8)
    axes[1].grid(alpha=0.3)

    fig.savefig(HERE / "v3_1_fig1_timesync_sweep.png", dpi=160)
    plt.close(fig)
    print("Saved v3_1_fig1_timesync_sweep.png")


if __name__ == "__main__":
    main()
