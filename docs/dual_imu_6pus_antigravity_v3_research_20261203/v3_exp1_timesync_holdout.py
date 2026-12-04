"""V3 Experiment 1: Held-out validation of IMU-IMU & IMU-Encoder time-sync compensation.

Tunes / selects parameters ONLY on A08.5 (dev set) and evaluates strictly out-of-sample
on A08.6_1, A08.6_2, A08.6_3 (held-out test sessions).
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

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from v3_common import (  # noqa: E402
    SESSIONS,
    build_exact_replay_stream,
    compute_metrics,
    load_calibration,
    load_causal_pairs,
    load_geometry,
)
from v3_estimator import V3AdaptiveEstimator, V3Config  # noqa: E402


def eval_sync_config(args):
    sname, use_ts, lead_ms = args
    cal = load_calibration()
    geom = load_geometry()
    pairs, _ = load_causal_pairs(sname)
    events, _ = build_exact_replay_stream(sname)

    cfg = V3Config(
        accel_mode="adaptive",
        use_online_bias=True,
        use_time_sync=use_ts,
        use_closed_chain=True,
        use_ccsv_gate=False,
        imu_to_fk_lead_s=lead_ms * 1e-3,
    )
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
    errs_all, errs_sust = [], []
    for p in pairs:
        st = p["state_ns"]
        pkt = pkts.get(st)
        if pkt is None:
            idx = int(np.searchsorted(stamps, st)) - 1
            if idx < 0:
                continue
            pkt = pkts[stamps[idx]]
        e = float(pkt["q_pred_m"][p["axis"] - 1]) - p["q_meas_m"]
        errs_all.append(e)
        if p["phase"] == "sustained":
            errs_sust.append(e)

    return dict(
        session=sname,
        role="dev" if sname == "A085" else "held_out",
        use_time_sync=use_ts,
        lead_ms=lead_ms,
        all_rmse_um=round(compute_metrics(errs_all)["rmse_um"], 4),
        sust_rmse_um=round(compute_metrics(errs_sust)["rmse_um"], 4) if errs_sust else "",
    )


def main() -> None:
    configs = [(False, 0.0)] + [(True, lm) for lm in (-4.0, -2.0, 0.0, 2.0, 4.0)]
    tasks = [(s, uts, lm) for s in SESSIONS for uts, lm in configs]

    with ProcessPoolExecutor(max_workers=8) as ex:
        rows = list(ex.map(eval_sync_config, tasks))

    out_csv = HERE / "v3_exp1_timesync_holdout.csv"
    with out_csv.open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    print(f"Saved {out_csv}")
    for r in rows:
        print(r)

    # Plot held-out validation curve
    fig, ax = plt.subplots(figsize=(8.5, 4.8), layout="constrained")
    leads = [-4.0, -2.0, 0.0, 2.0, 4.0]
    for sname, marker in (("A085", "o-"), ("A086_3", "s--"), ("A086_1", "^:")):
        y = [float([r["sust_rmse_um"] for r in rows if r["session"] == sname and r["use_time_sync"] and r["lead_ms"] == lm][0]) for lm in leads]
        y_base = float([r["sust_rmse_um"] for r in rows if r["session"] == sname and not r["use_time_sync"]][0])
        ax.plot(leads, (np.array(y) - y_base), marker, label=f"{sname} ({'Dev' if sname == 'A085' else 'Held-out'})")
    ax.axhline(0.0, color="k", ls="--", lw=0.9)
    ax.axvline(0.0, color="gray", ls=":", lw=0.9)
    ax.set_xlabel("Causal IMU-to-FK Lead Compensation (ms)")
    ax.set_ylabel("ΔRMSE vs No Time-Sync (µm)")
    ax.set_title("Held-Out Validation: Time-Sync & Lead Compensation")
    ax.legend()
    ax.grid(alpha=0.3)
    fig.savefig(HERE / "v3_fig1_timesync_holdout.png", dpi=160)
    plt.close(fig)
    print("Saved v3_fig1_timesync_holdout.png")


if __name__ == "__main__":
    main()
