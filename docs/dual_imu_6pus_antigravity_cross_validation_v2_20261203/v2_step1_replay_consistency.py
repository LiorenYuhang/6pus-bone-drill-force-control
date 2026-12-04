"""V2 Step 1: Replay Consistency Verification (resolving 54 um vs 38 um discrepancy)."""
from __future__ import annotations

import csv
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from v2_common import (  # noqa: E402
    SESSIONS,
    build_exact_replay_stream,
    compute_metrics,
    load_calibration,
    load_causal_pairs,
    load_geometry,
)
from online_estimator_v2 import CcsvOnlineEstimatorV2  # noqa: E402
from ccsv_verifier_v2 import CcsvConfigV2  # noqa: E402


def main() -> None:
    cal = load_calibration()
    geom = load_geometry()
    rows = []

    for sname in SESSIONS:
        pairs, meta = load_causal_pairs(sname)
        events, _ = build_exact_replay_stream(sname)
        est = CcsvOnlineEstimatorV2(cal, geom, CcsvConfigV2())

        pkts_by_stamp = {}
        for ev in events:
            if ev[1] == 0:
                avail, _, side, src, h, g, a = ev
                pkt = est.on_imu(side, src, g, a, available_ns=avail, source_id_ns=h)
                if pkt is not None:
                    pkts_by_stamp[int(pkt["stamp_ns"])] = pkt
            else:
                est.on_joint_feedback(ev[3])

        # Also check evaluating at consume_ns (V1 exp2 style) vs exact state_ns
        stamps_sorted = sorted(pkts_by_stamp.keys())
        for ph in ("static", "transition", "sustained", "recovery", "all"):
            sub = pairs if ph == "all" else [p for p in pairs if p["phase"] == ph]
            if not sub:
                continue
            err_on, err_rep_state, err_rep_consume, max_diff_um = [], [], [], 0.0
            matched_exact = 0
            for p in sub:
                ax = p["axis"] - 1
                qm = p["q_meas_m"]
                e_on = p["ccsv_q_m"] - qm
                err_on.append(e_on)

                pkt_st = pkts_by_stamp.get(p["state_ns"])
                if pkt_st is not None:
                    matched_exact += 1
                    q_rep = float(pkt_st["q_pred_m"][ax])
                    max_diff_um = max(max_diff_um, abs(q_rep - p["ccsv_q_m"]) * 1e6)
                    err_rep_state.append(q_rep - qm)

                # Latest packet available <= consume_ns
                idx_c = int(np.searchsorted(stamps_sorted, p["consume_ns"], side="right")) - 1
                if idx_c >= 0:
                    pkt_c = pkts_by_stamp[stamps_sorted[idx_c]]
                    err_rep_consume.append(float(pkt_c["q_pred_m"][ax]) - qm)

            m_on = compute_metrics(np.asarray(err_on))
            m_st = compute_metrics(np.asarray(err_rep_state))
            m_co = compute_metrics(np.asarray(err_rep_consume))
            rows.append(dict(
                session=sname,
                phase=ph,
                n_online=m_on["n"],
                matched_exact_state_ns=matched_exact,
                online_ccsv_rmse_um=round(m_on["rmse_um"], 4),
                replay_at_state_ns_rmse_um=round(m_st["rmse_um"], 4),
                replay_at_consume_ns_rmse_um=round(m_co["rmse_um"], 4),
                max_q_diff_at_state_ns_um=round(max_diff_um, 6),
                mean_state_age_ms=round(float(np.mean([p["state_age_ms"] for p in sub])), 3),
                mean_horizon_ms=round(float(np.mean([p["horizon_ms"] for p in sub])), 3),
            ))
            if ph in ("sustained", "all"):
                print(
                    f"{sname:6s} {ph:9s} n={m_on['n']:4d} exact={matched_exact:4d}: "
                    f"online={m_on['rmse_um']:.4f}, rep@state_ns={m_st['rmse_um']:.4f} "
                    f"(max_diff={max_diff_um:.2e} um), rep@consume_ns={m_co['rmse_um']:.4f} um"
                )

    out_csv = HERE / "v2_step1_replay_consistency.csv"
    with out_csv.open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    print(f"Saved {out_csv}")


if __name__ == "__main__":
    main()
