"""Audit 1: Timestamp chain, physical meaning, causality check, and IMU-FK lag."""
from __future__ import annotations

import csv
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from audit_common import DATA_ROOT, SESSIONS, load_raw_causal_pairs, read_jsonl  # noqa: E402


def main() -> None:
    rows = []
    for sname in SESSIONS:
        sdir = DATA_ROOT / SESSIONS[sname]
        pairs, _ = load_raw_causal_pairs(sname)
        snaps = [r["packet"] for r in read_jsonl(sdir / "observer/snapshots.jsonl") if r["packet"].get("shadow_valid", True)]
        snap_by_st = {int(p["stamp_ns"]): p for p in snaps}

        for ph in ("static", "sustained", "all"):
            sub = pairs if ph == "all" else [p for p in pairs if p["phase"] == ph]
            if not sub:
                continue
            dt_enc_rx_to_anc = []
            dt_srcB_to_st = []
            dt_srcP_to_st = []
            dt_anc_to_st = []
            dt_st_to_con = []
            dt_con_to_rx = []
            dt_st_to_rx = []
            causality_violations = 0

            for p in sub:
                st = p["state_ns"]
                an = p["anchor_ns"]
                co = p["consume_ns"]
                rx = p["target_rx_ns"]
                rd = p["target_ready_ns"]
                if not (an <= st <= co < rx <= rd):
                    causality_violations += 1
                dt_anc_to_st.append((st - an) * 1e-6)
                dt_st_to_con.append((co - st) * 1e-6)
                dt_con_to_rx.append((rx - co) * 1e-6)
                dt_st_to_rx.append((rx - st) * 1e-6)
                pkt = snap_by_st.get(st)
                if pkt:
                    dt_srcB_to_st.append((st - int(pkt["imu_source_ns"]["B"])) * 1e-6)
                    dt_srcP_to_st.append((st - int(pkt["imu_source_ns"]["P"])) * 1e-6)
                    dt_enc_rx_to_anc.append((an - min(int(x) for x in pkt["encoder_rx_ns"])) * 1e-6)

            rows.append(dict(
                session=sname,
                phase=ph,
                n=len(sub),
                causality_violations=causality_violations,
                enc_oldest_rx_to_anchor_p50_ms=round(float(np.median(dt_enc_rx_to_anc)), 3),
                imu_srcB_to_state_p50_ms=round(float(np.median(dt_srcB_to_st)), 3),
                imu_srcP_to_state_p50_ms=round(float(np.median(dt_srcP_to_st)), 3),
                anchor_to_state_mean_ms=round(float(np.mean(dt_anc_to_st)), 3),
                state_to_consume_mean_ms=round(float(np.mean(dt_st_to_con)), 3),
                consume_to_target_rx_mean_ms=round(float(np.mean(dt_con_to_rx)), 3),
                state_to_target_rx_mean_ms=round(float(np.mean(dt_st_to_rx)), 3),
                state_to_target_rx_p50_ms=round(float(np.median(dt_st_to_rx)), 3),
                state_to_target_rx_p95_ms=round(float(np.percentile(dt_st_to_rx, 95)), 3),
            ))

    out_csv = HERE / "audit_1_timestamps.csv"
    with out_csv.open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    print(f"Saved {out_csv}")
    for r in rows:
        if r["phase"] in ("sustained", "static"):
            print(
                f"{r['session']:6s} {r['phase']:9s}: violations={r['causality_violations']}, "
                f"anc->st={r['anchor_to_state_mean_ms']:.2f}ms, st->con={r['state_to_consume_mean_ms']:.2f}ms, "
                f"con->rx={r['consume_to_target_rx_mean_ms']:.2f}ms, TOTAL st->rx={r['state_to_target_rx_mean_ms']:.2f}ms"
            )


if __name__ == "__main__":
    main()
