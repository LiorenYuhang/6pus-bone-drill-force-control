"""CCSV-Online-2 chronological 200 Hz online replay on all 10 real-hardware logs.

Compares CCSV-Online-2 directly against CCSV-Online-1 baseline and offline CCSV-SE3.
Zero hardware/ROS/serial imports.
"""
from __future__ import annotations

import csv
import json
from pathlib import Path
import resource
import sys
import time
import numpy as np

import bootstrap_v2
from online_estimator_v2 import CcsvOnlineEstimatorV2
import ccsv_benchmark as cb
import encoder_gap_replay as egr
from data import load
from reuse import channel

V1_SUMMARY = bootstrap_v2.ROOT / "results/dual_imu_6pus_state_estimation/ccsv_online_1_real_replay_20261201/online_10run_summary.json"
OUT_DIR = bootstrap_v2.ROOT / "results/dual_imu_6pus_state_estimation/ccsv_online_2_validation_20261202_v2/real_replay_10runs"
RUN_NAMES = ["shadow", "quiet", "y_active", "m1", "stage_d2", "stage_e1_2", "stage_g1", "stage_g21", "stage_g22_active", "stage_g22_real"]


def replay_one_v2(name: str, calib: dict, trace_path: Path | None = None) -> dict:
    data = load(bootstrap_v2.ROOT / "results/dual_imu_6pus_state_estimation" / cb.ALL_RUNS[name], name)
    windows = egr.tracking_windows(data, name)
    est = CcsvOnlineEstimatorV2(calib, data.metadata["geometry"], verify_stride=1)
    events = []
    for side, rows in (("B", data.base), ("P", data.platform)):
        for r in rows:
            g, gv = channel(r, "angular_velocity")
            a, av = channel(r, "linear_acceleration")
            if gv and av:
                events.append((int(r["monotonic_ns"]), 0 if side == "B" else 1, side, g, a))
    for r in data.joints:
        events.append((int(r["monotonic_ns"]), 2, "J", r, None))
    events.sort(key=lambda e: (e[0], e[1]))
    in_win = lambda t: any(lo <= t <= hi for lo, hi in windows)
    imu_c, ver_c, out_st, scored, trace_rows, dp_mm, v_mms = [], [], [], [], [], [], []
    over_5ms, substep_cnt, false_hold_cnt = 0, 0, 0
    for ts, kind, tag, p1, p2 in events:
        if kind in (0, 1):
            pkt = est.on_imu(tag, ts, p1, p2)
            if pkt is not None and in_win(ts):
                c_ns = int(pkt["compute_ns"])
                imu_c.append(c_ns); out_st.append(ts)
                if c_ns > 5_000_000:
                    over_5ms += 1
                if pkt["substep_blocked"]:
                    substep_cnt += 1
                if pkt["mode"] == "encoder_hold" and pkt["w_rot"] > 0.0:
                    false_hold_cnt += 1
                dp_mm.append(float(np.linalg.norm(pkt["dp_short_m"]) * 1e3))
                v_mms.append(float(np.linalg.norm(pkt["v_BP_m_s"]) * 1e3))
                if trace_path is not None:
                    trace_rows.append(dict(
                        stamp_ns=ts, dp_mm=dp_mm[-1], v_mm_s=v_mms[-1],
                        w_cv=pkt["w_cv"], w_rot=pkt["w_rot"], w_trans=pkt["w_trans"],
                        substep_blocked=int(pkt["substep_blocked"]), mode=pkt["mode"],
                        res_rms_um=pkt["last_closed_chain_rms_um"], compute_ms=c_ns * 1e-6,
                    ))
        else:
            t0 = time.perf_counter_ns()
            vi = est.on_joint_feedback(p1)
            ver_c.append(time.perf_counter_ns() - t0)
            if vi is not None:
                for sc in vi["scored"]:
                    if in_win(sc["anchor_ns"]) and in_win(sc["target_rx_ns"]):
                        scored.append(sc)
    if trace_path is not None and trace_rows:
        with trace_path.open("w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(trace_rows[0].keys()))
            w.writeheader(); w.writerows(trace_rows)
    rmse = {k: round(float(1e6 * np.sqrt(np.mean(np.square([r["actual"] - r[k] for r in scored])))), 3) if scored else 0.0
            for k in ("q_hold", "q_cv", "q_gyro", "q_iner", "q_ccsv")}
    c_ms, v_ms = np.asarray(imu_c, dtype=float) * 1e-6, np.asarray(ver_c, dtype=float) * 1e-6
    dts = np.diff(np.asarray(out_st, dtype=np.int64)) * 1e-9
    vd = dts[(dts > 0) & (dts < 0.05)]
    hz = round(float(1.0 / np.median(vd)), 2) if len(vd) else 0.0
    pct = lambda a, q: round(float(np.percentile(a, q)), 4) if len(a) else 0.0
    return dict(
        scored_axes=len(scored), outputs_200hz=len(imu_c), output_rate_hz=hz, over_5ms_budget=over_5ms,
        substep_blocked_pct=round(100.0 * substep_cnt / max(len(imu_c), 1), 2),
        contradictory_hold_count=false_hold_cnt, rmse_um=rmse,
        imu_compute_ms=dict(p50=pct(c_ms, 50), p95=pct(c_ms, 95), p99=pct(c_ms, 99), max=round(float(np.max(c_ms)), 4) if len(c_ms) else 0.0),
        verify_compute_ms=dict(p50=pct(v_ms, 50), p95=pct(v_ms, 95), p99=pct(v_ms, 99), max=round(float(np.max(v_ms)), 4) if len(v_ms) else 0.0),
        dp_short_mm=dict(rms=round(float(np.sqrt(np.mean(np.square(dp_mm)))), 5), max=round(float(np.max(dp_mm)), 5)) if dp_mm else {},
        v_BP_mm_s=dict(rms=round(float(np.sqrt(np.mean(np.square(v_mms)))), 4), max=round(float(np.max(v_mms)), 4)) if v_mms else {},
        health=est.health_snapshot(),
    )


def main() -> int:
    OUT_DIR.mkdir(parents=True, exist_ok=False)
    calib = json.loads(bootstrap_v2.DEFAULT_CALIBRATION.read_text())
    v1 = json.loads(V1_SUMMARY.read_text())["cases"]
    results = {}
    for name in RUN_NAMES:
        tpath = OUT_DIR / f"{name}_200hz_trace.csv" if name in ("quiet", "shadow", "y_active", "m1") else None
        r2 = replay_one_v2(name, calib, trace_path=tpath)
        v1_r = v1[name]["online_stride1"]
        results[name] = dict(
            v2=r2, v1_ccsv_um=v1_r["rmse_um"]["q_ccsv"], v1_verify_p50_ms=v1_r["verify_compute_ms"]["p50"],
            offline_h1_ccsv_um=v1[name]["offline_h1_ccsv_um"],
            diff_v2_minus_v1_um=round(r2["rmse_um"]["q_ccsv"] - v1_r["rmse_um"]["q_ccsv"], 3),
        )
        print(
            f"{name:16s} hz={r2['output_rate_hz']:5.1f} ver_p50={v1_r['verify_compute_ms']['p50']:.2f}->{r2['verify_compute_ms']['p50']:.2f}ms "
            f"imu_p99={r2['imu_compute_ms']['p99']:.3f}ms | dg={r2['rmse_um']['q_gyro']:6.3f} v1={v1_r['rmse_um']['q_ccsv']:6.3f} "
            f"v2={r2['rmse_um']['q_ccsv']:6.3f} (dv={results[name]['diff_v2_minus_v1_um']:+.3f}um) substep={r2['substep_blocked_pct']:5.1f}%",
            flush=True,
        )
    assert not ({"serial", "rclpy", "pus6_motor_driver"} & {m.split(".")[0] for m in sys.modules})
    (OUT_DIR / "online_v2_10run_summary.json").write_text(json.dumps(dict(hardware_write_count=0, cases=results), indent=2) + "\n")
    print("V2_10RUN_REPLAY_COMPLETE")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
