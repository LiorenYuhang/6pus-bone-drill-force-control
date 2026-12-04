"""Chronological 200 Hz event-driven online replay on all 10 real-hardware logs.

Verifies numerical consistency against offline ccsv_dif_suite_20261201, 200 Hz
output timing (p50/p95/p99/max), memory/buffer bounds, stationary drift, and
sudden motion onset responsiveness. Zero hardware/ROS/serial imports.
"""
from __future__ import annotations

import csv
import json
from pathlib import Path
import resource
import sys
import time
import numpy as np

import bootstrap_online
from online_estimator import CcsvOnlineEstimator
import ccsv_benchmark as cb
import encoder_gap_replay as egr
from data import load
from reuse import channel

OFFLINE_BASE = bootstrap_online.ROOT / "results/dual_imu_6pus_state_estimation/ccsv_dif_suite_20261201"
OUT_DIR = bootstrap_online.ROOT / "results/dual_imu_6pus_state_estimation/ccsv_online_1_real_replay_20261201"
RUN_NAMES = ["shadow", "quiet", "y_active", "m1", "stage_d2", "stage_e1_2", "stage_g1", "stage_g21", "stage_g22_active", "stage_g22_real"]


def _load_offline_h1() -> dict[str, dict]:
    out = {}
    for sub in ("01_primary", "02_heldout_real"):
        cases = json.loads((OFFLINE_BASE / sub / "summary.json").read_text())["cases"]
        for k, v in cases.items():
            out[k] = v["metrics"]["1"]
    return out


def replay_one(name: str, calib: dict, verify_stride: int = 1, trace_path: Path | None = None) -> dict:
    data = load(bootstrap_online.ROOT / "results/dual_imu_6pus_state_estimation" / cb.ALL_RUNS[name], name)
    windows = egr.tracking_windows(data, name)
    est = CcsvOnlineEstimator(calib, data.metadata["geometry"], verify_stride=verify_stride)

    # Merge all 3 asynchronous streams in exact chronological monotonic_ns order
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
    imu_comp_ns, ver_comp_ns, out_stamps = [], [], []
    scored_win, trace_rows = [], []
    dp_norms_mm, v_norms_mm_s = [], []
    over_5ms = 0

    for ts, kind, tag, p1, p2 in events:
        if kind in (0, 1):
            pkt = est.on_imu(tag, ts, p1, p2)
            if pkt is not None and in_win(ts):
                c_ns = int(pkt["compute_ns"])
                imu_comp_ns.append(c_ns)
                out_stamps.append(ts)
                if c_ns > 5_000_000:
                    over_5ms += 1
                dp_norms_mm.append(float(np.linalg.norm(pkt["dp_short_m"]) * 1000.0))
                v_norms_mm_s.append(float(np.linalg.norm(pkt["v_BP_m_s"]) * 1000.0))
                if trace_path is not None:
                    trace_rows.append(dict(
                        stamp_ns=ts, dp_mm=dp_norms_mm[-1], v_mm_s=v_norms_mm_s[-1],
                        nu_deg_s=float(np.rad2deg(np.linalg.norm(pkt["nu_BP_rad_s"]))),
                        w_cv=pkt["w_cv"], w_rot=pkt["w_rot"], w_trans=pkt["w_trans"],
                        separability=pkt["separability"], mode=pkt["mode"],
                        res_rms_um=pkt["last_closed_chain_rms_um"], compute_ms=c_ns * 1e-6,
                    ))
        else:
            t0 = time.perf_counter_ns()
            vi = est.on_joint_feedback(p1)
            ver_comp_ns.append(time.perf_counter_ns() - t0)
            if vi is not None:
                for sc in vi["scored"]:
                    if in_win(sc["anchor_ns"]) and in_win(sc["target_rx_ns"]):
                        scored_win.append(sc)

    if trace_path is not None and trace_rows:
        with trace_path.open("w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(trace_rows[0].keys()))
            w.writeheader(); w.writerows(trace_rows)

    rmse = {}
    for k in ("q_hold", "q_cv", "q_gyro", "q_iner", "q_ccsv"):
        err = np.array([r["actual"] - r[k] for r in scored_win])
        rmse[k] = round(float(1e6 * np.sqrt(np.mean(err ** 2))), 3) if len(err) else 0.0
    c_ms = np.asarray(imu_comp_ns, dtype=float) * 1e-6
    v_ms = np.asarray(ver_comp_ns, dtype=float) * 1e-6
    st = np.asarray(out_stamps, dtype=np.int64)
    dts = np.diff(st) * 1e-9
    valid_dts = dts[(dts > 0) & (dts < 0.05)]
    hz = round(float(1.0 / np.median(valid_dts)), 2) if len(valid_dts) else 0.0
    pct = lambda a, q: round(float(np.percentile(a, q)), 4) if len(a) else 0.0
    return dict(
        verify_stride=verify_stride, scored_axes=len(scored_win),
        outputs_200hz=len(imu_comp_ns), output_rate_hz=hz, over_5ms_budget=over_5ms,
        rmse_um=rmse,
        imu_compute_ms=dict(p50=pct(c_ms, 50), p95=pct(c_ms, 95), p99=pct(c_ms, 99), max=round(float(np.max(c_ms)), 4) if len(c_ms) else 0.0),
        verify_compute_ms=dict(p50=pct(v_ms, 50), p95=pct(v_ms, 95), p99=pct(v_ms, 99), max=round(float(np.max(v_ms)), 4) if len(v_ms) else 0.0),
        dp_short_mm=dict(rms=round(float(np.sqrt(np.mean(np.square(dp_norms_mm)))), 5), max=round(float(np.max(dp_norms_mm)), 5)) if dp_norms_mm else {},
        v_BP_mm_s=dict(rms=round(float(np.sqrt(np.mean(np.square(v_norms_mm_s)))), 4), max=round(float(np.max(v_norms_mm_s)), 4)) if v_norms_mm_s else {},
        health=est.health_snapshot(),
    )


def main() -> int:
    OUT_DIR.mkdir(parents=True, exist_ok=False)
    calib = json.loads(bootstrap_online.DEFAULT_CALIBRATION.read_text())
    off = _load_offline_h1()
    results = {}
    for name in RUN_NAMES:
        tpath = OUT_DIR / f"{name}_200hz_trace.csv" if name in ("quiet", "shadow", "y_active", "m1") else None
        r1 = replay_one(name, calib, verify_stride=1, trace_path=tpath)
        off_ccsv = off[name]["rmse_um"]["ccsv_se3"]
        off_dg = off[name]["rmse_um"]["dual_gyro"]
        on_ccsv = r1["rmse_um"]["q_ccsv"]
        diff_um = round(on_ccsv - off_ccsv, 3)
        results[name] = dict(online_stride1=r1, offline_h1_ccsv_um=off_ccsv, offline_h1_dg_um=off_dg, diff_online_minus_offline_um=diff_um)
        print(
            f"{name:16s} rate={r1['output_rate_hz']:6.1f}Hz comp_p50/p99/max={r1['imu_compute_ms']['p50']:.3f}/{r1['imu_compute_ms']['p99']:.3f}/{r1['imu_compute_ms']['max']:.3f}ms "
            f"over5ms={r1['over_5ms_budget']} | online_ccsv={on_ccsv:6.3f} offline_ccsv={off_ccsv:6.3f} (diff={diff_um:+.3f}um) dg={r1['rmse_um']['q_gyro']:6.3f}",
            flush=True,
        )
    hw = sorted({m.split(".")[0] for m in sys.modules} & {"serial", "rclpy", "pus6_motor_driver"})
    assert not hw, f"Unexpected hardware modules: {hw}"
    summary = dict(
        hardware_write_count=0, imported_hardware_modules=hw,
        max_rss_mb=round(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024.0, 2),
        cases=results,
    )
    (OUT_DIR / "online_10run_summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print("ONLINE_10RUN_REPLAY_COMPLETE max_rss_mb=", summary["max_rss_mb"])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
