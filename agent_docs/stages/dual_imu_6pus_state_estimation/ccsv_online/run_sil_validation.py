"""Stage Sim-3 Real ROS2 + Virtual PTY SIL Validation for CCSV-Online-1 Bypass Node.

Runs the unmodified 5-process Stage Sim-3 SIL alongside ccsv_online_ros2_node.py
as an independent read-only bypass subscriber/publisher (ZERO physical serial,
ZERO motor command modifications).
"""
from __future__ import annotations

import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import numpy as np

import bootstrap_online

STAGE_SIM3 = bootstrap_online.STAGES_DIR / "stage_sim3"
STAGE_REAL1 = bootstrap_online.STAGES_DIR / "stage_real1"
OUT_ROOT = bootstrap_online.ROOT / "results/dual_imu_6pus_state_estimation/ccsv_online_1_sil_20261201_v3"

SCENARIOS = [
    ("01_nominal_6dof", "random_6dof", 6.0, 2.0, 3.5, []),
    ("02_quiet_to_onset", "xyz_combined", 8.0, 2.0, 6.0, []),
    ("03_jitter_delay_dropout", "random_6dof", 6.0, 2.0, 3.5,
     ["--sim-imu-jitter-ms", "1.5", "--sim-joint-delay-ms", "12.0", "--sim-joint-drop-rate", "0.20"]),
    ("04_dual_gyro_fault", "random_6dof", 7.0, 2.0, 3.5,
     ["--sim-gyro-bias", "0.25", "--fault-after-s", "5.5"]),
    ("05_dual_accel_fault", "random_6dof", 7.0, 2.0, 3.5,
     ["--sim-accel-bias", "1.5", "--fault-after-s", "5.5"]),
]


def _stop(proc: subprocess.Popen | None) -> None:
    if proc is None or proc.poll() is not None:
        return
    proc.send_signal(signal.SIGINT)
    try:
        proc.wait(timeout=8.0)
    except subprocess.TimeoutExpired:
        proc.terminate()
        proc.wait(timeout=3.0)


def run_scenario(idx: int, name: str, dist: str, dur: float, base: float, dstart: float, extra_args: list[str]) -> dict:
    cdir = OUT_ROOT / name
    cdir.mkdir(parents=True, exist_ok=False)
    env = os.environ.copy()
    env["ROS_DOMAIN_ID"] = str(100 + idx)
    env["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    for k in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS", "NUMEXPR_NUM_THREADS"):
        env[k] = "1"

    dlog = (cdir / "sim_hardware_daemon.log").open("w")
    blog = (cdir / "ccsv_bypass.log").open("w")
    dproc = bproc = None
    try:
        dproc = subprocess.Popen([
            sys.executable, str(STAGE_SIM3 / "sim_hardware_daemon.py"),
            "--out", str(cdir / "sim_hardware"), "--profile", dist,
            "--dist-start-s", str(dstart), "--dist-duration-s", str(max(2.0, dur + base - dstart)),
        ], stdout=dlog, stderr=subprocess.STDOUT, env=env)
        ready = cdir / "sim_hardware/sim_hardware_ready.json"
        deadline = time.monotonic() + 12.0
        while not ready.exists():
            if dproc.poll() is not None or time.monotonic() > deadline:
                raise RuntimeError(f"daemon failed for {name}")
            time.sleep(0.05)
        pty = json.loads(ready.read_text())["pty_path"]
        assert pty.startswith("/dev/pts/"), f"Non-PTY blocked: {pty}"

        bproc = subprocess.Popen([
            sys.executable, str(bootstrap_online.ONLINE_DIR / "ccsv_online_ros2_node.py"),
            "--out", str(cdir / "ccsv_online"), *extra_args,
        ], stdout=blog, stderr=subprocess.STDOUT, env=env)
        time.sleep(0.6)

        rc = subprocess.run([
            sys.executable, str(STAGE_REAL1 / "run_real1.py"),
            "--profile", "step4c_xyz_conservative",
            "--sim-pty", pty, "--duration", str(dur), "--baseline-seconds", str(base),
            "--out", str(cdir / "deploy_run"),
        ], env=env, capture_output=True, text=True).returncode
    finally:
        _stop(bproc)
        _stop(dproc)
        blog.close(); dlog.close()
    return summarize_scenario(cdir, name, rc)


def summarize_scenario(cdir: Path, name: str, rc: int) -> dict:
    rep = json.loads((cdir / "deploy_run/experiment_report.json").read_text())
    hlth = json.loads((cdir / "ccsv_online/ccsv_online_health.json").read_text())
    rows = [json.loads(l) for l in (cdir / "ccsv_online/ccsv_relative_state.jsonl").read_text().splitlines() if l.strip()]
    t0 = rows[0]["stamp_ns"] if rows else 0
    early = [r for r in rows if (r["stamp_ns"] - t0) * 1e-9 < 3.5]
    late = [r for r in rows if (r["stamp_ns"] - t0) * 1e-9 >= 6.5]
    mid = [r for r in rows if 3.5 <= (r["stamp_ns"] - t0) * 1e-9 < 6.5]
    mean_k = lambda sub, k: round(float(np.mean([r[k] for r in sub])), 4) if sub else None
    max_dp = lambda sub: round(float(max((np.linalg.norm(r["dp_short_m"]) * 1e3 for r in sub), default=0.0)), 4)
    res = dict(
        name=name, rc=rc, outcome=rep.get("outcome"),
        all_mode0_exit_confirmed=rep.get("all_mode0_exit_confirmed"),
        physical_hardware_write_count=rep.get("physical_hardware_write_count"),
        bypass_hardware_write_count=hlth.get("hardware_write_count"),
        output_rate_hz=hlth.get("output_rate_hz"),
        outputs=hlth.get("outputs"),
        over_5ms_budget=hlth.get("over_5ms_budget"),
        imu_step_compute_ms=hlth.get("imu_step_compute_ms"),
        verify_step_compute_ms=hlth.get("verify_step_compute_ms"),
        output_gap_ms=hlth.get("output_gap_ms"),
        writer_dropped=hlth.get("writer", {}).get("dropped"),
        max_rss_mb=hlth.get("max_rss_mb"),
        ring_sizes=hlth.get("estimator", {}).get("ring_sizes"),
        sim_dropped_joints=hlth.get("sim_dropped_joints"),
        early_w_cv=mean_k(early, "w_cv"), early_w_rot=mean_k(early, "w_rot"), early_w_trans=mean_k(early, "w_trans"),
        early_max_dp_mm=max_dp(early),
        mid_w_cv=mean_k(mid, "w_cv"), mid_w_rot=mean_k(mid, "w_rot"), mid_w_trans=mean_k(mid, "w_trans"),
        late_w_cv=mean_k(late, "w_cv"), late_w_rot=mean_k(late, "w_rot"), late_w_trans=mean_k(late, "w_trans"),
        late_max_dp_mm=max_dp(late),
        late_res_rms_um=mean_k(late, "last_closed_chain_rms_um"),
    )
    print(
        f"{name:24s} rc={rc} out={res['outcome']} mode0={res['all_mode0_exit_confirmed']} "
        f"hz={res['output_rate_hz']:5.1f} p50/p99/max={res['imu_step_compute_ms']['p50']:.3f}/{res['imu_step_compute_ms']['p99']:.3f}/{res['imu_step_compute_ms']['max']:.3f}ms "
        f"rss={res['max_rss_mb']:.1f}MB | early(cv/rot/tr)={res['early_w_cv']}/{res['early_w_rot']}/{res['early_w_trans']} "
        f"late(cv/rot/tr)={res['late_w_cv']}/{res['late_w_rot']}/{res['late_w_trans']}",
        flush=True,
    )
    return res


def main() -> int:
    OUT_ROOT.mkdir(parents=True, exist_ok=False)
    results = {}
    for idx, spec in enumerate(SCENARIOS, 1):
        results[spec[0]] = run_scenario(idx, *spec)
    (OUT_ROOT / "sil_validation_summary.json").write_text(json.dumps(results, indent=2) + "\n")
    print("SIL_5_SCENARIOS_COMPLETE")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
