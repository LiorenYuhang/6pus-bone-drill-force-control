"""CCSV-Online-2 Stage Sim-3 Real ROS2 + Virtual PTY SIL Validation (7 Scenarios).

Tests: nominal 6-DoF, quiet-to-onset, jitter+delay+20%-dropout, transient gyro fault
+ recovery, transient accel fault + recovery, single-IMU disconnect + recovery,
and dual-IMU disconnect + watchdog recovery. Zero physical serial access.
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

import bootstrap_v2

STAGE_SIM3 = bootstrap_v2.STAGES_DIR / "stage_sim3"
STAGE_REAL1 = bootstrap_v2.STAGES_DIR / "stage_real1"
OUT_ROOT = bootstrap_v2.ROOT / "results/dual_imu_6pus_state_estimation/ccsv_online_2_validation_20261202_v2/sil_7scenarios"

SCENARIOS = [
    ("01_nominal_6dof", "random_6dof", 6.0, 2.0, 3.5, []),
    ("02_quiet_to_onset", "xyz_combined", 8.0, 2.0, 6.0, []),
    ("03_jitter_delay_dropout", "random_6dof", 6.0, 2.0, 3.5,
     ["--sim-imu-jitter-ms", "1.5", "--sim-joint-delay-ms", "12.0", "--sim-joint-drop-rate", "0.20"]),
    ("04_transient_gyro_recovery", "random_6dof", 9.0, 2.0, 3.0,
     ["--sim-gyro-bias", "0.25", "--fault-start-s", "4.0", "--fault-end-s", "7.0"]),
    ("05_transient_accel_recovery", "random_6dof", 9.0, 2.0, 3.0,
     ["--sim-accel-bias", "1.5", "--fault-start-s", "4.0", "--fault-end-s", "7.0"]),
    ("06_single_imu_drop_recovery", "random_6dof", 8.0, 2.0, 3.0,
     ["--sim-drop-imu", "P", "--fault-start-s", "4.5", "--fault-end-s", "6.5"]),
    ("07_dual_imu_drop_recovery", "random_6dof", 8.0, 2.0, 3.0,
     ["--sim-drop-imu", "BP", "--fault-start-s", "4.5", "--fault-end-s", "6.0"]),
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


def run_one(idx: int, name: str, dist: str, dur: float, base: float, dstart: float, extra_args: list[str]) -> dict:
    cdir = OUT_ROOT / name
    cdir.mkdir(parents=True, exist_ok=False)
    env = os.environ.copy()
    env["ROS_DOMAIN_ID"] = str(110 + idx)
    env["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    for k in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS", "NUMEXPR_NUM_THREADS"):
        env[k] = "1"
    dlog, blog = (cdir / "sim_hardware_daemon.log").open("w"), (cdir / "ccsv_v2_bypass.log").open("w")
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
            sys.executable, str(bootstrap_v2.V2_DIR / "ccsv_online_ros2_node_v2.py"),
            "--out", str(cdir / "ccsv_online_v2"), *extra_args,
        ], stdout=blog, stderr=subprocess.STDOUT, env=env)
        time.sleep(0.6)
        rc = subprocess.run([
            sys.executable, str(STAGE_REAL1 / "run_real1.py"),
            "--profile", "step4c_xyz_conservative", "--sim-pty", pty,
            "--duration", str(dur), "--baseline-seconds", str(base), "--out", str(cdir / "deploy_run"),
        ], env=env, capture_output=True, text=True).returncode
    finally:
        _stop(bproc); _stop(dproc); blog.close(); dlog.close()
        time.sleep(1.5)
    return summarize(cdir, name, rc)


def summarize(cdir: Path, name: str, rc: int) -> dict:
    rep = json.loads((cdir / "deploy_run/experiment_report.json").read_text())
    hlth = json.loads((cdir / "ccsv_online_v2/ccsv_online_health.json").read_text())
    rows = [json.loads(l) for l in (cdir / "ccsv_online_v2/ccsv_relative_state.jsonl").read_text().splitlines() if l.strip()]
    t0 = rows[0]["stamp_ns"]
    pre = [r for r in rows if (r["stamp_ns"] - t0) * 1e-9 < 3.0]
    dur = [r for r in rows if 4.5 <= (r["stamp_ns"] - t0) * 1e-9 <= 6.2]
    rec = [r for r in rows if 8.0 <= (r["stamp_ns"] - t0) * 1e-9 <= 10.5]
    mk = lambda sub, k: round(float(np.mean([r[k] for r in sub])), 4) if sub else None
    max_dp = lambda sub: round(float(max((np.linalg.norm(r["dp_short_m"]) * 1e3 for r in sub), default=0.0)), 4)
    res = dict(
        name=name, rc=rc, outcome=rep.get("outcome"), mode0_exit=rep.get("all_mode0_exit_confirmed"),
        bypass_hw_writes=hlth.get("hardware_write_count"),
        output_rate_hz=hlth.get("output_rate_hz"), outputs=hlth.get("outputs"),
        over_5ms_budget=hlth.get("over_5ms_budget"),
        imu_step_compute_ms=hlth.get("imu_step_compute_ms"),
        verify_step_compute_ms=hlth.get("verify_step_compute_ms"),
        output_gap_ms=hlth.get("output_gap_ms"),
        writer_dropped=hlth.get("writer", {}).get("dropped"),
        max_rss_mb=hlth.get("max_rss_mb"),
        ring_sizes=hlth.get("estimator", {}).get("ring_sizes"),
        stats=hlth.get("estimator", {}).get("stats"),
        pre_max_dp_mm=max_dp(pre),
        pre_w=(mk(pre, "w_cv"), mk(pre, "w_rot"), mk(pre, "w_trans")),
        during_w=(mk(dur, "w_cv"), mk(dur, "w_rot"), mk(dur, "w_trans")),
        during_health=sorted({r["sensor_health"] for r in dur}),
        recovery_w=(mk(rec, "w_cv"), mk(rec, "w_rot"), mk(rec, "w_trans")),
        recovery_health=sorted({r["sensor_health"] for r in rec}),
    )
    print(
        f"{name:28s} rc={rc} out={res['outcome']} hz={res['output_rate_hz']:5.1f} "
        f"imu_p50/p99={res['imu_step_compute_ms']['p50']:.3f}/{res['imu_step_compute_ms']['p99']:.3f}ms "
        f"ver_p50={res['verify_step_compute_ms']['p50']:.2f}ms rss={res['max_rss_mb']:.1f}MB | "
        f"during={res['during_w']} rec={res['recovery_w']}",
        flush=True,
    )
    return res


def main() -> int:
    OUT_ROOT.mkdir(parents=True, exist_ok=False)
    results = {spec[0]: run_one(idx, *spec) for idx, spec in enumerate(SCENARIOS, 1)}
    (OUT_ROOT / "sil_v2_summary.json").write_text(json.dumps(results, indent=2) + "\n")
    print("SIL_V2_7_SCENARIOS_COMPLETE")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
