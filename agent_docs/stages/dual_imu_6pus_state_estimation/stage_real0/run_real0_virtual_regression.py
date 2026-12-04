"""Stage Real-0: Virtual-PTY End-to-End Regression of run_real_deploy.py Across Step 1-4 Profiles.

Tests the EXACT Stage Real-0 deployment adapter (run_real_deploy.py) across all 6 conservative
hardware profiles using ONLY isolated virtual PTY (/dev/pts/N) and simulated 6PUS hardware.
Zero physical serial access; zero physical hardware writes.
"""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import numpy as np

import bootstrap_real0

STAGE_REAL0 = bootstrap_real0.STAGE_REAL0
STAGE_SIM3 = bootstrap_real0.STAGE_SIM3

REGRESSION_CASES = [
    ("step1_shadow", "xyz_combined", 6.0, 2.0),
    ("step2_zero_conservative", "zero", 6.0, 2.0),
    ("step3_single_y", "single_y", 6.0, 2.0),
    ("step4a_single_x", "single_x", 6.0, 2.0),
    ("step4b_single_z", "single_z", 6.0, 2.0),
    ("step4c_xyz_conservative", "xyz_combined", 6.0, 2.0),
]


def _make_env(domain_id: int) -> dict[str, str]:
    env = os.environ.copy()
    env["ROS_DOMAIN_ID"] = str(domain_id)
    env["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    for v in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS", "NUMEXPR_NUM_THREADS"):
        env[v] = "1"
    return env


def run_one(out_root: Path, idx: int, profile: str, dist_profile: str, dur: float, base: float) -> dict:
    case_dir = out_root / f"{idx:02d}_{profile}__{dist_profile}"
    case_dir.mkdir(parents=True, exist_ok=False)
    plant_dir = case_dir / "sim_hardware"
    deploy_dir = case_dir / "deploy_run"
    env = _make_env(80 + idx)

    daemon_cmd = [
        sys.executable,
        str(STAGE_SIM3 / "sim_hardware_daemon.py"),
        "--out",
        str(plant_dir),
        "--profile",
        dist_profile,
        "--dist-start-s",
        str(base + 1.5),
        "--dist-duration-s",
        str(max(1.0, dur - 1.5)),
    ]
    dlog = (case_dir / "sim_hardware_daemon.log").open("w")
    dproc = subprocess.Popen(daemon_cmd, stdout=dlog, stderr=subprocess.STDOUT, env=env)
    rc = -1
    t0 = time.monotonic()
    try:
        ready = plant_dir / "sim_hardware_ready.json"
        deadline = time.monotonic() + 12.0
        while not ready.exists():
            if dproc.poll() is not None or time.monotonic() > deadline:
                raise RuntimeError(f"daemon failed to start for {profile}")
            time.sleep(0.05)
        pty_path = json.loads(ready.read_text())["pty_path"]
        assert pty_path.startswith("/dev/pts/"), f"Unsafe port {pty_path}"

        deploy_cmd = [
            sys.executable,
            str(STAGE_REAL0 / "run_real_deploy.py"),
            "--profile",
            profile,
            "--transport",
            "virtual-pty",
            "--sim-pty",
            pty_path,
            "--out",
            str(deploy_dir),
            "--duration",
            str(dur),
            "--baseline-seconds",
            str(base),
        ]
        rlog = (case_dir / "run_real_deploy.log").open("w")
        try:
            proc = subprocess.run(deploy_cmd, stdout=rlog, stderr=subprocess.STDOUT, env=env, timeout=90.0)
            rc = int(proc.returncode)
        finally:
            rlog.close()
    finally:
        if dproc.poll() is None:
            dproc.send_signal(signal.SIGINT)
            try:
                dproc.wait(timeout=8.0)
            except subprocess.TimeoutExpired:
                dproc.terminate()
                dproc.wait(timeout=3.0)
        dlog.close()

    wall = round(time.monotonic() - t0, 2)
    rep = json.loads((deploy_dir / "experiment_report.json").read_text())
    sim = json.loads((plant_dir / "sim_hardware_summary.json").read_text())
    truth = [json.loads(l) for l in (plant_dir / "sim_plant_truth.jsonl").open()]
    cp = [json.loads(l) for l in (deploy_dir / "control/child_perf_cycles.jsonl").open()]
    pc = [json.loads(l) for l in (deploy_dir / "control/parent_cycles.jsonl").open()]

    dist_rows = [r for r in truth if r["dist_active"]] or [
        r for r in truth if r["mode3_elapsed_s"] is not None and 3.0 <= r["mode3_elapsed_s"] <= 8.0
    ] or truth
    pP0 = np.array(truth[0]["p_P"]) * 1e3
    pB = np.array([r["p_B"] for r in dist_rows]) * 1e3
    pP = np.array([r["p_P"] for r in dist_rows]) * 1e3 - pP0
    aB = np.array([r["a_B"] for r in dist_rows])
    aP = np.array([r["a_P"] for r in dist_rows])
    rpyP = np.array([r["rpy_P_deg"] for r in dist_rows])
    q_s = np.array([r["q_steps"] for r in dist_rows])
    curr = np.array([r["currents_ma"] for r in dist_rows])

    pos_red = {}
    acc_red = {}
    for ax, nm in enumerate(("x", "y", "z")):
        rB, rP = float(np.sqrt(np.mean(pB[:, ax] ** 2))), float(np.sqrt(np.mean(pP[:, ax] ** 2)))
        aRB, aRP = float(np.sqrt(np.mean(aB[:, ax] ** 2))), float(np.sqrt(np.mean(aP[:, ax] ** 2)))
        pos_red[nm] = round((1.0 - rP / rB) * 100.0, 1) if rB > 0.05 else 0.0
        acc_red[nm] = round((1.0 - aRP / aRB) * 100.0, 1) if aRB > 0.02 else 0.0

    c_ages = [max(r["imu_age_ms"].values()) for r in cp if isinstance(r.get("imu_age_ms"), dict)]
    p_refs = [(r["reference_end_ns"] - r["reference_start_ns"]) * 1e-6 for r in pc if r.get("reference_end_ns") and r.get("reference_start_ns")]

    res = {
        "profile": profile,
        "dist_profile": dist_profile,
        "exit_code": rc,
        "wall_s": wall,
        "outcome": rep.get("outcome"),
        "all_mode3_confirmed": bool(rep.get("all_mode3_confirmed")),
        "all_mode0_exit_confirmed": bool(rep.get("all_mode0_exit_confirmed")),
        "serial_closed": bool(rep.get("serial_closed")),
        "physical_hardware_write_count": rep.get("physical_hardware_write_count", -1),
        "virtual_uart_write_count": rep.get("virtual_uart_write_count", 0),
        "real_hardware_touched": bool(sim.get("real_hardware_touched", True)),
        "pos_red_pct": pos_red,
        "acc_red_pct": acc_red,
        "att_plat_rms_deg": [round(float(x), 3) for x in np.sqrt(np.mean(rpyP**2, axis=0))],
        "q_steps_ptp_max": int(np.max(np.ptp(q_s, axis=0))),
        "current_max_ma": int(np.max(curr)),
        "child_imu_age_max_ms": round(float(max(c_ages)), 1) if c_ages else -1.0,
        "parent_ref_p50_ms": round(float(np.median(p_refs)), 2) if p_refs else -1.0,
        "stages": rep.get("stages", []),
    }
    res["passed"] = bool(
        rc == 0
        and res["outcome"] == "motion_complete"
        and res["all_mode3_confirmed"]
        and res["all_mode0_exit_confirmed"]
        and res["serial_closed"]
        and res["physical_hardware_write_count"] == 0
        and not res["real_hardware_touched"]
    )
    time.sleep(0.5)
    return res


def main() -> int:
    p = argparse.ArgumentParser()
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--start-idx", type=int, default=1)
    a = p.parse_args()
    out = a.out.resolve()
    out.mkdir(parents=True, exist_ok=True)
    results = []
    for idx, (prof, dist, dur, base) in enumerate(REGRESSION_CASES, start=1):
        if idx < a.start_idx:
            continue
        print(f"[RUN ] {idx}/6 {prof} ({dist})", flush=True)
        r = run_one(out, idx, prof, dist, dur, base)
        results.append(r)
        (out / "real0_virtual_regression_summary.json").write_text(json.dumps(results, indent=2) + "\n")
        print(
            f"[DONE] {prof}: passed={r['passed']} outcome={r['outcome']} mode0={r['all_mode0_exit_confirmed']} "
            f"phys_w={r['physical_hardware_write_count']} pos_red={r['pos_red_pct']} acc_red={r['acc_red_pct']} "
            f"att_rms={r['att_plat_rms_deg']} ptp={r['q_steps_ptp_max']} Imax={r['current_max_ma']}mA "
            f"C_imu={r['child_imu_age_max_ms']}ms ({r['wall_s']}s)",
            flush=True,
        )
    n_pass = sum(1 for r in results if r["passed"])
    print(f"STAGE REAL-0 VIRTUAL REGRESSION: {n_pass}/{len(results)} passed", flush=True)
    return 0 if n_pass == len(results) else 1


if __name__ == "__main__":
    raise SystemExit(main())
