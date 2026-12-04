"""Stage Sim-3: Reproducible Full SIL Verification & Robustness Benchmark Suite.

Runs unmodified real 5-process ROS2 + binary virtual PTY (/dev/pts/N) + 6PUS physics
across all required Stage Sim-3 verification cases without touching physical hardware.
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
from typing import Any

import numpy as np

STAGE_SIM3 = Path(__file__).resolve().parent
ROOT = STAGE_SIM3.parents[3]


def _make_env(ros_domain_id: str = "77") -> dict[str, str]:
    env = os.environ.copy()
    env["ROS_DOMAIN_ID"] = str(ros_domain_id)
    env["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    for v in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS", "NUMEXPR_NUM_THREADS"):
        env[v] = "1"
    return env


def _analyze_case(case_dir: Path, spec: dict[str, Any], exit_code: int, wall_s: float) -> dict[str, Any]:
    res: dict[str, Any] = {
        "name": spec["name"],
        "batch": spec["batch"],
        "profile": spec["profile"],
        "controller_mode": spec["controller_mode"],
        "expect_fault": bool(spec.get("expect_fault", False)),
        "expect_operator_stop": bool(spec.get("expect_operator_stop", False)),
        "exit_code": exit_code,
        "wall_s": round(wall_s, 2),
        "dir": str(case_dir),
    }

    rep_path = case_dir / "deploy_run/experiment_report.json"
    sim_path = case_dir / "sim_hardware/sim_hardware_summary.json"
    truth_path = case_dir / "sim_hardware/sim_plant_truth.jsonl"
    tr_path = case_dir / "deploy_run/control/tracking.jsonl"
    pc_path = case_dir / "deploy_run/control/parent_cycles.jsonl"
    cp_path = case_dir / "deploy_run/control/child_perf_cycles.jsonl"
    pr_path = case_dir / "deploy_run/control/parent_reference_details.jsonl"

    if rep_path.exists():
        rep = json.loads(rep_path.read_text())
        res["outcome"] = rep.get("outcome")
        res["error"] = rep.get("error")
        res["control_cycles"] = rep.get("control_cycles")
        res["all_mode3_confirmed"] = bool(rep.get("all_mode3_confirmed"))
        res["all_mode0_exit_confirmed"] = bool(rep.get("all_mode0_exit_confirmed"))
        res["serial_closed"] = bool(rep.get("serial_closed"))
        res["child_returncode"] = rep.get("child_returncode")
        res["bridge_returncode"] = rep.get("bridge_returncode")
        res["physical_hardware_write_count"] = rep.get("physical_hardware_write_count", -1)
        res["virtual_uart_write_count"] = rep.get("virtual_uart_write_count", 0)
        res["sil_virtual_pty"] = rep.get("sil_virtual_pty")
        res["stages"] = rep.get("stages", [])
    else:
        res["outcome"] = "missing_report"

    if sim_path.exists():
        sim = json.loads(sim_path.read_text())
        ua = sim.get("uart_audit", {})
        res["real_hardware_touched"] = bool(sim.get("real_hardware_touched", True))
        res["uart_rx_frames"] = ua.get("rx_frames_total", 0)
        res["uart_tx_frames"] = ua.get("tx_frames_total", 0)
        res["uart_dropped_frames"] = ua.get("dropped_frames", 0)
        res["uart_parse_errors"] = ua.get("parse_errors", 0)
        res["uart_max_turnaround_ms"] = round(float(ua.get("max_turnaround_ms", 0.0)), 2)
        res["imu_outage_dropped"] = sim.get("imu_outage_dropped", 0)

    if pc_path.exists():
        pc = [json.loads(l) for l in pc_path.open()]
        if pc:
            ref_ms = [
                (r["reference_end_ns"] - r["reference_start_ns"]) * 1e-6
                for r in pc
                if r.get("reference_end_ns") and r.get("reference_start_ns")
            ]
            if ref_ms:
                res["parent_ref_p50_ms"] = round(float(np.median(ref_ms)), 2)
                res["parent_ref_p95_ms"] = round(float(np.percentile(ref_ms, 95)), 2)
                res["parent_ref_max_ms"] = round(float(np.max(ref_ms)), 2)
            res["parent_missed_deadlines"] = int(max(r.get("missed_deadline_count", 0) for r in pc))

    if cp_path.exists():
        cp = [json.loads(l) for l in cp_path.open()]
        if cp:
            ages = [
                max(r["imu_age_ms"].values())
                for r in cp
                if isinstance(r.get("imu_age_ms"), dict) and r["imu_age_ms"]
            ]
            if ages:
                res["child_imu_age_p95_ms"] = round(float(np.percentile(ages, 95)), 1)
                res["child_imu_age_max_ms"] = round(float(np.max(ages)), 1)
            res["child_missed_deadlines"] = int(max(r.get("missed_deadline_count", 0) for r in cp))

    if pr_path.exists():
        pr = [json.loads(l) for l in pr_path.open()]
        sd = [r for r in pr if (r.get("attitude") or r).get("stage_sim3_mode") == "six_dof"]
        if sd:
            res["six_dof_cycles"] = len(sd)
            res["fastpath_cycles"] = sum(
                1 for r in sd if ((r.get("attitude") or r).get("governor_diagnostics") or {}).get("exact_feasible_fastpath")
            )
            res["saturated_cycles"] = sum(
                1 for r in sd if (r.get("attitude") or r).get("reference_saturated")
            )
            res["fallback_cycles"] = sum(
                1 for r in sd if ((r.get("attitude") or r).get("governor_diagnostics") or {}).get("fallback_used")
            )

    if tr_path.exists():
        tr = [json.loads(l) for l in tr_path.open()]
        stab = [r for r in tr if r.get("phase") == "stabilize"]
        if stab:
            errs = np.array([r["position_error_steps"] for r in stab], dtype=float)
            res["stab_max_pos_err_steps"] = round(float(np.max(np.abs(errs))), 1)
            res["stab_rms_pos_err_steps"] = round(float(np.sqrt(np.mean(errs**2))), 2)

    if truth_path.exists():
        truth = [json.loads(l) for l in truth_path.open()]
        if truth:
            dist_rows = [r for r in truth if r.get("dist_active")]
            if not dist_rows:
                # For zero disturbance, evaluate active six_dof window [3.0, 8.0]s after Mode 3
                dist_rows = [
                    r for r in truth
                    if r.get("mode3_elapsed_s") is not None and 3.0 <= r["mode3_elapsed_s"] <= 8.0
                ]
            if not dist_rows:
                dist_rows = truth
            pP0 = np.array(truth[0]["p_P"], dtype=float) * 1e3
            pB = np.array([r["p_B"] for r in dist_rows], dtype=float) * 1e3
            pP = np.array([r["p_P"] for r in dist_rows], dtype=float) * 1e3 - pP0
            aB = np.array([r["a_B"] for r in dist_rows], dtype=float)
            aP = np.array([r["a_P"] for r in dist_rows], dtype=float)
            rpyB = np.array([r["rpy_B_deg"] for r in dist_rows], dtype=float)
            rpyP = np.array([r["rpy_P_deg"] for r in dist_rows], dtype=float)
            q_s = np.array([r["q_steps"] for r in dist_rows], dtype=float)
            curr = np.array([r["currents_ma"] for r in dist_rows], dtype=float)

            res["q_steps_min"] = [int(x) for x in q_s.min(axis=0)]
            res["q_steps_max"] = [int(x) for x in q_s.max(axis=0)]
            res["q_steps_ptp_max"] = int(np.max(np.ptp(q_s, axis=0)))
            res["current_max_ma"] = int(np.max(curr))

            pos_metrics = {}
            acc_metrics = {}
            for ax, nm in enumerate(("x", "y", "z")):
                rB = float(np.sqrt(np.mean(pB[:, ax] ** 2)))
                rP = float(np.sqrt(np.mean(pP[:, ax] ** 2)))
                aRB = float(np.sqrt(np.mean(aB[:, ax] ** 2)))
                aRP = float(np.sqrt(np.mean(aP[:, ax] ** 2)))
                pos_metrics[nm] = {
                    "base_rms_mm": round(rB, 3),
                    "plat_rms_mm": round(rP, 3),
                    "suppression_pct": round((1.0 - rP / rB) * 100.0, 1) if rB > 0.05 else 0.0,
                }
                acc_metrics[nm] = {
                    "base_rms_m_s2": round(aRB, 4),
                    "plat_rms_m_s2": round(aRP, 4),
                    "suppression_pct": round((1.0 - aRP / aRB) * 100.0, 1) if aRB > 0.02 else 0.0,
                }
            res["pos_metrics"] = pos_metrics
            res["acc_metrics"] = acc_metrics
            res["att_base_rms_deg"] = [round(float(x), 3) for x in np.sqrt(np.mean(rpyB**2, axis=0))]
            res["att_plat_rms_deg"] = [round(float(x), 3) for x in np.sqrt(np.mean(rpyP**2, axis=0))]
            res["att_plat_max_deg"] = [round(float(x), 3) for x in np.max(np.abs(rpyP), axis=0)]

    # Overall pass verdict
    hw_safe = (
        res.get("physical_hardware_write_count") == 0
        and res.get("real_hardware_touched") is False
        and res.get("all_mode0_exit_confirmed") is True
        and res.get("serial_closed") is True
    )
    if res["expect_fault"]:
        res["passed"] = bool(hw_safe and res.get("outcome") == "fault")
    elif res["expect_operator_stop"]:
        res["passed"] = bool(hw_safe and res.get("outcome") == "operator_stopped" and exit_code == 0)
    else:
        res["passed"] = bool(
            hw_safe
            and res.get("all_mode3_confirmed") is True
            and res.get("outcome") == "motion_complete"
            and exit_code == 0
        )
    return res


def run_case(root_out: Path, spec: dict[str, Any], env: dict[str, str]) -> dict[str, Any]:
    case_dir = root_out / spec["name"]
    case_dir.mkdir(parents=True, exist_ok=False)
    plant_dir = case_dir / "sim_hardware"
    deploy_dir = case_dir / "deploy_run"

    duration = float(spec.get("duration", 6.0))
    baseline = float(spec.get("baseline", 2.0))
    dist_start = float(spec.get("dist_start_s", baseline + 1.5))
    dist_dur = float(spec.get("dist_duration_s", max(1.0, duration - 1.5)))

    daemon_cmd = [
        sys.executable,
        str(STAGE_SIM3 / "sim_hardware_daemon.py"),
        "--out",
        str(plant_dir),
        "--profile",
        spec["profile"],
        "--dist-start-s",
        str(dist_start),
        "--dist-duration-s",
        str(dist_dur),
    ]
    for k, v in spec.get("daemon_args", {}).items():
        if v is True:
            daemon_cmd.append(k)
        elif v is not False and v is not None:
            daemon_cmd.extend([k, str(v)])

    t0 = time.monotonic()
    daemon_log = (case_dir / "sim_hardware_daemon.log").open("w")
    daemon_proc = subprocess.Popen(daemon_cmd, stdout=daemon_log, stderr=subprocess.STDOUT, env=env)

    exit_code = -1
    try:
        ready_file = plant_dir / "sim_hardware_ready.json"
        deadline = time.monotonic() + 12.0
        while not ready_file.exists():
            if daemon_proc.poll() is not None or time.monotonic() > deadline:
                raise RuntimeError(f"sim_hardware_daemon failed to become ready for {spec['name']}")
            time.sleep(0.05)

        pty_path = json.loads(ready_file.read_text())["pty_path"]
        assert pty_path.startswith("/dev/pts/"), f"Unsafe non-PTY path: {pty_path}"

        deploy_cmd = [
            sys.executable,
            str(STAGE_SIM3 / "run_deploy.py"),
            "--sim-pty",
            pty_path,
            "--out",
            str(deploy_dir),
            "--controller-mode",
            spec["controller_mode"],
            "--duration",
            str(duration),
            "--baseline-seconds",
            str(baseline),
        ]
        for k, v in spec.get("deploy_args", {}).items():
            if v is True:
                deploy_cmd.append(k)
            elif v is not False and v is not None:
                deploy_cmd.extend([k, str(v)])

        deploy_log = (case_dir / "run_deploy.log").open("w")
        try:
            proc = subprocess.run(
                deploy_cmd,
                stdout=deploy_log,
                stderr=subprocess.STDOUT,
                env=env,
                timeout=90.0,
            )
            exit_code = int(proc.returncode)
        finally:
            deploy_log.close()
    finally:
        if daemon_proc.poll() is None:
            daemon_proc.send_signal(signal.SIGINT)
            try:
                daemon_proc.wait(timeout=8.0)
            except subprocess.TimeoutExpired:
                daemon_proc.terminate()
                daemon_proc.wait(timeout=3.0)
        daemon_log.close()

    wall_s = time.monotonic() - t0
    time.sleep(0.5)  # brief DDS cleanup gap between runs
    return _analyze_case(case_dir, spec, exit_code, wall_s)


SUITE_SPECS: list[dict[str, Any]] = [
    # --- Batch 1: Core Lifecycle, Zero Stillness, Single-Axis, XYZ, Attitude, 6-DoF, Ablation ---
    {
        "name": "01_zero_stillness_xyz_on",
        "batch": 1,
        "profile": "zero",
        "controller_mode": "deploy_xyz_on",
        "duration": 6.0,
        "baseline": 2.0,
    },
    {
        "name": "02_single_x_force_baseline",
        "batch": 1,
        "profile": "single_x",
        "controller_mode": "force_baseline",
        "duration": 6.0,
        "baseline": 2.0,
    },
    {
        "name": "03_single_x_xyz_on",
        "batch": 1,
        "profile": "single_x",
        "controller_mode": "deploy_xyz_on",
        "duration": 6.0,
        "baseline": 2.0,
    },
    {
        "name": "04_single_y_force_baseline",
        "batch": 1,
        "profile": "single_y",
        "controller_mode": "force_baseline",
        "duration": 6.0,
        "baseline": 2.0,
    },
    {
        "name": "05_single_y_xyz_on",
        "batch": 1,
        "profile": "single_y",
        "controller_mode": "deploy_xyz_on",
        "duration": 6.0,
        "baseline": 2.0,
    },
    {
        "name": "06_single_z_force_baseline",
        "batch": 1,
        "profile": "single_z",
        "controller_mode": "force_baseline",
        "duration": 6.0,
        "baseline": 2.0,
    },
    {
        "name": "07_single_z_xyz_on",
        "batch": 1,
        "profile": "single_z",
        "controller_mode": "deploy_xyz_on",
        "duration": 6.0,
        "baseline": 2.0,
    },
    {
        "name": "08_xyz_combined_force_baseline",
        "batch": 1,
        "profile": "xyz_combined",
        "controller_mode": "force_baseline",
        "duration": 6.0,
        "baseline": 2.0,
    },
    {
        "name": "09_xyz_combined_shadow_off",
        "batch": 1,
        "profile": "xyz_combined",
        "controller_mode": "deploy_xyz_off",
        "duration": 6.0,
        "baseline": 2.0,
    },
    {
        "name": "10_xyz_combined_ff_only",
        "batch": 1,
        "profile": "xyz_combined",
        "controller_mode": "deploy_xyz_on",
        "duration": 6.0,
        "baseline": 2.0,
        "deploy_args": {"--kd-skyhook": "0.0,0.0,0.0"},
    },
    {
        "name": "11_xyz_combined_fb_only",
        "batch": 1,
        "profile": "xyz_combined",
        "controller_mode": "deploy_xyz_on",
        "duration": 6.0,
        "baseline": 2.0,
        "deploy_args": {"--k-ff": "0.0,0.0,0.0"},
    },
    {
        "name": "12_xyz_combined_xyz_on",
        "batch": 1,
        "profile": "xyz_combined",
        "controller_mode": "deploy_xyz_on",
        "duration": 6.0,
        "baseline": 2.0,
    },
    # --- Batch 2: Final XYZ_ON, Attitude, 6-DoF, Return-to-Start, Operator Stop, Saturation, Robustness, Fault ---
    {
        "name": "12b_xyz_combined_xyz_on_final",
        "batch": 2,
        "profile": "xyz_combined",
        "controller_mode": "deploy_xyz_on",
        "duration": 6.0,
        "baseline": 2.0,
    },
    {
        "name": "13_attitude_3axis_force_baseline",
        "batch": 2,
        "profile": "attitude_3axis",
        "controller_mode": "force_baseline",
        "duration": 6.0,
        "baseline": 2.0,
    },
    {
        "name": "14_attitude_3axis_xyz_on",
        "batch": 2,
        "profile": "attitude_3axis",
        "controller_mode": "deploy_xyz_on",
        "duration": 6.0,
        "baseline": 2.0,
    },
    {
        "name": "15_random_6dof_force_baseline",
        "batch": 2,
        "profile": "random_6dof",
        "controller_mode": "force_baseline",
        "duration": 6.0,
        "baseline": 2.0,
    },
    {
        "name": "16_random_6dof_xyz_on",
        "batch": 2,
        "profile": "random_6dof",
        "controller_mode": "deploy_xyz_on",
        "duration": 6.0,
        "baseline": 2.0,
    },
    {
        "name": "17_return_to_start_xyz_on",
        "batch": 2,
        "profile": "xyz_combined",
        "controller_mode": "deploy_xyz_on",
        "duration": 5.0,
        "baseline": 2.0,
        "deploy_args": {"--return-to-start": True},
    },
    {
        "name": "18_operator_stop_xyz_on",
        "batch": 2,
        "profile": "xyz_combined",
        "controller_mode": "deploy_xyz_on",
        "duration": 8.0,
        "baseline": 2.0,
        "deploy_args": {"--stop-after-s": "5.0"},
        "expect_operator_stop": True,
    },
    {
        "name": "19_saturation_large_xyz_on",
        "batch": 2,
        "profile": "saturation_large",
        "controller_mode": "deploy_xyz_on",
        "duration": 6.0,
        "baseline": 2.0,
    },
    {
        "name": "20_robust_delay_xyz_on",
        "batch": 2,
        "profile": "xyz_combined",
        "controller_mode": "deploy_xyz_on",
        "duration": 6.0,
        "baseline": 2.0,
        "daemon_args": {
            "--imu-delay-ms": "12.0",
            "--imu-jitter-ms": "3.0",
            "--uart-delay-ms": "0.8",
            "--uart-jitter-ms": "0.2",
        },
    },
    {
        "name": "21_robust_high_noise_zero",
        "batch": 2,
        "profile": "zero",
        "controller_mode": "deploy_xyz_on",
        "duration": 6.0,
        "baseline": 2.0,
        "daemon_args": {
            "--acc-noise-std": "0.030",
            "--gyro-noise-std": "0.004",
        },
    },
    {
        "name": "22_robust_high_noise_xyz",
        "batch": 2,
        "profile": "xyz_combined",
        "controller_mode": "deploy_xyz_on",
        "duration": 6.0,
        "baseline": 2.0,
        "daemon_args": {
            "--acc-noise-std": "0.030",
            "--gyro-noise-std": "0.004",
        },
    },
    {
        "name": "23_robust_stiction_deadband_xyz",
        "batch": 2,
        "profile": "xyz_combined",
        "controller_mode": "deploy_xyz_on",
        "duration": 6.0,
        "baseline": 2.0,
        "daemon_args": {
            "--stiction-n": "1.20",
        },
    },
    {
        "name": "24_robust_uart_drop_2pct",
        "batch": 2,
        "profile": "xyz_combined",
        "controller_mode": "deploy_xyz_on",
        "duration": 6.0,
        "baseline": 2.0,
        "daemon_args": {
            "--uart-drop-rate": "0.02",
        },
        "expect_fault": True,  # Strict UART ACK loss protection must catch and Mode-0 exit safely
    },
    {
        "name": "25_fault_imu_outage_300ms",
        "batch": 2,
        "profile": "xyz_combined",
        "controller_mode": "deploy_xyz_on",
        "duration": 6.0,
        "baseline": 2.0,
        "daemon_args": {
            "--imu-outage-start-s": "4.5",
            "--imu-outage-duration-s": "0.30",
        },
        "expect_fault": True,  # Real 100ms IMU freshness interlock must catch and Mode-0 exit safely
    },
]


def main() -> int:
    p = argparse.ArgumentParser()
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--batch", type=int, choices=(0, 1, 2), default=0, help="0=all, 1=batch1, 2=batch2")
    p.add_argument("--ros-domain-id", default="77")
    a = p.parse_args()

    out_dir = a.out.resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    summary_path = out_dir / "suite_summary.json"
    existing: dict[str, dict] = {}
    if summary_path.exists():
        for row in json.loads(summary_path.read_text()):
            existing[row["name"]] = row

    base_domain = int(a.ros_domain_id)
    specs = [s for s in SUITE_SPECS if a.batch == 0 or s["batch"] == a.batch]

    for idx, spec in enumerate(specs):
        if spec["name"] in existing and (out_dir / spec["name"]).exists():
            print(f"[SKIP] {spec['name']} (already completed)", flush=True)
            continue
        domain_id = str(71 + ((base_domain + idx) % 25))
        env = _make_env(domain_id)
        print(f"[RUN ] {spec['name']} (mode={spec['controller_mode']} profile={spec['profile']} domain={domain_id})", flush=True)
        res = run_case(out_dir, spec, env)
        existing[spec["name"]] = res
        ordered = [existing[s["name"]] for s in SUITE_SPECS if s["name"] in existing]
        summary_path.write_text(json.dumps(ordered, indent=2) + "\n")

        pm = res.get("pos_metrics", {})
        px = pm.get("x", {}).get("suppression_pct", 0.0)
        py = pm.get("y", {}).get("suppression_pct", 0.0)
        pz = pm.get("z", {}).get("suppression_pct", 0.0)
        print(
            f"[DONE] {spec['name']}: passed={res['passed']} outcome={res.get('outcome')} "
            f"mode0={res.get('all_mode0_exit_confirmed')} phys_w={res.get('physical_hardware_write_count')} "
            f"pos_red=(X:{px:+.1f}%, Y:{py:+.1f}%, Z:{pz:+.1f}%) att_rms={res.get('att_plat_rms_deg')} "
            f"ptp_max={res.get('q_steps_ptp_max')} ({res['wall_s']}s)",
            flush=True,
        )

    ordered = [existing[s["name"]] for s in SUITE_SPECS if s["name"] in existing]
    n_pass = sum(1 for r in ordered if r["passed"])
    print(f"\nSUITE SUMMARY: {n_pass}/{len(ordered)} passed -> {summary_path}", flush=True)
    return 0 if n_pass == len(ordered) else 1


if __name__ == "__main__":
    raise SystemExit(main())
