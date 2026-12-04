"""Stage Real-1 Step 1 preparation verification over virtual PTY (ZERO physical serial)."""
from __future__ import annotations

import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

HERE = Path(__file__).resolve().parent
STAGE_SIM3 = HERE.parent / "stage_sim3"
ROOT = HERE.parents[3]


def main() -> int:
    out = ROOT / "results/dual_imu_6pus_state_estimation" / (
        sys.argv[1] if len(sys.argv) > 1 else "Stage_Real1_step1_prep_virtual_check_20261201_02"
    )
    out.mkdir(parents=True, exist_ok=False)
    env = os.environ.copy()
    env["ROS_DOMAIN_ID"] = "95"
    env["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    for k in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS", "NUMEXPR_NUM_THREADS"):
        env[k] = "1"

    plant_dir = out / "sim_hardware"
    dlog = (out / "sim_hardware_daemon.log").open("w")
    dproc = subprocess.Popen(
        [
            sys.executable, str(STAGE_SIM3 / "sim_hardware_daemon.py"),
            "--out", str(plant_dir), "--profile", "xyz_combined",
            "--dist-start-s", "3.5", "--dist-duration-s", "4.5",
        ],
        stdout=dlog, stderr=subprocess.STDOUT, env=env,
    )
    try:
        ready = plant_dir / "sim_hardware_ready.json"
        deadline = time.monotonic() + 12.0
        while not ready.exists():
            if dproc.poll() is not None or time.monotonic() > deadline:
                raise RuntimeError("sim_hardware_daemon failed to start")
            time.sleep(0.05)
        pty_path = json.loads(ready.read_text())["pty_path"]
        assert pty_path.startswith("/dev/pts/"), f"Unsafe port {pty_path}"
        rc = subprocess.run(
            [
                "bash", str(HERE / "start_real1_step1.sh"),
                "--transport", "virtual-pty", "--sim-pty", pty_path,
                "--duration", "6.0", "--baseline-seconds", "2.0",
                "--out", str(out / "deploy_run"),
            ],
            env=env,
        ).returncode
    finally:
        if dproc.poll() is None:
            dproc.send_signal(signal.SIGINT)
            try:
                dproc.wait(timeout=8.0)
            except subprocess.TimeoutExpired:
                dproc.terminate()
                dproc.wait(timeout=3.0)
        dlog.close()

    rep = json.loads((out / "deploy_run/experiment_report.json").read_text())
    sh_rows, max_disp_err, max_sh_delta, max_sh_ns = [], 0.0, 0.0, 0
    with (out / "deploy_run/control/parent_reference_details.jsonl").open() as f:
        for line in f:
            sh = (json.loads(line).get("attitude") or {}).get("real1_shadow")
            if sh:
                sh_rows.append(sh)
                max_disp_err = max(max_disp_err, abs(sh["dispatched_p_error_from_p0_m"]))
                max_sh_delta = max(max_sh_delta, max(abs(x) for x in sh["shadow_delta_steps_vs_dispatched"]))
                max_sh_ns = max(max_sh_ns, sh["shadow_compute_ns"])
    summary = dict(
        rc=rc, outcome=rep.get("outcome"),
        all_mode0_exit_confirmed=rep.get("all_mode0_exit_confirmed"),
        physical_hardware_write_count=rep.get("physical_hardware_write_count"),
        shadow_rows=len(sh_rows),
        max_dispatched_p_error_from_p0_m=max_disp_err,
        max_shadow_delta_steps=round(max_sh_delta, 3),
        max_shadow_compute_ms=round(max_sh_ns / 1e6, 3),
        all_shadow_locked=all(x["shadow_mode_locked"] for x in sh_rows),
    )
    print(json.dumps(summary, indent=2))
    assert rc == 0 and rep.get("outcome") == "motion_complete"
    assert rep.get("all_mode0_exit_confirmed") is True
    assert rep.get("physical_hardware_write_count") == 0
    assert len(sh_rows) > 100 and max_disp_err == 0.0 and max_sh_delta > 0.5
    print("VIRTUAL_PTY_SHADOW_AUDIT_PASS")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
