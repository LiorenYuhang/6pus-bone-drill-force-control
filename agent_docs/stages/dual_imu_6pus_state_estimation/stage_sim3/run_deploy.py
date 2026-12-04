"""Stage Sim-3: Unified Deployment Entrypoint (SIL Virtual PTY or Future Real Hardware).

Runs the EXACT real 5-process ROS2 control chain:
  1. Parent:    mode3_process_runtime.run() with StageSim3DeployPlan (or native DualImuPlan for force_baseline)
  2. Child:     j14_uart_child_main.py (unmodified real UART/Force-PID/Mode0-Mode3/Protection process)
  3. Bridge:    pus6_force_control.mode3_process_bridge (unmodified real ROS2 Feedback Bridge + FK + hold)
  4. Estimator: stage_g/estimator.py (unmodified real ROS2 Dual-IMU + FK state estimator)
  5. Collector: dynamic_experiments/collect_dynamic.py (unmodified real ROS2 telemetry collector)

In SIL mode (--sim-pty /dev/pts/N):
  - Hard safety interlock asserts port is strictly a kernel virtual PTY (/dev/pts/*),
    NEVER a physical USB/ACM serial port (/dev/ttyUSB*, /dev/ttyACM*, /dev/serial/*).
  - Never executes HOME or touches physical hardware.
"""
from __future__ import annotations

import argparse
from functools import partial
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import bootstrap_sim3
from deploy_core import VibrationControlConfig
from deploy_plan import StageSim3DeployPlan
import run_real as retained
from pus6_force_control.mode3_dual_imu import DualImuMotionConfig, DualImuPlan, RosDualImuSource, load_attitude_parameters
from pus6_force_control.mode3_process_runtime import run as native_run


def _assert_safe_virtual_pty(port: str) -> str:
    real = os.path.realpath(port)
    if not real.startswith("/dev/pts/"):
        raise RuntimeError(
            f"HARD SAFETY BLOCK: SIL mode forbids non-PTY port '{port}' (resolved: '{real}'). "
            "Never open physical /dev/ttyUSB* or /dev/ttyACM* in simulation!"
        )
    if not os.path.exists(real):
        raise RuntimeError(f"Virtual PTY does not exist: {real}")
    return real


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="Stage Sim-3 Deployment-Oriented Control Runner")
    p.add_argument("--sim-pty", required=True, help="Virtual PTY path (/dev/pts/N) created by sim_hardware_daemon")
    p.add_argument("--out", type=Path, required=True, help="Output directory for this run (must not exist)")
    p.add_argument(
        "--controller-mode",
        choices=("force_baseline", "deploy_xyz_off", "deploy_xyz_on"),
        default="deploy_xyz_on",
        help="Controller configuration to run in Parent",
    )
    p.add_argument("--duration", type=float, default=8.0, help="Active stabilize duration [s] (after baseline)")
    p.add_argument("--baseline-seconds", type=float, default=2.0, help="Initial attitude-only baseline window [s]")
    p.add_argument("--active-axes", default="0,1,2", help="Comma-separated active translation axes (0=X,1=Y,2=Z)")
    p.add_argument("--vmax", type=float, default=0.025, help="Coordinator max joint reference speed [m/s]")
    p.add_argument("--amax", type=float, default=0.250, help="Coordinator max joint reference acceleration [m/s^2]")
    p.add_argument("--k-ff", default="0.55,0.55,0.35", help="Per-axis feedforward gains")
    p.add_argument("--tau-lead", default="0.08,0.08,0.06", help="Per-axis phase-lead compensation [s]")
    p.add_argument("--kd-skyhook", default="0.012,0.012,0.008", help="Per-axis Skyhook damping gains")
    p.add_argument("--p-limit", default="0.010,0.010,0.005", help="Per-axis translation offset clamp [m]")
    p.add_argument("--acc-deadband", type=float, default=0.025, help="Acceleration noise deadband [m/s^2]")
    p.add_argument("--return-to-start", action="store_true", help="Enable SmoothReturn in runout phase")
    p.add_argument("--calibration", type=Path, default=bootstrap_sim3.DEFAULT_CALIBRATION)
    p.add_argument("--attitude-yaml", type=Path, default=bootstrap_sim3.DEFAULT_ATTITUDE_YAML)
    p.add_argument("--stop-after-s", type=float, default=None, help="Optional: write stop_request.json after N seconds to test operator stop")
    return p.parse_args()


def main() -> int:
    a = parse_args()
    pty_port = _assert_safe_virtual_pty(a.sim_pty)

    out = a.out.resolve()
    out.mkdir(parents=True, exist_ok=False)
    control = out / "control"
    control.mkdir()

    calib_data = json.loads(a.calibration.read_text())
    params = load_attitude_parameters(a.attitude_yaml)

    processes: list[subprocess.Popen] = []
    logs = []
    source = None
    report = None
    stop_timer_proc = None

    def spawn(name: str, cmd: list[str]) -> subprocess.Popen:
        lf = (out / f"{name}.log").open("w")
        logs.append(lf)
        proc = subprocess.Popen(cmd, stdout=lf, stderr=subprocess.STDOUT)
        processes.append(proc)
        return proc

    try:
        # 1. Connect Parent ROS2 Dual-IMU subscriber (start_imus=False: IMUs come from ROS2 sim_hardware_daemon)
        source = RosDualImuSource(params, start_imus=False, output_dir=out)
        time.sleep(0.3)

        # 2. Launch UNMODIFIED real Stage G read-only ROS2 state estimator
        estimator_script = bootstrap_sim3.STAGES_DIR / "stage_g/estimator.py"
        estimator = spawn(
            "estimator",
            [
                sys.executable,
                str(estimator_script),
                "--out",
                str(out / "estimator"),
                "--calibration",
                str(a.calibration.resolve()),
            ],
        )

        # 3. Launch UNMODIFIED real ROS2 dynamic collector
        collector_script = bootstrap_sim3.STAGES_DIR / "dynamic_experiments/collect_dynamic.py"
        collector = spawn(
            "collector",
            [
                sys.executable,
                str(collector_script),
                "--ros-args",
                "-p",
                f"experiment:=Stage_Sim3_{a.controller_mode}",
                "-p",
                "data_source:=mock",
                "-p",
                f"duration_s:={a.duration + a.baseline_seconds + 45.0}",
                "-p",
                "output_root:=" + str(out / "raw"),
                "-p",
                "tracking_path:=" + str(control / "tracking.jsonl"),
                "-p",
                "tracking_from_start:=true",
            ],
        )

        live = retained.LiveSource(source, collector, estimator, params)

        # Wait until collector & estimator are alive and publishing /pus6/stage_d/task_state
        deadline = time.monotonic() + 15.0
        while (
            not list((out / "raw").glob("*/metadata.json"))
            or source.node.count_publishers("/pus6/stage_d/task_state") < 1
        ):
            if estimator.poll() is not None or collector.poll() is not None or time.monotonic() > deadline:
                raise RuntimeError("ROS2 estimator or collector failed to start before UART Child launch")
            time.sleep(0.05)

        # Wait until IMU buffer has fresh dual-IMU samples (estimator needs 40 samples = 0.20s for static gravity init)
        imu_deadline = time.monotonic() + 10.0
        while True:
            try:
                source.snapshot(time.monotonic_ns())
                break
            except ValueError:
                if time.monotonic() > imu_deadline:
                    raise RuntimeError("Timed out waiting for 200 Hz simulated Dual-IMU ROS2 topics")
                time.sleep(0.02)
        # Allow read-only estimator to collect >= 40 static Base IMU samples (~0.20s) + DDS discovery margin
        time.sleep(0.6)

        # Optional operator stop trigger for testing normal stop + Mode 0 exit
        if a.stop_after_s is not None and a.stop_after_s > 0:
            stop_cmd = [
                sys.executable,
                "-c",
                f"import time, pathlib, json; time.sleep({a.stop_after_s}); "
                f"pathlib.Path({str(control / 'stop_request.json')!r}).write_text(json.dumps({{'reason':'operator_stop_test'}}))",
            ]
            stop_timer_proc = subprocess.Popen(stop_cmd)

        # Build Plan factory
        active_axes = tuple(int(x) for x in a.active_axes.split(",") if x.strip() != "")
        k_ff = tuple(float(x) for x in a.k_ff.split(","))
        tau_lead = tuple(float(x) for x in a.tau_lead.split(","))
        kd_skyhook = tuple(float(x) for x in a.kd_skyhook.split(","))
        p_limit = tuple(float(x) for x in a.p_limit.split(","))

        if a.controller_mode == "force_baseline":
            # Pure native Force attitude control (DualImuPlan)
            plan_factory = DualImuPlan
            total_duration = a.duration + a.baseline_seconds
        else:
            vib_cfg = VibrationControlConfig(
                active_axes=active_axes,
                k_ff=k_ff,
                tau_lead_s=tau_lead,
                kd_skyhook=kd_skyhook,
                p_limit_m=p_limit,
                acc_deadband_m_s2=a.acc_deadband,
                shadow_mode=(a.controller_mode == "deploy_xyz_off"),
            )
            plan_factory = partial(
                StageSim3DeployPlan,
                baseline_s=a.baseline_seconds,
                calibration=calib_data,
                vibration_config=vib_cfg,
                vmax_m_s=a.vmax,
                amax_m_s2=a.amax,
                return_to_start=a.return_to_start,
            )
            total_duration = a.duration + a.baseline_seconds

        # Real three-process Parent/Child/Bridge config pointing strictly to VIRTUAL PTY (/dev/pts/N)
        config = dict(
            epoch=int(time.time()),
            hardware_mode="active",  # Exercises REAL J7UartAdapter + pyserial + binary INSIM protocol over virtual PTY!
            port=pty_port,
            baudrate=921600,
            realtime_diagnostics=True,
            output_dir=str(control),
            execute=True,
            dry_run=False,
            hardware_write_enabled=True,
            is_hardware_qualified=True,
            control_mode="force",
            maintenance_only=True,
            force_fault_recovery="position_reanchor",
            max_force_handover_displacement_steps=6,
            experiment_hold_velocity="encoder_cell_velocity_interval_v1",
            fixed_parent_cadence=True,
            compact_reference_diagnostics=True,
            sil_virtual_pty=True,
        )

        (out / "sil_request.json").write_text(
            json.dumps(
                dict(
                    controller_mode=a.controller_mode,
                    sim_pty=pty_port,
                    ros_domain_id=os.environ.get("ROS_DOMAIN_ID"),
                    duration_s=a.duration,
                    baseline_s=a.baseline_seconds,
                    active_axes=list(active_axes),
                    vmax=a.vmax,
                    amax=a.amax,
                    k_ff=list(k_ff),
                    kd_skyhook=list(kd_skyhook),
                    p_limit=list(p_limit),
                    real_hardware_connected=False,
                    automatic_home=False,
                ),
                indent=2,
            )
            + "\n"
        )

        # Execute UNMODIFIED native mode3_process_runtime.run() (Parent + UART Child + Feedback Bridge)
        report = native_run(
            config,
            DualImuMotionConfig(),
            source=live,
            parameters=params,
            axes=("roll", "pitch", "yaw"),
            duration=total_duration,
            plan_factory=plan_factory,
        )
        # Annotate clearly that writes went to virtual PTY, zero physical hardware writes
        report["sil_virtual_pty"] = pty_port
        report["physical_hardware_write_count"] = 0
        report["virtual_uart_write_count"] = report.get("hardware_write_count", 0)
        (out / "experiment_report.json").write_text(json.dumps(report, indent=2) + "\n")

    finally:
        if stop_timer_proc is not None and stop_timer_proc.poll() is None:
            stop_timer_proc.terminate()
            stop_timer_proc.wait(timeout=2.0)
        for proc in reversed(processes):
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                try:
                    proc.wait(timeout=8.0)
                except subprocess.TimeoutExpired:
                    proc.terminate()
                    proc.wait(timeout=3.0)
        if source is not None:
            source.close()
        for lf in logs:
            lf.close()

    outcome = report.get("outcome") if report else "failed"
    mode0_ok = bool(report and report.get("all_mode0_exit_confirmed"))
    print(
        f"STAGE_SIM3_RUN_COMPLETE mode={a.controller_mode} outcome={outcome} "
        f"mode0_exit={mode0_ok} physical_hw_writes=0 out={out}",
        flush=True,
    )
    return 0 if report and outcome in ("motion_complete", "operator_stopped") and mode0_ok else 2


if __name__ == "__main__":
    raise SystemExit(main())
