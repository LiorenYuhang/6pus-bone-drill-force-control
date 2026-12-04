"""Stage Real-0: Independent Fail-Closed Real-Hardware Deployment Adapter.

Architecture:
- Shares the exact hardware-agnostic control layer (deploy_core.py, deploy_plan.py) and
  the unmodified 5-process real ROS2 chain (mode3_process_runtime.run, JointPositionServoCore,
  MotionFeedbackBridge, stage_g/estimator.py, collect_dynamic.py).
- Strictly FAIL-CLOSED by default:
  1. Running without explicit --transport exits with non-zero code without opening any port.
  2. In Stage Real-0, REAL_HARDWARE_EXECUTION_UNLOCKED = False HARD-BLOCKS any attempt
     to open physical serial ports (/dev/ttyUSB*, /dev/ttyACM*, /dev/serial/*).
  3. All live runtime tests in Stage Real-0 MUST use --transport virtual-pty --sim-pty /dev/pts/N.
  4. When unlocked in future Stage Real-1, physical hardware mode still requires:
     - --transport real-hardware --arm-physical-hardware --operator-ack CONFIRM_NO_HOME_6PUS_REAL
     - Passing read-only preflight checks (all 3 persistent /dev/serial/by-id/* idle, dialout, zero residuals)
     - Single-owner ROS topic publisher verification (no duplicate IMU or motor owners)
     - Never executes HOME; always enforces original Mode0/Mode3/100ms-IMU/50N/1500mA/[200,1800] protections.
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
import threading
import time

import bootstrap_real0
from deploy_plan import StageSim3DeployPlan
from preflight_check import run_all_checks
from profiles import REAL_PROFILES, RealHardwareProfile, validate_profile_safety
import run_real as retained
from pus6_force_control.mode3_dual_imu import DualImuMotionConfig, RosDualImuSource, load_attitude_parameters
from pus6_force_control.mode3_process_runtime import run as native_run
from tracking_tail import TrackingTail

# HARD STAGE REAL-0 SAFETY LOCK: MUST REMAIN False DURING STAGE REAL-0!
REAL_HARDWARE_EXECUTION_UNLOCKED = False
REQUIRED_OPERATOR_ACK = "CONFIRM_NO_HOME_6PUS_REAL"


def _assert_safe_virtual_pty(port: str) -> str:
    real = os.path.realpath(port)
    if not real.startswith("/dev/pts/"):
        raise RuntimeError(
            f"HARD SAFETY BLOCK: virtual-pty transport forbids non-PTY port '{port}' (resolved: '{real}')."
        )
    if not os.path.exists(real):
        raise RuntimeError(f"Virtual PTY does not exist: {real}")
    return real


def _assert_physical_ports_idle() -> str:
    for label, path in (
        ("motor_uart", bootstrap_real0.REAL_MOTOR_UART_BY_ID),
        ("base_imu", bootstrap_real0.REAL_BASE_IMU_BY_ID),
        ("platform_imu", bootstrap_real0.REAL_PLATFORM_IMU_BY_ID),
    ):
        if not os.path.exists(path):
            raise RuntimeError(f"Physical {label} by-id path missing: {path}")
        if subprocess.run(["fuser", "-s", path], capture_output=True).returncode != 1:
            raise RuntimeError(f"Physical {label} occupied; refuse second owner: {path}")
    return bootstrap_real0.REAL_MOTOR_UART_BY_ID


class RealOperatorPrompts:
    """Operator guidance tailing Bridge tracking.jsonl (same proven pattern as Stage E/G2.2)."""

    def __init__(self, tracking_path: Path, stop_notice_s: float, step_label: str) -> None:
        self.tail = TrackingTail(tracking_path, True)
        self.stop_notice_s = float(stop_notice_s)
        self.step_label = step_label
        self.done = threading.Event()
        self.seen: set[str] = set()
        self.thread = threading.Thread(target=self._work, daemon=True)
        self.thread.start()

    def _work(self) -> None:
        while not self.done.wait(0.05):
            for row in self.tail.poll():
                if not row.get("tx_end_ns"):
                    continue
                att = row.get("attitude", {})
                mode = att.get("stage_sim3_mode")
                elapsed = float(att.get("stage_d_elapsed_s", 0.0))
                if mode == "legacy_attitude" and mode not in self.seen:
                    self.seen.add(mode)
                    print(f"[{self.step_label}] 原 Force 姿态控制已接管，请保持基座静止，等待基线采集完成。", flush=True)
                if mode == "six_dof" and att.get("translation_handover_complete") and mode not in self.seen:
                    self.seen.add(mode)
                    print(f"[{self.step_label}] 6-DoF/XYZ 通道已平滑接入，请按操作手册执行测试动作。", flush=True)
                if mode == "six_dof" and elapsed >= self.stop_notice_s and "stop_notice" not in self.seen:
                    self.seen.add("stop_notice")
                    print(f"[{self.step_label}] 3 秒后进入收尾阶段，请停止手持扰动并保持基座静止。", flush=True)
                if mode in ("runout", "final_hold") and mode not in self.seen:
                    self.seen.add(mode)
                    print(f"[{self.step_label}] 进入 {mode}，请保持静止等待原生 Mode 0 锚定退出确认。", flush=True)

    def close(self) -> None:
        self.done.set()
        self.thread.join(timeout=2.0)


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description="Stage Real-0 Independent Fail-Closed Deployment Adapter")
    p.add_argument(
        "--profile",
        choices=sorted(REAL_PROFILES.keys()),
        required=True,
        help="Conservative step-gated real-hardware test profile",
    )
    p.add_argument(
        "--transport",
        choices=("dry-run-plan", "virtual-pty", "real-hardware"),
        default="dry-run-plan",
        help="Execution transport (default fail-closed: dry-run-plan; Stage Real-0 blocks real-hardware)",
    )
    p.add_argument("--sim-pty", default=None, help="Virtual PTY path (/dev/pts/N), required for --transport virtual-pty")
    p.add_argument("--out", type=Path, default=None, help="Output directory (must not exist for live runs)")
    p.add_argument("--duration", type=float, default=None, help="Optional duration override [s] (bounded 5..30s)")
    p.add_argument("--baseline-seconds", type=float, default=None, help="Optional baseline override [s] (bounded 2..10s)")
    p.add_argument("--calibration", type=Path, default=bootstrap_real0.DEFAULT_CALIBRATION)
    p.add_argument("--attitude-yaml", type=Path, default=bootstrap_real0.DEFAULT_ATTITUDE_YAML)
    p.add_argument("--arm-physical-hardware", action="store_true", help="Explicit physical hardware arming flag (blocked in Stage Real-0)")
    p.add_argument("--operator-ack", default="", help=f"Explicit operator acknowledgement token ({REQUIRED_OPERATOR_ACK})")
    p.add_argument("--stop-after-s", type=float, default=None, help="Optional timed operator stop test [s]")
    return p.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    a = parse_args(argv)
    prof: RealHardwareProfile = REAL_PROFILES[a.profile]
    validate_profile_safety(prof)

    duration_s = prof.duration_s if a.duration is None else float(a.duration)
    baseline_s = prof.baseline_s if a.baseline_seconds is None else float(a.baseline_seconds)
    if not (4.0 <= duration_s <= 30.0) or not (1.0 <= baseline_s <= 10.0):
        print("FAIL-CLOSED: duration must be in [4, 30]s and baseline in [1, 10]s.", file=sys.stderr)
        return 2

    # 1. Fail-closed dry-run-plan mode (zero hardware / zero ROS)
    if a.transport == "dry-run-plan":
        plan_doc = {
            "stage": "Stage Real-0",
            "mode": "dry-run-plan (fail-closed, zero hardware/serial opened)",
            "real_hardware_execution_unlocked": REAL_HARDWARE_EXECUTION_UNLOCKED,
            "profile": prof.to_dict(),
            "resolved_duration_s": duration_s,
            "resolved_baseline_s": baseline_s,
            "persistent_hardware_ports": {
                "motor_uart": bootstrap_real0.REAL_MOTOR_UART_BY_ID,
                "base_imu": bootstrap_real0.REAL_BASE_IMU_BY_ID,
                "platform_imu": bootstrap_real0.REAL_PLATFORM_IMU_BY_ID,
            },
            "automatic_home": False,
            "physical_hardware_opened": False,
        }
        print(json.dumps(plan_doc, indent=2, ensure_ascii=False))
        return 0

    # 2. Hard fail-closed gate for real-hardware transport
    if a.transport == "real-hardware":
        if not REAL_HARDWARE_EXECUTION_UNLOCKED:
            print(
                "HARD SAFETY BLOCK [Stage Real-0]: Physical hardware execution is LOCKED "
                "(REAL_HARDWARE_EXECUTION_UNLOCKED=False). No physical serial port was opened. "
                "Use --transport virtual-pty --sim-pty /dev/pts/N for SIL testing.",
                file=sys.stderr,
            )
            return 3
        if not a.arm_physical_hardware or a.operator_ack != REQUIRED_OPERATOR_ACK:
            print(
                f"FAIL-CLOSED: real-hardware requires --arm-physical-hardware AND "
                f"--operator-ack {REQUIRED_OPERATOR_ACK}. No serial port opened.",
                file=sys.stderr,
            )
            return 3
        if not sys.stdin.isatty():
            print("FAIL-CLOSED: real-hardware requires an interactive operator terminal.", file=sys.stderr)
            return 3
        pf = run_all_checks()
        if pf["fail_count"] > 0:
            print(f"FAIL-CLOSED: preflight_check failed ({pf['fail_count']} errors). Aborting before serial open.", file=sys.stderr)
            return 3
        port = _assert_physical_ports_idle()
        start_imus = True
        data_source_label = "hardware"
        is_virtual = False
    else:
        # virtual-pty transport (strictly /dev/pts/* only!)
        if not a.sim_pty:
            print("FAIL-CLOSED: --transport virtual-pty requires --sim-pty /dev/pts/N.", file=sys.stderr)
            return 2
        port = _assert_safe_virtual_pty(a.sim_pty)
        start_imus = False
        data_source_label = "mock"
        is_virtual = True

    if a.out is None:
        print("FAIL-CLOSED: live execution requires --out <new_directory>.", file=sys.stderr)
        return 2

    out = a.out.resolve()
    out.mkdir(parents=True, exist_ok=False)
    control = out / "control"
    control.mkdir()

    calib_data = json.loads(a.calibration.read_text())
    params = load_attitude_parameters(a.attitude_yaml)

    processes: list[subprocess.Popen] = []
    logs = []
    source = None
    prompts = None
    report = None
    stop_timer_proc = None

    def spawn(name: str, cmd: list[str]) -> subprocess.Popen:
        lf = (out / f"{name}.log").open("w")
        logs.append(lf)
        proc = subprocess.Popen(cmd, stdout=lf, stderr=subprocess.STDOUT)
        processes.append(proc)
        return proc

    try:
        source = RosDualImuSource(params, start_imus=start_imus, output_dir=out)
        time.sleep(0.3)
        if not is_virtual and source.node.count_publishers("/pus6/joint_feedback/timed") != 0:
            raise RuntimeError("Existing motor feedback publisher detected; refusing second controller owner")

        estimator_script = bootstrap_real0.STAGES_DIR / "stage_g/estimator.py"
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

        collector_script = bootstrap_real0.STAGES_DIR / "dynamic_experiments/collect_dynamic.py"
        collector = spawn(
            "collector",
            [
                sys.executable,
                str(collector_script),
                "--ros-args",
                "-p",
                f"experiment:=Stage_Real0_{prof.name}",
                "-p",
                f"data_source:={data_source_label}",
                "-p",
                f"duration_s:={duration_s + baseline_s + 45.0}",
                "-p",
                "output_root:=" + str(out / "raw"),
                "-p",
                "tracking_path:=" + str(control / "tracking.jsonl"),
                "-p",
                "tracking_from_start:=true",
            ],
        )

        live = retained.LiveSource(source, collector, estimator, params)

        deadline = time.monotonic() + 15.0
        while (
            not list((out / "raw").glob("*/metadata.json"))
            or source.node.count_publishers("/pus6/stage_d/task_state") < 1
        ):
            if estimator.poll() is not None or collector.poll() is not None or time.monotonic() > deadline:
                raise RuntimeError("ROS2 estimator or collector failed to start before UART Child launch")
            time.sleep(0.05)

        if source.node.count_publishers("/pus6/stage_d/task_state") != 1:
            raise RuntimeError("Ambiguous /pus6/stage_d/task_state publisher count")

        imu_deadline = time.monotonic() + 10.0
        while True:
            try:
                source.snapshot(time.monotonic_ns())
                break
            except ValueError:
                if time.monotonic() > imu_deadline:
                    raise RuntimeError("Timed out waiting for fresh Dual-IMU ROS2 topics")
                time.sleep(0.02)
        # Allow read-only estimator >= 40 static Base IMU samples (~0.20s) + DDS discovery margin
        time.sleep(0.6)

        if a.stop_after_s is not None and a.stop_after_s > 0:
            stop_cmd = [
                sys.executable,
                "-c",
                f"import time, pathlib, json; time.sleep({a.stop_after_s}); "
                f"pathlib.Path({str(control / 'stop_request.json')!r}).write_text(json.dumps({{'reason':'operator_stop_test'}}))",
            ]
            stop_timer_proc = subprocess.Popen(stop_cmd)

        plan_factory = partial(
            StageSim3DeployPlan,
            baseline_s=baseline_s,
            calibration=calib_data,
            vibration_config=prof.vibration,
            vmax_m_s=prof.vmax_m_s,
            amax_m_s2=prof.amax_m_s2,
            return_to_start=prof.return_to_start,
        )

        config = dict(
            epoch=int(time.time()),
            hardware_mode="active",
            port=port,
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
            sil_virtual_pty=is_virtual,
        )

        (out / "real0_request.json").write_text(
            json.dumps(
                dict(
                    stage="Stage Real-0",
                    transport=a.transport,
                    port=port,
                    ros_domain_id=os.environ.get("ROS_DOMAIN_ID"),
                    profile=prof.to_dict(),
                    duration_s=duration_s,
                    baseline_s=baseline_s,
                    real_hardware_connected=not is_virtual,
                    automatic_home=False,
                ),
                indent=2,
            )
            + "\n"
        )

        prompts = RealOperatorPrompts(control / "tracking.jsonl", baseline_s + duration_s - 3.0, prof.step_label)

        report = native_run(
            config,
            DualImuMotionConfig(),
            source=live,
            parameters=params,
            axes=("roll", "pitch", "yaw"),
            duration=duration_s + baseline_s,
            plan_factory=plan_factory,
        )
        if is_virtual:
            report["sil_virtual_pty"] = port
            report["physical_hardware_write_count"] = 0
            report["virtual_uart_write_count"] = report.get("hardware_write_count", 0)
        (out / "experiment_report.json").write_text(json.dumps(report, indent=2) + "\n")

    finally:
        if prompts is not None:
            prompts.close()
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
    phys_w = report.get("physical_hardware_write_count", -1) if report else -1
    print(
        f"STAGE_REAL0_RUN_COMPLETE profile={prof.name} transport={a.transport} "
        f"outcome={outcome} mode0_exit={mode0_ok} physical_hw_writes={phys_w} out={out}",
        flush=True,
    )
    return 0 if report and outcome in ("motion_complete", "operator_stopped") and mode0_ok else 2


if __name__ == "__main__":
    raise SystemExit(main())
