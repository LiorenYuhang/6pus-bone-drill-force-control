"""Stage Real-1 Step 1: Explicit-Authorization Real-Hardware Runner (Shadow Mode ONLY).

- Never bypasses Stage Real-0's global lock; requires explicit per-run authorization:
  1) --transport real-hardware
  2) --authorize-real-hardware
  3) --operator-ack CONFIRM_REAL1_STEP1_SHADOW_NO_HOME
  4) env PUS6_REAL1_STEP1_AUTH=REAL1_STEP1_SHADOW_AUTHORIZED
  5) preflight_check.run_all_checks() == 0 fails AND 0 warns
  6) All 3 persistent /dev/serial/by-id/* ports idle (fuser rc=1)
  7) Interactive terminal YES confirmation (unless --non-interactive-confirmed)
- Hard-locks step1_shadow (Real1Step1ShadowPlan, ZERO XYZ dispatched to motors).
- Never executes HOME; never retries automatically; never overwrites output dirs.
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

_STAGE_REAL0 = Path(__file__).resolve().parent.parent / "stage_real0"
if str(_STAGE_REAL0) not in sys.path:
    sys.path.insert(0, str(_STAGE_REAL0))

import bootstrap_real0
from preflight_check import run_all_checks
from profiles import REAL_PROFILES, validate_profile_safety
import run_real as retained
from pus6_force_control.mode3_dual_imu import DualImuMotionConfig, RosDualImuSource, load_attitude_parameters
from pus6_force_control.mode3_process_runtime import run as native_run
from step1_shadow_plan import Real1Step1ShadowPlan
from tracking_tail import TrackingTail

REQUIRED_ACK = "CONFIRM_REAL1_STEP1_SHADOW_NO_HOME"
REQUIRED_AUTH_ENV_KEY = "PUS6_REAL1_STEP1_AUTH"
REQUIRED_AUTH_ENV_VAL = "REAL1_STEP1_SHADOW_AUTHORIZED"


def _assert_virtual_pty(port: str) -> str:
    real = os.path.realpath(port)
    if not real.startswith("/dev/pts/"):
        raise RuntimeError(f"HARD SAFETY BLOCK: virtual-pty forbids non-PTY port '{port}' ({real})")
    if not os.path.exists(real):
        raise RuntimeError(f"Virtual PTY missing: {real}")
    return real


def _assert_physical_ports_idle() -> str:
    for label, path in (
        ("motor_uart", bootstrap_real0.REAL_MOTOR_UART_BY_ID),
        ("base_imu", bootstrap_real0.REAL_BASE_IMU_BY_ID),
        ("platform_imu", bootstrap_real0.REAL_PLATFORM_IMU_BY_ID),
    ):
        if not os.path.exists(path):
            raise RuntimeError(f"Physical {label} missing: {path}")
        if subprocess.run(["fuser", "-s", path], capture_output=True).returncode != 1:
            raise RuntimeError(f"Physical {label} occupied; refuse second owner: {path}")
    return bootstrap_real0.REAL_MOTOR_UART_BY_ID


class Step1OperatorPrompts:
    """Operator rhythm prompts matching Stage Real-0 Manual Step 1."""

    def __init__(self, tracking_path: Path, baseline_s: float, duration_s: float) -> None:
        self.tail = TrackingTail(tracking_path, True)
        self.baseline_s = float(baseline_s)
        self.disturb_start_s = float(baseline_s + max(2.0, min(10.0, duration_s - 5.0)))
        self.stop_notice_s = float(baseline_s + max(1.0, duration_s - 3.0))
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
                mode = att.get("stage_d_mode") or att.get("stage_sim3_mode")
                el = float(att.get("stage_d_elapsed_s", 0.0))
                if mode == "legacy_attitude" and "base" not in self.seen:
                    self.seen.add("base")
                    print(f"[Step 1] 原 Force 姿态控制已接管(XYZ Shadow硬锁)，请保持静止 {self.baseline_s:.0f}s 采集基线。", flush=True)
                if mode == "six_dof" and att.get("translation_handover_complete") and "still" not in self.seen:
                    self.seen.add("still")
                    print("[Step 1] 基线完成，进入静止 Shadow 观察阶段，请继续保持基座完全静止。", flush=True)
                if mode == "six_dof" and el >= self.disturb_start_s and "disturb" not in self.seen:
                    self.seen.add("disturb")
                    print("[Step 1] 静止观察完成，现在可开始小幅手持基座扰动(XYZ仅记录Shadow不输出电机)。", flush=True)
                if mode == "six_dof" and el >= self.stop_notice_s and "stop" not in self.seen:
                    self.seen.add("stop")
                    print("[Step 1] 3秒后进入收尾阶段，请立即停止扰动并保持基座静止。", flush=True)
                if mode in ("runout", "final_hold") and mode not in self.seen:
                    self.seen.add(mode)
                    print(f"[Step 1] 进入 {mode}，请保持静止等待原生 Mode 0 锚定与安全退出。", flush=True)

    def close(self) -> None:
        self.done.set()
        self.thread.join(timeout=2.0)


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description="Stage Real-1 Step 1 Runner (Hard-Locked XYZ Shadow Mode)")
    p.add_argument(
        "--transport",
        choices=("dry-run-plan", "virtual-pty", "real-hardware"),
        default="dry-run-plan",
        help="Execution transport (default fail-closed: dry-run-plan)",
    )
    p.add_argument("--sim-pty", default=None, help="Virtual PTY (/dev/pts/N) for virtual-pty check")
    p.add_argument("--out", type=Path, default=None, help="Output directory (must not already exist)")
    p.add_argument("--duration", type=float, default=20.0, help="Observation duration after baseline [s] (5..30)")
    p.add_argument("--baseline-seconds", type=float, default=5.0, help="Static baseline duration [s] (2..10)")
    p.add_argument("--calibration", type=Path, default=bootstrap_real0.DEFAULT_CALIBRATION)
    p.add_argument("--attitude-yaml", type=Path, default=bootstrap_real0.DEFAULT_ATTITUDE_YAML)
    p.add_argument("--authorize-real-hardware", action="store_true", help="Explicit per-run hardware authorization")
    p.add_argument("--operator-ack", default="", help=f"Explicit operator token ({REQUIRED_ACK})")
    p.add_argument("--non-interactive-confirmed", action="store_true", help="Skip interactive YES prompt (authorized runs only)")
    return p.parse_args(argv)


def _enforce_real_hardware_gates(a: argparse.Namespace) -> str:
    if not a.authorize_real_hardware:
        raise RuntimeError("FAIL-CLOSED: real-hardware requires --authorize-real-hardware")
    if a.operator_ack != REQUIRED_ACK:
        raise RuntimeError(f"FAIL-CLOSED: real-hardware requires --operator-ack {REQUIRED_ACK}")
    if os.environ.get(REQUIRED_AUTH_ENV_KEY) != REQUIRED_AUTH_ENV_VAL:
        raise RuntimeError(f"FAIL-CLOSED: env {REQUIRED_AUTH_ENV_KEY}={REQUIRED_AUTH_ENV_VAL} is required")
    pf = run_all_checks()
    if pf["fail_count"] != 0 or pf["warn_count"] != 0:
        raise RuntimeError(
            f"FAIL-CLOSED: preflight must be 0 fails & 0 warns (got fails={pf['fail_count']}, warns={pf['warn_count']})"
        )
    port = _assert_physical_ports_idle()
    if not a.non_interactive_confirmed:
        if not sys.stdin.isatty():
            raise RuntimeError("FAIL-CLOSED: interactive terminal required (or pass --non-interactive-confirmed)")
        ans = input("[Step 1 安全确认] 确认物理急停就绪、平台行程居中、不执行HOME、仅启用Shadow Mode？输入 YES 继续: ").strip()
        if ans != "YES":
            raise RuntimeError("Operator declined interactive YES confirmation; no serial port opened.")
    return port


def main(argv: list[str] | None = None) -> int:
    a = parse_args(argv)
    prof = REAL_PROFILES["step1_shadow"]
    validate_profile_safety(prof)
    if not prof.vibration.shadow_mode or prof.controller_mode != "deploy_xyz_off":
        raise RuntimeError("HARD SAFETY BLOCK: step1_shadow profile integrity check failed")

    duration_s = float(a.duration)
    baseline_s = float(a.baseline_seconds)
    if not (5.0 <= duration_s <= 30.0) or not (2.0 <= baseline_s <= 10.0):
        print("FAIL-CLOSED: duration must be in [5, 30]s and baseline in [2, 10]s.", file=sys.stderr)
        return 2

    if a.transport == "dry-run-plan":
        doc = dict(
            stage="Stage Real-1 Step 1",
            mode="dry-run-plan (fail-closed, zero hardware/serial opened)",
            profile=prof.to_dict(),
            shadow_mode_hard_locked=True,
            xyz_dispatched_to_motors=False,
            resolved_duration_s=duration_s,
            resolved_baseline_s=baseline_s,
            persistent_ports=dict(
                motor_uart=bootstrap_real0.REAL_MOTOR_UART_BY_ID,
                base_imu=bootstrap_real0.REAL_BASE_IMU_BY_ID,
                platform_imu=bootstrap_real0.REAL_PLATFORM_IMU_BY_ID,
            ),
            required_authorization=dict(
                transport="real-hardware",
                flag="--authorize-real-hardware",
                operator_ack=REQUIRED_ACK,
                env=f"{REQUIRED_AUTH_ENV_KEY}={REQUIRED_AUTH_ENV_VAL}",
            ),
            automatic_home=False,
            automatic_retry=False,
        )
        print(json.dumps(doc, indent=2, ensure_ascii=False))
        return 0

    if a.transport == "real-hardware":
        try:
            port = _enforce_real_hardware_gates(a)
        except Exception as exc:
            print(str(exc), file=sys.stderr)
            return 3
        is_virtual, start_imus, data_source_label = False, True, "hardware"
    else:
        if not a.sim_pty:
            print("FAIL-CLOSED: --transport virtual-pty requires --sim-pty /dev/pts/N.", file=sys.stderr)
            return 2
        port = _assert_virtual_pty(a.sim_pty)
        is_virtual, start_imus, data_source_label = True, False, "mock"

    if a.out is None:
        print("FAIL-CLOSED: live run requires --out <new_directory>.", file=sys.stderr)
        return 2
    out = a.out.resolve()
    out.mkdir(parents=True, exist_ok=False)
    control = out / "control"
    control.mkdir()

    calib_data = json.loads(a.calibration.read_text())
    params = load_attitude_parameters(a.attitude_yaml)
    processes: list[subprocess.Popen] = []
    logs, source, prompts, report = [], None, None, None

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

        est = spawn(
            "estimator",
            [
                sys.executable,
                str(bootstrap_real0.STAGES_DIR / "stage_g/estimator.py"),
                "--out", str(out / "estimator"),
                "--calibration", str(a.calibration.resolve()),
            ],
        )
        col = spawn(
            "collector",
            [
                sys.executable,
                str(bootstrap_real0.STAGES_DIR / "dynamic_experiments/collect_dynamic.py"),
                "--ros-args",
                "-p", "experiment:=Stage_Real1_Step1_Shadow",
                "-p", f"data_source:={data_source_label}",
                "-p", f"duration_s:={duration_s + baseline_s + 45.0}",
                "-p", "output_root:=" + str(out / "raw"),
                "-p", "tracking_path:=" + str(control / "tracking.jsonl"),
                "-p", "tracking_from_start:=true",
            ],
        )
        live = retained.LiveSource(source, col, est, params)
        deadline = time.monotonic() + 15.0
        while not list((out / "raw").glob("*/metadata.json")) or source.node.count_publishers("/pus6/stage_d/task_state") < 1:
            if est.poll() is not None or col.poll() is not None or time.monotonic() > deadline:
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
        time.sleep(0.6)  # estimator >= 40 static Base IMU samples + DDS discovery

        plan_factory = partial(
            Real1Step1ShadowPlan,
            baseline_s=baseline_s,
            calibration=calib_data,
            vibration_config=prof.vibration,
            vmax_m_s=prof.vmax_m_s,
            amax_m_s2=prof.amax_m_s2,
            return_to_start=prof.return_to_start,
        )
        config = dict(
            epoch=int(time.time()), hardware_mode="active", port=port, baudrate=921600,
            realtime_diagnostics=True, output_dir=str(control), execute=True, dry_run=False,
            hardware_write_enabled=True, is_hardware_qualified=True, control_mode="force",
            maintenance_only=True, force_fault_recovery="position_reanchor",
            max_force_handover_displacement_steps=6,
            experiment_hold_velocity="encoder_cell_velocity_interval_v1",
            fixed_parent_cadence=True, compact_reference_diagnostics=True,
            sil_virtual_pty=is_virtual,
        )
        (out / "real1_step1_request.json").write_text(
            json.dumps(dict(
                stage="Stage Real-1 Step 1", transport=a.transport, port=port,
                ros_domain_id=os.environ.get("ROS_DOMAIN_ID"), profile=prof.to_dict(),
                shadow_mode_hard_locked=True, xyz_dispatched_to_motors=False,
                duration_s=duration_s, baseline_s=baseline_s,
                real_hardware_connected=not is_virtual, automatic_home=False, automatic_retry=False,
            ), indent=2) + "\n"
        )
        prompts = Step1OperatorPrompts(control / "tracking.jsonl", baseline_s, duration_s)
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
    print(f"STAGE_REAL1_STEP1_COMPLETE transport={a.transport} outcome={outcome} mode0_exit={mode0_ok} out={out}", flush=True)
    return 0 if report and outcome in ("motion_complete", "operator_stopped") and mode0_ok else 2


if __name__ == "__main__":
    raise SystemExit(main())
