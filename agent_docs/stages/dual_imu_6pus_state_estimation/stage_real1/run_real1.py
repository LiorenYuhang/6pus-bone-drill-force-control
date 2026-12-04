"""Stage Real-1: Streamlined Real-Hardware Runner (Step 2 / Step 3 / Step 4).

- Clean CLI: --profile <name> --real --out <new_dir> (no env vars, no long ack tokens, no YES prompts).
- Safe default: without --real or --sim-pty, prints resolved config and exits without opening serial.
- Retains all hardware protections: conservative profile ceilings, /dev/serial/by-id single-owner
  check, single ROS2 publisher check, no HOME, no overwrite, untouched Force/PID/UART limits.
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
from deploy_plan import StageSim3DeployPlan
from profiles import REAL_PROFILES, validate_profile_safety
import run_real as retained
from pus6_force_control.mode3_dual_imu import DualImuMotionConfig, RosDualImuSource, load_attitude_parameters
from pus6_force_control.mode3_process_runtime import run as native_run
from step1_shadow_plan import Real1Step1ShadowPlan
from tracking_tail import TrackingTail
import numpy as np
from scipy.spatial.transform import Rotation


class Real1DeployPlan(StageSim3DeployPlan):
    """Avoids 1.0s FastDDS discovery race at stabilize t=0 without weakening any runtime check."""

    def target(self, phase: str, elapsed_s: float):
        if phase == "stabilize" and elapsed_s < min(2.0, self.baseline_s) and getattr(self.source, "latest", None) is None:
            now = self.clock()
            sample = self.source.snapshot(now)
            legacy_pose, legacy = self.controller.update(sample)
            dt = 0.020 if self.last_target_clock is None else float(np.clip((now - self.last_target_clock) * 1e-9, 0.002, 0.08))
            gov = self.governor.update(legacy_pose[:3], Rotation.from_euler("xyz", legacy_pose[3:]).as_matrix(), dt)
            pose, q = np.asarray(gov["coordinated_pose"], dtype=float), np.asarray(gov["q"], dtype=float)
            self.last_pose, self.last_q, self.last_target_clock = pose.copy(), q.copy(), now
            self.baseline_cycles += 1
            self.target_request = dict(ns=now, phase=phase, phase_elapsed_s=elapsed_s, requested_pose_m_rad=legacy_pose.tolist(), target_reachable=True)
            self.control_diagnostics = dict(
                status="stabilize", stage_d_mode="legacy_attitude", stage_e_mode="legacy_attitude",
                stage_sim3_mode="legacy_attitude", stage_d_elapsed_s=elapsed_s, imu=sample, latest_imu=sample,
                legacy=legacy, reference_velocity_m_s=self.governor.v.tolist(), reference_saturated=bool(gov["saturated"]),
            )
            return pose, q
        return super().target(phase, elapsed_s)


def _check_physical_ports() -> str:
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


class OperatorPrompts:
    def __init__(self, tracking_path: Path, step_label: str, is_stationary: bool, stop_notice_s: float) -> None:
        self.tail = TrackingTail(tracking_path, True)
        self.step_label = step_label
        self.is_stationary = is_stationary
        self.stop_notice_s = float(stop_notice_s)
        self.done = threading.Event()
        self.seen: set[str] = set()
        self.thread = threading.Thread(target=self._work, daemon=True)
        self.thread.start()

    def _work(self) -> None:
        while not self.done.wait(0.05):
            for row in self.tail.poll():
                if not row.get("tx_end_ns"):
                    continue
                att = row.get("attitude") or {}
                mode = att.get("stage_d_mode") or att.get("stage_sim3_mode")
                el = float(att.get("stage_d_elapsed_s", 0.0))
                if mode == "legacy_attitude" and "base" not in self.seen:
                    self.seen.add("base")
                    print(f"[{self.step_label}] 原 Force 姿态控制已接管，请保持基座静止采集基线。", flush=True)
                if mode == "six_dof" and att.get("translation_handover_complete") and "six_dof" not in self.seen:
                    self.seen.add("six_dof")
                    msg = "XYZ 保守通道已接入，请全程保持基座静止观察是否出现自主平移。" if self.is_stationary else "XYZ 通道已接入，请按步骤施加小幅手持扰动。"
                    print(f"[{self.step_label}] {msg}", flush=True)
                if mode == "six_dof" and not self.is_stationary and el >= self.stop_notice_s and "stop" not in self.seen:
                    self.seen.add("stop")
                    print(f"[{self.step_label}] 3 秒后进入收尾，请停止扰动并平稳放回静止。", flush=True)
                if mode in ("runout", "final_hold") and mode not in self.seen:
                    self.seen.add(mode)
                    print(f"[{self.step_label}] 进入 {mode}，请保持静止等待 Mode 0 锚定退出。", flush=True)

    def close(self) -> None:
        self.done.set()
        self.thread.join(timeout=2.0)


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description="Stage Real-1 Streamlined Real-Hardware Runner")
    p.add_argument("--profile", choices=sorted(REAL_PROFILES.keys()), required=True)
    p.add_argument("--real", action="store_true", help="Run on real 6PUS + dual H30 hardware")
    p.add_argument("--sim-pty", default=None, help="Optional virtual PTY (/dev/pts/N) for SIL check")
    p.add_argument("--out", type=Path, default=None, help="New output directory (never overwritten)")
    p.add_argument("--duration", type=float, default=None, help="Observation duration [s] (5..30)")
    p.add_argument("--baseline-seconds", type=float, default=None, help="Baseline duration [s] (2..10)")
    p.add_argument("--calibration", type=Path, default=bootstrap_real0.DEFAULT_CALIBRATION)
    p.add_argument("--attitude-yaml", type=Path, default=bootstrap_real0.DEFAULT_ATTITUDE_YAML)
    return p.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    a = parse_args(argv)
    prof = REAL_PROFILES[a.profile]
    validate_profile_safety(prof)
    dur_s = prof.duration_s if a.duration is None else float(a.duration)
    base_s = prof.baseline_s if a.baseline_seconds is None else float(a.baseline_seconds)
    if not (5.0 <= dur_s <= 30.0) or not (2.0 <= base_s <= 10.0):
        print("Error: duration must be in [5, 30]s and baseline in [2, 10]s.", file=sys.stderr)
        return 2

    if not a.real and not a.sim_pty:
        print(json.dumps(dict(mode="dry-run-plan", profile=prof.to_dict(), duration_s=dur_s, baseline_s=base_s), indent=2, ensure_ascii=False))
        return 0
    if a.real and a.sim_pty:
        print("Error: specify either --real or --sim-pty, not both.", file=sys.stderr)
        return 2
    if a.out is None:
        print("Error: --out <new_dir> is required.", file=sys.stderr)
        return 2
    if a.real:
        port, is_virtual, start_imus, src_lbl = _check_physical_ports(), False, True, "hardware"
    else:
        real_pty = os.path.realpath(a.sim_pty)
        if not real_pty.startswith("/dev/pts/") or not os.path.exists(real_pty):
            print(f"Error: invalid virtual PTY: {a.sim_pty}", file=sys.stderr)
            return 2
        port, is_virtual, start_imus, src_lbl = real_pty, True, False, "mock"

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
        est = spawn("estimator", [
            sys.executable, str(bootstrap_real0.STAGES_DIR / "stage_g/estimator.py"),
            "--out", str(out / "estimator"), "--calibration", str(a.calibration.resolve()),
        ])
        col = spawn("collector", [
            sys.executable, str(bootstrap_real0.STAGES_DIR / "dynamic_experiments/collect_dynamic.py"),
            "--ros-args", "-p", f"experiment:=Stage_Real1_{prof.name}",
            "-p", f"data_source:={src_lbl}", "-p", f"duration_s:={dur_s + base_s + 45.0}",
            "-p", "output_root:=" + str(out / "raw"),
            "-p", "tracking_path:=" + str(control / "tracking.jsonl"), "-p", "tracking_from_start:=true",
        ])
        live = retained.LiveSource(source, col, est, params)
        deadline = time.monotonic() + 15.0
        while not list((out / "raw").glob("*/metadata.json")) or source.node.count_publishers("/pus6/stage_d/task_state") < 1:
            if est.poll() is not None or col.poll() is not None or time.monotonic() > deadline:
                raise RuntimeError("ROS2 estimator or collector failed to start")
            time.sleep(0.05)
        imu_deadline = time.monotonic() + 10.0
        while True:
            try:
                source.snapshot(time.monotonic_ns())
                break
            except ValueError:
                if time.monotonic() > imu_deadline:
                    raise RuntimeError("Timed out waiting for fresh Dual-IMU topics")
                time.sleep(0.02)
        time.sleep(0.6)

        plan_cls = Real1Step1ShadowPlan if prof.name == "step1_shadow" else Real1DeployPlan
        plan_factory = partial(
            plan_cls, baseline_s=base_s, calibration=calib_data, vibration_config=prof.vibration,
            vmax_m_s=prof.vmax_m_s, amax_m_s2=prof.amax_m_s2, return_to_start=prof.return_to_start,
        )
        config = dict(
            epoch=int(time.time()), hardware_mode="active", port=port, baudrate=921600,
            realtime_diagnostics=True, output_dir=str(control), execute=True, dry_run=False,
            hardware_write_enabled=True, is_hardware_qualified=True, control_mode="force",
            maintenance_only=True, force_fault_recovery="position_reanchor",
            max_force_handover_displacement_steps=6,
            experiment_hold_velocity="encoder_cell_velocity_interval_v1",
            fixed_parent_cadence=True, compact_reference_diagnostics=True, sil_virtual_pty=is_virtual,
        )
        (out / "real1_request.json").write_text(json.dumps(dict(
            profile=prof.to_dict(), port=port, real_hardware=not is_virtual,
            duration_s=dur_s, baseline_s=base_s, automatic_home=False,
        ), indent=2) + "\n")
        prompts = OperatorPrompts(control / "tracking.jsonl", prof.step_label, prof.name == "step2_zero_conservative", base_s + dur_s - 3.0)
        report = native_run(config, DualImuMotionConfig(), source=live, parameters=params, axes=("roll", "pitch", "yaw"), duration=dur_s + base_s, plan_factory=plan_factory)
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
                    proc.terminate(); proc.wait(timeout=3.0)
        if source is not None:
            source.close()
        for lf in logs:
            lf.close()

    outcome = report.get("outcome") if report else "failed"
    mode0_ok = bool(report and report.get("all_mode0_exit_confirmed"))
    print(f"STAGE_REAL1_COMPLETE profile={prof.name} outcome={outcome} mode0_exit={mode0_ok} out={out}", flush=True)
    return 0 if report and outcome in ("motion_complete", "operator_stopped") and mode0_ok else 2


if __name__ == "__main__":
    raise SystemExit(main())
