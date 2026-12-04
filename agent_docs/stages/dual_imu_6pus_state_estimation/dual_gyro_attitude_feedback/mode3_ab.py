"""Compare native IMU and Dual Gyro on the shared Force Mode 3 control chain."""
import argparse
import json
from pathlib import Path
from threading import Lock
import time

import numpy as np
from scipy.spatial.transform import Rotation

from pus6_force_control.dual_imu_attitude import AXES, load_attitude_parameters
from pus6_force_control.mode3_dual_imu import DualImuMotionConfig, DualImuPlan, RosDualImuSource, SyntheticImuSource
from pus6_force_control.mode3_process_runtime import run as run_three_process
from pus6_force_control.process_recording import AsyncRecords
from pus6_force_control.position_attitude_math import apply_z90_transform, quat_to_rot_matrix, relative_quat

MODES = {"A": "platform_imu", "B": "dual_gyro"}


def record_imu(records, name, msg, receipt_ns, receiver_ros_ns):
    q, w, a = msg.orientation, msg.angular_velocity, msg.linear_acceleration
    records.submit("raw_imu.jsonl", dict(
        sensor=name, receipt_ns=receipt_ns, receiver_ros_ns=receiver_ros_ns, frame_id=msg.header.frame_id,
        header_ns=msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec,
        orientation_xyzw=[q.x, q.y, q.z, q.w], orientation_covariance=list(msg.orientation_covariance),
        gyro_rad_s=[w.x, w.y, w.z], angular_velocity_covariance=list(msg.angular_velocity_covariance),
        acceleration_m_s2=[a.x, a.y, a.z], linear_acceleration_covariance=list(msg.linear_acceleration_covariance),
    ))


class RecordedImuSource(RosDualImuSource):
    def __init__(self, parameters, *, records, **kwargs):
        self.records = records
        super().__init__(parameters, **kwargs)

    def receive(self, name, msg):
        receipt_ns = time.monotonic_ns()
        ros_now = self.node.get_clock().now().nanoseconds
        super().receive(name, msg)
        record_imu(self.records, name, msg, receipt_ns, ros_now)


class DualGyroImuSource(RecordedImuSource):
    def __init__(self, parameters, *, dual, **kwargs):
        self.dual = dual
        self.dual_lock = Lock()
        super().__init__(parameters, **kwargs)

    def receive(self, name, msg):
        from controller import feed_imu

        with self.dual_lock:
            now_ns = time.monotonic_ns()
            ros_now = self.node.get_clock().now().nanoseconds
            # Process gyro-only packets as well as the Base quaternion.
            feed_imu(self.dual, msg, "B" if name == "base" else "P", now_ns, ros_now)
            RosDualImuSource.receive(self, name, msg)
        record_imu(self.records, name, msg, now_ns, ros_now)


class SyntheticDualGyroSource(SyntheticImuSource):
    def __init__(self, duration, dual):
        super().__init__(duration)
        self.dual = dual
        self.dual_lock = Lock()
        self.previous = None

    def snapshot(self, now_ns):
        sample = super().snapshot(now_ns)
        q = sample["base_q_xyzw"]
        rotation = Rotation.from_quat(q)
        if self.previous is None:
            gyro = np.zeros(3)
        else:
            stamp, previous = self.previous
            if stamp == now_ns:
                return sample
            gyro = (previous.inv() * rotation).as_rotvec() / ((now_ns - stamp) * 1e-9)
        self.previous = now_ns, rotation
        for side in ("B", "P"):
            self.dual.imu(side, now_ns, now_ns, now_ns, gyro + self.dual.bias[side],
                          q if side == "B" else None)
        return sample


class DualGyroMode3Plan(DualImuPlan):
    """Supply the retained LADRC with the Dual Gyro attitude pair at one epoch."""

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.fallback = None
        self.last_world = self.controller.r0.copy()

    def ingest_joint_feedback(self, cycle, steps, rx_ns, faults):
        with self.source.dual_lock:
            now_ns = self.clock()
            self.source.dual.joint(now_ns, cycle, steps, rx_ns, faults)
        if isinstance(self.source, DualGyroImuSource):
            self.source.records.submit("dual_gyro_joint_input.jsonl", dict(
                now_ns=now_ns, uart_cycle_sequence=cycle, actual_positions_steps=steps,
                per_axis_rx_done_monotonic_ns=rx_ns, fault_codes=faults,
            ))

    def target(self, phase, elapsed_s):
        if phase != "stabilize":
            return super().target(phase, elapsed_s)
        from feedback import NOMINAL_Z90

        if hasattr(self.source, "activate"):
            self.source.activate(elapsed_s)
        with self.source.dual_lock:
            now_ns = self.clock()
            legacy_sample = self.source.snapshot(now_ns)
            est = self.source.dual.estimate(now_ns, self.controller.qb0)
        self.target_request = dict(ns=now_ns, phase=phase, phase_elapsed_s=elapsed_s)
        r0 = self.controller.r0
        qb0 = self.controller.qb0
        qp0 = self.controller.qp0
        c = NOMINAL_Z90
        legacy_r_wp = r0 @ quat_to_rot_matrix(apply_z90_transform(
            relative_quat(qp0, legacy_sample["platform_q_xyzw"])))
        sample = dict(legacy_sample)
        if self.fallback is None and not est["valid"]:
            self.fallback = est["reason"]
        aligned_now = self.fallback is None
        waiting_for_native_time = False
        if aligned_now:
            # W is the captured B0 frame. Both the FK attitude reference r0
            # and R_WB @ R_BP already use W, including on the first active tick.
            used_r_wp = np.asarray(est["r_wp"])
            rb = np.asarray(est["r_wb"])
            virtual_p = c.T @ r0.T @ used_r_wp @ c
            virtual_b = c.T @ rb @ c
            sample.update(
                platform_q_xyzw=(Rotation.from_quat(qp0) * Rotation.from_matrix(virtual_p)).as_quat().tolist(),
                base_q_xyzw=(Rotation.from_quat(qb0) * Rotation.from_matrix(virtual_b)).as_quat().tolist(),
                sample_ns=est["estimate_ns"], time_basis="dual_gyro_host_monotonic_prediction",
            )
            used = "dual_gyro"
        elif legacy_sample["sample_ns"] <= self.controller.last_ns:
            # The native common orientation epoch can lag the last prediction.
            # Keep the last dispatched target until native time catches up.
            used = "fallback_waiting_native_time"
            waiting_for_native_time = True
        else:
            used = "platform_imu"
            used_r_wp = legacy_r_wp
            step = Rotation.from_matrix(legacy_r_wp @ self.last_world.T).as_rotvec()
            size = np.linalg.norm(step)
            limit = np.deg2rad(0.5)
            if size > limit:
                used_r_wp = Rotation.from_rotvec(step * (limit / size)).as_matrix() @ self.last_world
                used = "platform_imu_fallback_transition"
                virtual_p = c.T @ r0.T @ used_r_wp @ c
                sample["platform_q_xyzw"] = (Rotation.from_quat(qp0) * Rotation.from_matrix(virtual_p)).as_quat().tolist()

        if waiting_for_native_time:
            pose = self.last_pose.copy()
            diagnostics = dict(self.controller.diagnostics, imu=sample, observer_updated=False)
        else:
            pose, diagnostics = self.controller.update(sample)
            if diagnostics["observer_updated"]:
                self.last_world = used_r_wp.copy()

        self.control_diagnostics = dict(
            diagnostics,
            attitude_feedback=dict(
                requested="dual_gyro",
                used=used,
                feedforward_aligned_now=aligned_now and diagnostics["observer_updated"],
                reference_r_wp=r0.tolist(),
                legacy_r_wp=legacy_r_wp.tolist(),
                legacy_imu=legacy_sample,
                used_r_wp=self.last_world.tolist(),
                fallback=self.fallback,
                estimate=est,
            ),
        )
        self.target_request["requested_pose_m_rad"] = pose.tolist()
        pose, q, constraint = self.constrain_pose(pose)
        self.target_request.update(constraint)
        self.control_diagnostics = dict(self.control_diagnostics, target_constraint=constraint)
        self.last_pose = pose.copy()
        return pose, q


def run_ab(mode, axis, out, duration, *, hardware, hardware_qualified, start_imus, source_override=None, initial_steps=None):
    if mode not in MODES:
        raise ValueError("mode must be A or B")
    if axis not in (*AXES, "combined") or not np.isfinite(duration) or duration <= 0:
        raise ValueError("valid axis and positive finite duration required")
    if hardware and (not hardware_qualified or source_override is not None):
        raise ValueError("active A/B requires --hardware-qualified and live ROS IMUs")
    axes = AXES if axis == "combined" else (axis,)
    parameters = load_attitude_parameters()
    out = Path(out)
    out.mkdir(parents=True, exist_ok=False)
    source = source_override
    records = None
    meta = dict(mode=mode, attitude_feedback=MODES[mode], axis=axis, duration_s=duration,
                hardware=hardware, start_imus=start_imus)
    if mode == "B" and source_override is None:
        import yaml
        from controller import make_estimator
        from feedback import bootstrap_v2

        meta["dual_gyro_calibration"] = json.loads(bootstrap_v2.DEFAULT_CALIBRATION.read_text())
        meta["dual_gyro_geometry"] = yaml.safe_load(bootstrap_v2.DEFAULT_GEOMETRY.read_text())
        dual = make_estimator(meta["dual_gyro_calibration"], meta["dual_gyro_geometry"])
    (out / "ab_meta.json").write_text(json.dumps(meta, indent=2) + "\n")
    try:
        if source is None:
            if hardware:
                records = AsyncRecords(out)
                if mode == "A":
                    source = RecordedImuSource(parameters, records=records, start_imus=start_imus, output_dir=out)
                else:
                    source = DualGyroImuSource(parameters, records=records, start_imus=start_imus, output_dir=out, dual=dual)
            else:
                source = SyntheticImuSource(duration) if mode == "A" else SyntheticDualGyroSource(duration, dual)
        config = dict(
            epoch=int(time.time()),
            hardware_mode="active" if hardware else "mock",
            mock_initial_positions=[int(x) for x in (initial_steps or [1000] * 6)],
            port="/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0",
            baudrate=921600,
            output_dir=str(out),
            report_filename="dual_imu_report.json",
            execute=True,
            dry_run=False,
            hardware_write_enabled=True,
            is_hardware_qualified=True,
            control_mode="force",
            maintenance_only=True,
            force_fault_recovery="position_reanchor",
            max_force_handover_displacement_steps=6,
            finish_after_stabilize=True,
            realtime_diagnostics=True,
            compact_reference_diagnostics=True,
        )
        report = run_three_process(
            config, DualImuMotionConfig(), source=source, parameters=parameters,
            axes=axes, duration=duration, plan_factory=None if mode == "A" else DualGyroMode3Plan,
        )
    finally:
        try:
            if source_override is None and source is not None:
                source.close()
        finally:
            if records is not None:
                health = records.close()
                (out / "raw_imu_recording.json").write_text(json.dumps(health, indent=2) + "\n")
    if records is not None:
        report["raw_imu_recording"] = health
        report["recording_complete"] &= health["closed"] and health["dropped"] == 0 and health["error"] is None
        (out / "dual_imu_report.json").write_text(json.dumps(report, indent=2) + "\n")
    return report


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--mode", choices=MODES, required=True)
    p.add_argument("--axis", choices=("roll", "pitch", "yaw", "combined"), required=True)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--duration", type=float, required=True)
    p.add_argument("--hardware", action="store_true")
    p.add_argument("--hardware-qualified", action="store_true")
    p.add_argument("--start-imus", action="store_true")
    args = p.parse_args(argv)
    if args.hardware and not args.hardware_qualified:
        p.error("--hardware requires --hardware-qualified")
    report = run_ab(args.mode, args.axis, args.out, args.duration,
                    hardware=args.hardware, hardware_qualified=args.hardware_qualified,
                    start_imus=args.start_imus)
    print(json.dumps({k: report.get(k) for k in ("outcome", "all_mode0_exit_confirmed", "hardware_write_count")}, indent=2))
    return 0 if report.get("outcome") == "motion_complete" and report.get("all_mode0_exit_confirmed") else 2


if __name__ == "__main__":
    raise SystemExit(main())
