"""Read-only ROS 2 bypass for the CCSV-Online-2.1 candidate.

Subscribes: /pus6/imu_base/data, /pus6/imu_platform/data, /pus6/joint_feedback/timed
Publishes:  /pus6/ccsv_online_v2/relative_state (std_msgs/msg/String JSON)
Zero serial/driver/motor access (hardware_write_count = 0).
"""
from __future__ import annotations

import argparse
from collections import deque
import json
from pathlib import Path
import resource
import signal
import sys
import time
import numpy as np
import yaml

import bootstrap_v2
from online_estimator_v2 import CcsvOnlineEstimatorV2

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Imu
from std_msgs.msg import String
from pus6_msgs.msg import TimedJointFeedback
from pus6_state_estimation.recording import AsyncJsonlWriter

OUT_TOPIC = "/pus6/ccsv_online_v2/relative_state"


def _imu_source_times(header_stamp, ros_now_ns: int, available_ns: int,
                      jitter_ns: int = 0) -> tuple[int, int]:
    """Map a shared ROS clock's publication age onto local CLOCK_MONOTONIC."""
    source_id = header_stamp.sec * 1_000_000_000 + header_stamp.nanosec
    if not 0 < source_id <= ros_now_ns:
        raise ValueError("unstamped IMU or source clock ahead of receiver")
    # Synthetic jitter changes the age, never the actual callback availability
    # or the publisher's identity used to reject duplicated deliveries.
    source_ns = available_ns - (ros_now_ns - source_id)
    return min(available_ns, source_ns + jitter_ns), source_id


class CcsvOnlineBypassNodeV2(Node):
    def __init__(self, out_dir: Path, calib: dict, geo_cfg: dict, args: argparse.Namespace) -> None:
        super().__init__("ccsv_online_v2_1_a072_bypass_estimator")
        self.out_dir = out_dir
        # Base source identity is already strictly increasing. Every newly
        # accepted Base frame advances the state even when callbacks bunch up.
        self.est = CcsvOnlineEstimatorV2(
            calib, geo_cfg, history_s=args.history_ms / 1000.0, emit_min_dt_ms=0.0)
        self.writer = AsyncJsonlWriter(out_dir)
        self.args = args
        self._rng = np.random.default_rng(args.seed)
        self._delayed_joints: deque[tuple[int, dict]] = deque(maxlen=64)
        self._comp_ns, self._out_stamps, self._verify_comp_ns = (deque(maxlen=16384) for _ in range(3))
        self._over_5ms, self._dropped_sim_joints = 0, 0
        self._t_ref_ns: int | None = None

        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.pub = self.create_publisher(String, OUT_TOPIC, qos)
        self.create_subscription(Imu, "/pus6/imu_base/data", lambda m: self._on_imu("B", m), qos_profile_sensor_data)
        self.create_subscription(Imu, "/pus6/imu_platform/data", lambda m: self._on_imu("P", m), qos_profile_sensor_data)
        self.create_subscription(TimedJointFeedback, "/pus6/joint_feedback/timed", self._on_joint, qos_profile_sensor_data)
        self.create_timer(0.010, self._on_watchdog)
        if args.sim_joint_delay_ms > 0.0:
            self.create_timer(0.002, self._flush_delayed_joints)

    def _in_fault_window(self, now_ns: int) -> bool:
        if self.est._anchor is None:
            return False
        if self._t_ref_ns is None:
            self._t_ref_ns = now_ns
        el = (now_ns - self._t_ref_ns) * 1e-9
        return self.args.fault_start_s <= el <= self.args.fault_end_s

    def _emit_pkt(self, pkt: dict) -> None:
        pkt["stream"] = "ccsv_relative_state"
        data = json.dumps(pkt, allow_nan=False, separators=(",", ":"))
        c_ns = int(pkt["compute_ns"])
        self._comp_ns.append(c_ns)
        self._out_stamps.append(int(pkt["stamp_ns"]))
        if c_ns > 5_000_000:
            self._over_5ms += 1
        self.writer.submit(pkt)
        self.pub.publish(String(data=data))

    def _on_watchdog(self) -> None:
        pkt = self.est.on_watchdog_tick(time.monotonic_ns())
        if pkt is not None:
            self._emit_pkt(pkt)

    def _on_imu(self, side: str, msg: Imu) -> None:
        now_ns = time.monotonic_ns()
        if self._in_fault_window(now_ns) and side in self.args.sim_drop_imu:
            return
        jitter_ns = 0
        if self.args.sim_imu_jitter_ms > 0.0:
            jitter_ns = int(round(self._rng.uniform(-self.args.sim_imu_jitter_ms, self.args.sim_imu_jitter_ms) * 1e6))
        try:
            source_ns, source_id = _imu_source_times(
                msg.header.stamp, self.get_clock().now().nanoseconds, now_ns, jitter_ns)
        except ValueError:
            self.est.stats["imu_source_age_rejected"] += 1
            return
        g = np.array([msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z], dtype=float)
        a = np.array([msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z], dtype=float)
        if side == "P" and self._in_fault_window(now_ns):
            if self.args.sim_gyro_bias != 0.0:
                b = self.args.sim_gyro_bias
                g = g + np.array([b, -0.6 * b, 0.4 * b])
            if self.args.sim_accel_bias != 0.0:
                b = self.args.sim_accel_bias
                a = a + np.array([b, -0.7 * b, 0.5 * b])
        pkt = self.est.on_imu(side, source_ns, g, a,
                              available_ns=now_ns, source_id_ns=source_id)
        if pkt is not None:
            self._emit_pkt(pkt)

    def _ingest_joint(self, ev: dict) -> None:
        t0 = time.perf_counter_ns()
        vinfo = self.est.on_joint_feedback(ev)
        self._verify_comp_ns.append(time.perf_counter_ns() - t0)
        if vinfo is not None:
            self.writer.submit(dict(
                stream="ccsv_verify", anchor_ns=vinfo["anchor_ns"], ready_ns=vinfo["ready_ns"],
                res_rms_um=vinfo["res_rms_um"], n_axes=len(vinfo["scored"]),
                w_rot=self.est._cred.w_rot, w_trans=self.est._cred.w_trans,
                separability=self.est._cred.separability, mode=self.est._cred.mode,
            ))

    def _flush_delayed_joints(self) -> None:
        now_ns = time.monotonic_ns()
        while self._delayed_joints and self._delayed_joints[0][0] <= now_ns:
            _, ev = self._delayed_joints.popleft()
            ev["monotonic_ns"] = now_ns
            self._ingest_joint(ev)

    def _on_joint(self, msg: TimedJointFeedback) -> None:
        if self.args.sim_joint_drop_rate > 0.0 and self._rng.random() < self.args.sim_joint_drop_rate:
            self._dropped_sim_joints += 1
            return
        now_ns = time.monotonic_ns()
        ev = dict(
            monotonic_ns=now_ns,
            raw=dict(
                raw_steps=list(msg.raw_steps),
                per_axis_rx_done_monotonic_ns=list(msg.per_axis_rx_done_monotonic_ns),
                fault_codes=list(msg.fault_codes),
                uart_cycle_sequence=int(msg.uart_cycle_sequence),
            ),
        )
        if self.args.sim_joint_delay_ms > 0.0:
            self._delayed_joints.append((now_ns + int(round(self.args.sim_joint_delay_ms * 1e6)), ev))
        else:
            self._ingest_joint(ev)

    def build_health(self, writer_res: dict) -> dict:
        c_ms = np.asarray(self._comp_ns, dtype=float) * 1e-6
        v_ms = np.asarray(self._verify_comp_ns, dtype=float) * 1e-6
        st = np.asarray(self._out_stamps, dtype=np.int64)
        gaps_ms = np.diff(st) * 1e-6 if len(st) > 1 else np.array([0.0])
        hz = float((len(st) - 1) / ((st[-1] - st[0]) * 1e-9)) if len(st) > 1 and st[-1] > st[0] else 0.0
        pct = lambda a, q: round(float(np.percentile(a, q)), 4) if len(a) else 0.0
        return dict(
            output_rate_hz=round(hz, 2), outputs=self.est.output_seq,
            profiling_window_outputs=len(self._comp_ns), over_5ms_budget=self._over_5ms,
            imu_step_compute_ms=dict(p50=pct(c_ms, 50), p95=pct(c_ms, 95), p99=pct(c_ms, 99), max=round(float(np.max(c_ms)), 4) if len(c_ms) else 0.0),
            verify_step_compute_ms=dict(p50=pct(v_ms, 50), p95=pct(v_ms, 95), p99=pct(v_ms, 99), max=round(float(np.max(v_ms)), 4) if len(v_ms) else 0.0),
            output_gap_ms=dict(p50=pct(gaps_ms, 50), p95=pct(gaps_ms, 95), max=round(float(np.max(gaps_ms)), 3)),
            sim_dropped_joints=self._dropped_sim_joints,
            max_rss_mb=round(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024.0, 2),
            estimator=self.est.health_snapshot(), writer=writer_res, hardware_write_count=0,
        )


def main() -> int:
    p = argparse.ArgumentParser(description="Read-only ROS 2 bypass for CCSV-Online-2.1")
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--calibration", type=Path, default=bootstrap_v2.DEFAULT_CALIBRATION)
    p.add_argument("--geometry", type=Path, default=bootstrap_v2.DEFAULT_GEOMETRY)
    p.add_argument("--history-ms", type=float, default=100.0)
    p.add_argument("--sim-gyro-bias", type=float, default=0.0)
    p.add_argument("--sim-accel-bias", type=float, default=0.0)
    p.add_argument("--sim-drop-imu", default="", choices=("", "B", "P", "BP"))
    p.add_argument("--sim-joint-drop-rate", type=float, default=0.0)
    p.add_argument("--sim-imu-jitter-ms", type=float, default=0.0)
    p.add_argument("--sim-joint-delay-ms", type=float, default=0.0)
    p.add_argument("--fault-start-s", type=float, default=1e9)
    p.add_argument("--fault-end-s", type=float, default=1e9)
    p.add_argument("--seed", type=int, default=42)
    args = p.parse_args()
    args.out.mkdir(parents=True, exist_ok=False)

    calib = json.loads(args.calibration.read_text())
    geo_cfg = yaml.safe_load(args.geometry.read_text())
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = CcsvOnlineBypassNodeV2(args.out, calib, geo_cfg, args)
    stop = [False]
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.__setitem__(0, True))
    try:
        while not stop[0] and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.001)
    finally:
        wres = node.writer.close()
        health = node.build_health(wres)
        assert not ({"serial", "pus6_motor_driver"} & {m.split(".")[0] for m in sys.modules})
        (args.out / "ccsv_online_health.json").write_text(json.dumps(health, indent=2) + "\n")
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
