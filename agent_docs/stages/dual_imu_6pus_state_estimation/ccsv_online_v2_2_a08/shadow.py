"""Independent A07.2 ROS Shadow estimator and read-only 50 Hz observer."""
from __future__ import annotations

import argparse
from collections import Counter
import json
from pathlib import Path
import signal
import sys
import time

sys.dont_write_bytecode = True
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "ccsv_online_v2_1_a072"))
import bootstrap_v2
from ccsv_online_ros2_node_v2 import _imu_source_times
from online_estimator_v2 import CcsvOnlineEstimatorV2

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from scipy.spatial.transform import Rotation
import yaml
from pus6_msgs.msg import TimedJointFeedback
from pus6_state_estimation.recording import AsyncJsonlWriter
from pus6_kinematics.kinematics_interface import KinematicsError
import numpy as np
from sensor_msgs.msg import Imu
from std_msgs.msg import String

from protocol import BASE, ENCODER, METHODS, PERIOD_NS, PLATFORM, STATE, freshness


def header_ns(msg):
    return msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec


def feedback(msg, at):
    return dict(monotonic_ns=at, header_ns=header_ns(msg), source=int(msg.source),
                raw=dict(raw_steps=list(map(int, msg.raw_steps)), fault_codes=list(map(int, msg.fault_codes)),
                         uart_cycle_sequence=int(msg.uart_cycle_sequence),
                         per_axis_rx_done_monotonic_ns=list(map(int, msg.per_axis_rx_done_monotonic_ns))))


def configuration(args):
    return (json.loads(args.calibration.read_text()), yaml.safe_load(args.geometry.read_text()))


def accepted_source(args):
    return (TimedJointFeedback.SOURCE_HARDWARE if args.source == "hardware"
            else TimedJointFeedback.SOURCE_MOCK)


class ShadowEstimator(Node):
    def __init__(self, args):
        super().__init__("ccsv_a08_shadow", enable_rosout=False, start_parameter_services=False)
        self.args = args
        self.est = CcsvOnlineEstimatorV2(*configuration(args))
        self.counts = Counter()
        self.input_spans = {}
        self.latest = None
        self.adopted = None
        self.last_published = None
        self.wire_sequence = 0
        self.clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.pub = self.create_publisher(String, args.state_topic,
                                         QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(Imu, args.base_topic, lambda msg: self._imu("B", msg), qos_profile_sensor_data)
        self.create_subscription(Imu, args.platform_topic, lambda msg: self._imu("P", msg), qos_profile_sensor_data)
        self.create_subscription(TimedJointFeedback, args.encoder_topic, self._joint, qos_profile_sensor_data)
        self.create_timer(.010, self._watchdog_publish, clock=self.clock)

    def _record_input(self, name, stamp):
        record = self.input_spans.setdefault(name, [stamp, stamp, 0])
        record[1] = stamp
        record[2] += 1

    def _imu(self, side, msg):
        now = time.monotonic_ns()
        self.counts[f"imu_{side}_received"] += 1
        self._record_input(side, now)
        if msg.angular_velocity_covariance[0] == -1.0 or msg.linear_acceleration_covariance[0] == -1.0:
            self.counts[f"imu_{side}_missing_vector"] += 1
            return
        try:
            stamp, identity = _imu_source_times(msg.header.stamp, self.get_clock().now().nanoseconds, now)
        except ValueError:
            self.counts[f"imu_{side}_bad_stamp"] += 1
            return
        g, a = msg.angular_velocity, msg.linear_acceleration
        packet = self.est.on_imu(side, stamp, (g.x, g.y, g.z), (a.x, a.y, a.z),
                                 available_ns=now, source_id_ns=identity)
        self._capture(packet)

    def _joint(self, msg):
        now = time.monotonic_ns()
        self.counts["encoder_received"] += 1
        if msg.source != accepted_source(self.args):
            self.counts["encoder_wrong_source"] += 1
            return
        self._record_input("encoder", now)
        event = feedback(msg, now)
        before = self.est._anchor
        self.est.on_joint_feedback(event)
        if self.est._anchor is not before:
            self.adopted = event
            self.counts["encoder_anchors"] += 1

    def _capture(self, packet):
        if packet is None:
            return
        anchor = self.est._anchor
        raw = self.adopted["raw"]
        packet.update(imu_source_ns={side: slot[0] if slot is not None else None
                                     for side, slot in self.est._imu_latest.items()},
                      imu_source_id_ns=self.est._last_imu_source.copy(),
                      encoder_rx_ns=raw["per_axis_rx_done_monotonic_ns"],
                      encoder_cycle=raw["uart_cycle_sequence"],
                      encoder_header_ns=self.adopted["header_ns"],
                      encoder_source=self.adopted["source"],
                      shadow_valid=packet["state_valid"], invalid_reason=None)
        gyro = self.est._live_rot_d
        self.latest = (packet, anchor, gyro if packet["state_valid"] else None)

    def _watchdog_publish(self):
        now = time.monotonic_ns()
        self._capture(self.est.on_watchdog_tick(now))
        if self.latest is None:
            return
        original, anchor, gyro = self.latest
        packet = original.copy()
        reason = "anchor_ik_failed" if self.est._anchor_ik_failed else freshness(packet, now)
        identity = packet["sequence"], reason
        if identity == self.last_published:
            return
        if reason is None:
            elapsed = (packet["stamp_ns"] - anchor.anchor_ns) * 1e-9
            cv_position = anchor.p0 + elapsed * anchor.v0
            cv_rotation = Rotation.from_rotvec(elapsed * anchor.nu0).as_matrix() @ anchor.R0
            try:
                q_cv,q_gyro=(np.asarray(self.est.kin.inverse_kinematics(
                    np.r_[cv_position,Rotation.from_matrix(rot).as_euler("xyz")]))
                    for rot in (cv_rotation,gyro))
                comparators_valid=all(q.shape==(6,) and np.isfinite(q).all() for q in (q_cv,q_gyro))
            except (ValueError, ArithmeticError, np.linalg.LinAlgError, KinematicsError):
                comparators_valid=False
            if not comparators_valid:
                # Analysis cannot form a common-domain comparison. The A07.2
                # estimate keeps its own validity and is still consumable.
                methods = None
                self.counts["comparison_ik_failed"] += 1
            else:
                methods = dict(
                    encoder_cv=dict(p_BP_m=cv_position.tolist(), quat_BP_xyzw=Rotation.from_matrix(cv_rotation).as_quat().tolist(),
                                    q_pred_m=q_cv.tolist()),
                    dual_gyro=dict(p_BP_m=cv_position.tolist(), quat_BP_xyzw=Rotation.from_matrix(gyro).as_quat().tolist(),
                                   q_pred_m=q_gyro.tolist()),
                    ccsv={key: packet[key] for key in ("p_BP_m", "quat_BP_xyzw", "q_pred_m")})
        else:
            methods = None
        self.last_published = identity
        self.wire_sequence += 1
        packet.update(shadow_sequence=self.wire_sequence, estimator_state_valid=original["state_valid"],
                      state_valid=reason is None, shadow_valid=reason is None,
                      invalid_reason=reason, methods=methods, publish_begin_ns=time.monotonic_ns())
        self.pub.publish(String(data=json.dumps(packet, allow_nan=False, separators=(",", ":"))))

    def result(self):
        return dict(counts=self.counts, published=self.wire_sequence, estimate=self.est.health_snapshot(),
                    input_rates={name: dict(count=n, first_ns=a, last_ns=b,
                                           observed_hz=(n-1)*1e9/(b-a) if b>a else None)
                                 for name,(a,b,n) in self.input_spans.items()},
                    hardware_write_count=0)


class Observer(Node):
    def __init__(self, args, writer):
        super().__init__("ccsv_a08_observer", enable_rosout=False, start_parameter_services=False)
        self.args = args
        self.writer = writer
        self.latest = None
        self.last_slot = -1
        self.done = False
        self.graph_recorded = False
        self.clock_steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_subscription(String, args.state_topic, self._state,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(TimedJointFeedback, args.encoder_topic, self._joint, qos_profile_sensor_data)
        self.epoch = self.clock_steady.now().nanoseconds + PERIOD_NS + int(args.warmup * 1e9)
        self.end = self.epoch + args.seconds * 1_000_000_000
        self.create_timer(PERIOD_NS * 1e-9, self._tick, clock=self.clock_steady)

    def _state(self, message):
        at = time.monotonic_ns()
        try:
            packet = json.loads(message.data)
            seq = packet["shadow_sequence"]
            stamp = packet["stamp_ns"]
            if (type(seq) is not int or type(stamp) is not int or
                    not 0 < stamp <= packet["publish_begin_ns"] <= at or
                    packet["hardware_write_count"] != 0):
                raise ValueError("invalid snapshot provenance")
            if self.latest is not None and (seq <= self.latest["packet"]["shadow_sequence"] or
                                             stamp < self.latest["packet"]["stamp_ns"]):
                raise ValueError("out-of-order snapshot")
            freshness(packet, at)  # Validate the fields required for consumption.
        except (TypeError, ValueError, KeyError) as e:
            self.latest = None
            self.writer.submit(dict(stream="snapshot_error", receive_ns=at, error=str(e)))
            return
        row = dict(stream="snapshots", receive_ns=at, packet=packet)
        self.latest = row
        self.writer.submit(row)

    def _joint(self, message):
        at = time.monotonic_ns()
        if message.source != accepted_source(self.args):
            return
        self.writer.submit(dict(stream="feedback", **feedback(message, at)))

    def _tick(self):
        now = time.monotonic_ns()
        if now < self.epoch:
            return
        if now >= self.end:
            self.done = True
            return
        slot = (now - self.epoch) // PERIOD_NS
        if slot <= self.last_slot:
            return
        self.last_slot = slot
        latest = self.latest
        pkt = latest["packet"] if latest else None
        reason = freshness(pkt, now)
        self.writer.submit(dict(stream="cycles", slot=slot, planned_ns=self.epoch+slot*PERIOD_NS,
                                consume_ns=now, valid=reason is None, reason=reason,
                                receive_ns=latest["receive_ns"] if latest else None,
                                snapshot_sequence=pkt["shadow_sequence"] if pkt else None,
                                state_stamp_ns=pkt["stamp_ns"] if pkt else None,
                                imu_source_ns=pkt["imu_source_ns"] if pkt else None,
                                encoder_rx_ns=pkt["encoder_rx_ns"] if pkt else None,
                                state_age_ms=(now-pkt["stamp_ns"])*1e-6 if pkt else None))
        if not self.graph_recorded:
            self.graph_recorded = True
            self.writer.submit(dict(stream="graph", at_ns=now, endpoints=publisher_graph(self, self.args)))

    def result(self):
        return dict(measurement_start_ns=self.epoch, measurement_end_ns=self.end,
                    planned_cycles=self.args.seconds*50, completed_window=self.done,
                    end_graph=publisher_graph(self, self.args), hardware_write_count=0)


def publisher_graph(node, args):
    return {
        topic: [dict(node=e.node_namespace.rstrip("/")+"/"+e.node_name, type=e.topic_type,
                     reliability=e.qos_profile.reliability.name, depth=e.qos_profile.depth,
                     durability=e.qos_profile.durability.name)
                for e in node.get_publishers_info_by_topic(topic)]
        for topic in (args.base_topic, args.platform_topic, args.encoder_topic, args.state_topic)
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--role", choices=("estimator", "observer"), required=True)
    parser.add_argument("--source", choices=("hardware", "mock"), required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--seconds", type=int, default=60)
    parser.add_argument("--warmup", type=float, default=5)
    parser.add_argument("--calibration", type=Path, default=bootstrap_v2.DEFAULT_CALIBRATION)
    parser.add_argument("--geometry", type=Path, default=bootstrap_v2.DEFAULT_GEOMETRY)
    parser.add_argument("--base-topic", default=BASE)
    parser.add_argument("--platform-topic", default=PLATFORM)
    parser.add_argument("--encoder-topic", default=ENCODER)
    parser.add_argument("--state-topic", default=STATE)
    args = parser.parse_args()
    if args.source == "hardware" and (args.base_topic, args.platform_topic, args.encoder_topic, args.state_topic) != (BASE, PLATFORM, ENCODER, STATE):
        parser.error("hardware observation uses only the reviewed topics")
    args.out.mkdir(exist_ok=False)
    writer = AsyncJsonlWriter(args.out) if args.role=="observer" else None
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = Observer(args, writer) if writer is not None else ShadowEstimator(args)
    stop = False

    def stop_own_process(*_):
        nonlocal stop
        stop = True

    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, stop_own_process)
    try:
        while not stop and rclpy.ok() and not getattr(node, "done", False):
            rclpy.spin_once(node, timeout_sec=.05)
    finally:
        result = node.result()
        result["writer"] = writer.close() if writer is not None else None
        (args.out/"health.json").write_text(json.dumps(result, indent=2, allow_nan=False)+"\n")
        node.destroy_node()
        rclpy.shutdown()
    assert not {"serial", "pus6_motor_driver"} & {m.split(".")[0] for m in sys.modules}
    recording = result["writer"]
    return int(recording is not None and (not recording["closed"] or bool(recording["error"] or recording["dropped"])))


if __name__ == "__main__":
    raise SystemExit(main())
