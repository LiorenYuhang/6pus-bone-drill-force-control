"""Single, grouped multi-threaded, and independent encoder-process ROS 2 trials."""
from __future__ import annotations

from contextlib import nullcontext
import json
import math
import os
import signal
import sys
from threading import Lock, get_native_id, local
import time

import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String

from encoder_worker import EncoderWorker, record_timing

CONTEXT = local()


class TimingExecutor:
    def __init__(self, *args, **kwargs):
        self.ready_seen = {}
        super().__init__(*args, **kwargs)

    def wait_for_ready_callbacks(self, *args, **kwargs):
        work = super().wait_for_ready_callbacks(*args, **kwargs)
        _, entity, _ = work
        if entity is not None:
            self.ready_seen[id(entity)] = time.monotonic_ns()
        return work

    def _take_subscription(self, subscription):
        start = time.monotonic_ns()
        ready = self.ready_seen.pop(id(subscription), start)
        run = super()._take_subscription(subscription)
        stop = time.monotonic_ns()
        if run is None:
            return None

        async def execute():
            CONTEXT.stages = dict(executor_ready_ns=ready, take_start_ns=start, take_end_ns=stop)
            try:
                await run()
            finally:
                CONTEXT.stages = {}
        return execute


class Single(TimingExecutor, SingleThreadedExecutor):
    pass


class Multi(TimingExecutor, MultiThreadedExecutor):
    pass


def timing_metadata(info, now):
    clock_offset = time.time_ns() - now
    received = int(info["received_timestamp"])
    source = int(info["source_timestamp"])
    return dict(**getattr(CONTEXT, "stages", {}),
                rmw_received_realtime_ns=received, rmw_source_realtime_ns=source,
                ros_clock_offset_ns=clock_offset, tid=get_native_id())


def node_worker(args, contract):
    sys.path.insert(0, str(args.candidate))
    import ccsv_online_ros2_node_v2 as implementation
    impl = implementation
    from argparse import Namespace
    import yaml

    mode = os.environ["CCSV_A061_MODE"]
    if mode == "multi" and (switch_ms := os.environ.get("CCSV_A061_THREAD_SWITCH_MS")):
        sys.setswitchinterval(float(switch_ms) / 1000.0)
    trace = []
    out_dir = args.out / "node"
    out_dir.mkdir()
    defaults = Namespace(history_ms=100.0, seed=42, sim_joint_delay_ms=0.0, sim_joint_drop_rate=0.0,
                         sim_drop_imu="", sim_imu_jitter_ms=0.0, sim_gyro_bias=0.0, sim_accel_bias=0.0,
                         fault_start_s=math.inf, fault_end_s=math.inf)
    calibration = json.loads(impl.bootstrap_v2.DEFAULT_CALIBRATION.read_text())
    geometry = yaml.safe_load(impl.bootstrap_v2.DEFAULT_GEOMETRY.read_text())

    class ProfiledNode(impl.CcsvOnlineBypassNodeV2):
        def __init__(self):
            self.architecture = mode
            self.state_lock = Lock() if mode == "multi" else nullcontext()
            self.worker = None
            self.imu_group = MutuallyExclusiveCallbackGroup()
            self.joint_group = MutuallyExclusiveCallbackGroup()
            super().__init__(out_dir, calibration, geometry, defaults)
            if mode == "process":
                self.worker = EncoderWorker(self.est, geometry, defaults.history_ms / 1000.0, trace,
                                            os.environ.get("CCSV_A061_WORKER_PIN") == "1")
            else:
                self.est.geo.ingest = record_timing(trace, "geometry", self.est.geo.ingest)
                self.est._verify_interval = record_timing(trace, "interval_scoring", self.est._verify_interval)
                self.est.verifier.verify_at = record_timing(trace, "credibility", self.est.verifier.verify_at)
            self._emit_pkt = self._wrap_emit(self._emit_pkt)
            self.pub.publish = record_timing(trace, "rmw_publish", self.pub.publish)

        def create_subscription(self, msg_type, name, callback, qos, **kwargs):
            side = "B" if name == contract.IMU_TOPICS[0] else "P" if name == contract.IMU_TOPICS[1] else None
            label = "joint_callback" if side is None else "imu_callback"

            def wrapped(msg, info):
                entry, cpu = time.monotonic_ns(), time.thread_time_ns()
                meta = timing_metadata(info, entry)
                if side is None:
                    meta["cycle"] = int(msg.uart_cycle_sequence)
                else:
                    meta.update(side=side, header_ns=msg.header.stamp.sec*10**9 + msg.header.stamp.nanosec)
                with self.state_lock:
                    body = time.monotonic_ns()
                    if self.worker is not None:
                        self.worker.poll()
                    previous_event = self.est._event_ns
                    callback(msg)
                    if self.worker is not None and side is not None and previous_event < self.est._event_ns:
                        self.worker.remember("imu", self.est._event_ns)
                trace.append(dict(kind=label, start_ns=entry, end_ns=time.monotonic_ns(),
                                  lock_acquired_ns=body, thread_cpu_ns=time.thread_time_ns()-cpu, **meta))

            if mode == "multi":
                kwargs["callback_group"] = self.imu_group if side is not None else self.joint_group
            return super().create_subscription(msg_type, name, wrapped, qos, **kwargs)

        def _wrap_emit(self, emit):
            def publish(pkt):
                begin, cpu = time.monotonic_ns(), time.thread_time_ns()
                try:
                    return emit(pkt)
                finally:
                    trace.append(dict(kind="serialize_log_publish", start_ns=begin, end_ns=time.monotonic_ns(),
                                      thread_cpu_ns=time.thread_time_ns()-cpu,
                                      sequence=pkt["sequence"], stamp_ns=pkt["stamp_ns"]))
            return publish

        def _on_watchdog(self):
            entry, cpu = time.monotonic_ns(), time.thread_time_ns()
            with self.state_lock:
                body = time.monotonic_ns()
                if self.worker is not None:
                    self.worker.poll()
                previous = self.est._event_ns
                super()._on_watchdog()
                if self.worker is not None and previous < self.est._event_ns:
                    self.worker.remember("timer", self.est._event_ns)
            trace.append(dict(kind="timer_callback", start_ns=entry, end_ns=time.monotonic_ns(),
                              lock_acquired_ns=body, thread_cpu_ns=time.thread_time_ns()-cpu))

        def _ingest_joint(self, ev):
            if self.worker is None:
                super()._ingest_joint(ev)
            else:
                self.worker.enqueue(ev)

    remaps = [part for source, stem in (
        *zip(contract.IMU_TOPICS, ("base", "platform")), (contract.JOINT, "joint"), (contract.OUTPUT[1], "state"))
              for part in ("-r", f"{source}:={contract.topic(args.token, stem)}")]
    rclpy.init(args=["--ros-args", *remaps], signal_handler_options=SignalHandlerOptions.NO)
    node = ProfiledNode()
    executor = Multi(num_threads=2) if mode == "multi" else Single()
    executor.add_node(node)
    stop = False

    def request_stop(*_):
        nonlocal stop
        stop = True

    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, request_stop)
    try:
        while not stop and rclpy.ok():
            executor.spin_once(timeout_sec=0.01)
    finally:
        executor.shutdown(timeout_sec=3.0)
        health = node.build_health(node.writer.close())
        if node.worker is not None:
            w = node.worker
            w.close()
            health["encoder_worker"] = dict(pid=w.process.pid, work_stats=w.worker_stats,
                                           committed=w.apply_count, replaced_pending=w.replaced,
                                           rejected_too_late=w.too_late, cpu_ns=w.worker_cpu_ns, bounded_pending=1)
        assert not ({"serial", "pus6_motor_driver"} & {m.split(".")[0] for m in sys.modules})
        (out_dir / "ccsv_online_health.json").write_text(json.dumps(health, indent=2, allow_nan=False) + "\n")
        contract.dump_rows(args.out / "callbacks.jsonl", trace)
        node.destroy_node()
        rclpy.shutdown()
    return 0


def sink_worker(args, contract):
    rows = []
    rclpy.init(args=[])
    node = rclpy.create_node(f"ccsv_a061_sink_{args.token}")

    def receive(msg, info):
        now = time.monotonic_ns()
        meta = timing_metadata(info, now)
        try:
            pkt = json.loads(msg.data)
            for field in ("sequence", "stamp_ns", "anchor_ns", "hardware_write_count"):
                if type(pkt[field]) is not int:
                    raise ValueError(f"invalid {field}")
            for field, size in (("p_BP_m", 3), ("quat_BP_xyzw", 4), ("q_pred_m", 6)):
                if len(pkt[field]) != size or not all(math.isfinite(x) for x in pkt[field]):
                    raise ValueError(f"invalid {field}")
            rows.append(dict(pkt, **meta, receive_ns=now, hardware_writes=pkt["hardware_write_count"],
                             sink_callback_ns=time.monotonic_ns()-now))
        except (ValueError, TypeError, KeyError) as exc:
            rows.append(dict(**meta, receive_ns=now, error=str(exc)))

    node.create_subscription(String, contract.topic(args.token, "state"), receive, qos_profile_sensor_data)
    executor = Single()
    try:
        rclpy.spin(node, executor=executor)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        contract.dump_rows(args.out/"received.jsonl", rows)
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0
