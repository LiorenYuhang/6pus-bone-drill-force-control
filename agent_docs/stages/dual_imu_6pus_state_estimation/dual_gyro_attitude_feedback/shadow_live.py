"""Read-only hardware comparison, with no controller or actuator publishers."""

from argparse import ArgumentParser
from collections import deque
import json
import resource
from pathlib import Path
import threading
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from scipy.spatial.transform import Rotation
from pus6_force_control.active_stabilization import ImuHistory, StabilizationConfig
from pus6_motor_driver.j14_process_uart import ReadOnlyDiagnosticSession
from controller import feed_imu, make_estimator
from feedback import FeedbackPID

B, P = "/pus6/imu_base/data", "/pus6/imu_platform/data"


def read_axes(bus, addr):
    rows = [bus.read_register(axis, addr) for axis in range(1, 7)]
    if not all(r["success"] for r in rows):
        raise RuntimeError(f"read register 0x{addr:02x}: " +
                           "; ".join(f"ID{r['motor_id']}: {r['error']}" for r in rows if not r["success"]))
    return [r["raw_value_u16"] for r in rows], [r["rx_monotonic_ns"] for r in rows]


def sample_encoder(port, stopped, queue, status):
    seq = 0
    try:
        with ReadOnlyDiagnosticSession(port=port, timeout=.02, retries=0, allowed_registers={0x25, 0x2A, 0x2F}) as bus:
            modes, _ = read_axes(bus, 0x25)
            status["initial_modes"] = modes
            if any(modes):
                raise RuntimeError("All axes must be in Mode 0 for the passive diagnostic")
            faults, fault_rx = read_axes(bus, 0x2F)
            start = time.monotonic()
            while not stopped.is_set():
                axis = seq % 6
                fault = bus.read_register(axis + 1, 0x2F)
                if not fault["success"]:
                    raise RuntimeError(f"ID{axis + 1} fault read failed: {fault['error']}")
                faults[axis] = fault["raw_value_u16"]
                fault_rx[axis] = fault["rx_monotonic_ns"]
                steps, rx = read_axes(bus, 0x2A)
                status["scans"] = seq + 1
                if any(faults):
                    raise RuntimeError(f"motor faults {faults}")
                if max(rx) - min(fault_rx) > 150_000_000:
                    raise RuntimeError("Read-only fault-status scan is stale")
                queue.append((seq, steps, rx, faults.copy()))
                seq += 1
                start = max(time.monotonic(), start + .020)
                stopped.wait(max(0., start - time.monotonic()))
            status["final_modes"], _ = read_axes(bus, 0x25)
    except (OSError, RuntimeError) as e:
        status["encoder_error"] = str(e)


class Comparison(Node):
    def __init__(self, latest, log):
        super().__init__("dual_gyro_attitude_read_only")
        self.latest = latest
        self.log = log
        self.est = make_estimator()
        self.pid = FeedbackPID(StabilizationConfig(), clock=time.monotonic_ns, estimator=self.est, mode="shadow")
        self.history = {s: ImuHistory() for s in ("B", "P")}
        self.subs = [self.create_subscription(Imu, topic, lambda msg, s=s: self.imu(s, msg), qos_profile_sensor_data)
                     for s, topic in (("B", B), ("P", P))]
        self.encoder_timer = self.create_timer(.002, self.encoder)
        self.timer = self.create_timer(.020, self.compare)

    def imu(self, side, msg):
        now = time.monotonic_ns()
        q, g, a = msg.orientation, msg.angular_velocity, msg.linear_acceleration
        quat = [q.x,q.y,q.z,q.w] if msg.orientation_covariance[0] >= 0 else None
        gyro = [g.x,g.y,g.z] if msg.angular_velocity_covariance[0] >= 0 else None
        accel = [a.x,a.y,a.z] if msg.linear_acceleration_covariance[0] >= 0 else None
        try:
            self.history[side].push(now, quat, gyro)
        except ValueError:
            self.est.invalidate_imu(side,"invalid_native_imu")
            return
        feed_imu(self.est, msg, side, now, self.get_clock().now().nanoseconds)
        self.write(dict(stream="imu", side=side, rx_ns=now, header_ns=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec,
                        quaternion=quat, gyro=gyro, accel=accel))

    def write(self, row):
        self.log.write(json.dumps(row, allow_nan=False, separators=(",", ":")) + "\n")

    def encoder(self):
        if not self.latest:
            return
        seq, steps, rx, faults = self.latest.pop()
        now = time.monotonic_ns()
        self.est.joint(now, seq, steps, rx, faults)
        self.write(dict(stream="encoder", ns=now, seq=seq, steps=steps, rx_ns=rx, faults=faults,
                        compute_ns=time.monotonic_ns()-now))

    def compare(self):
        now = time.monotonic_ns()
        anchor = self.est.anchor
        row = dict(stream="comparison", ns=now, hardware_write_count=0, valid=False)
        if anchor is None:
            row["reason"] = self.est.reason
        else:
            query = int(max(self.est.last_rx)) - 30_000_000
            try:
                bq,bg = self.history["B"].query(query, 100_000_000)
                pq,pg = self.history["P"].query(query, 100_000_000)
                pose = np.r_[anchor["p"],Rotation.from_matrix(anchor["R"]).as_euler("xyz")]
                if self.pid.reference is None:
                    self.pid.capture(pose,bq,pq,query)
                if query > self.pid.last_sample_ns:
                    target, info = self.pid.target_pose(pose,bq,pq,bg,pg,sample_ns=query)
                    row.update(info, valid=info["attitude_feedback"]["estimate"]["valid"],
                               target_relative_pose=target.tolist(), measurement_ns=query)
                else:
                    row["reason"] = "no_new_encoder_query"
            except ValueError as e:
                row["reason"] = str(e)
        row["compute_ns"] = time.monotonic_ns() - now
        self.write(row)


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--seconds", type=float, default=25.0)
    parser.add_argument("--port", required=True)
    args = parser.parse_args()
    if not 2 <= args.seconds <= 120:
        parser.error("choose 2–120 seconds")
    args.out.mkdir(parents=True, exist_ok=False)
    status = {"hardware_write_count": 0, "encoder_transport": "register read 0x31 only"}
    stop, queue = threading.Event(), deque(maxlen=1)
    rclpy.init(args=[])
    cpu0, wall0 = time.process_time(), time.monotonic()
    with (args.out / "comparison.jsonl").open("x") as log:
        node = Comparison(queue, log)
        thread = threading.Thread(target=sample_encoder, args=(args.port,stop,queue,status))
        thread.start()
        try:
            while time.monotonic()-wall0 < args.seconds and "encoder_error" not in status:
                rclpy.spin_once(node, timeout_sec=.05)
        except KeyboardInterrupt:
            pass
        finally:
            stop.set()
            thread.join()
            node.destroy_node()
            rclpy.try_shutdown()
    status.update(cpu_seconds=time.process_time()-cpu0, wall_seconds=time.monotonic()-wall0,
                  max_rss_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss)
    (args.out / "status.json").write_text(json.dumps(status,indent=2) + "\n")
    print(json.dumps(status,ensure_ascii=False))
    return 2 if "encoder_error" in status else 0


if __name__ == "__main__":
    raise SystemExit(main())
