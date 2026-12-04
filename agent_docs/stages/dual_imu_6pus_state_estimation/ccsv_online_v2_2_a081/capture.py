"""Extend the A08 observer with passive raw IMU recording."""
import json
import math
from pathlib import Path
import signal
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "ccsv_online_v2_2_a08"))
from shadow import (AsyncJsonlWriter, Imu, Observer, SignalHandlerOptions, header_ns,
                    qos_profile_sensor_data, rclpy)


def vector(value):
    return [float(v) if math.isfinite(v) else None for v in (value.x, value.y, value.z)]


class RawObserver(Observer):
    def __init__(self, args, writer):
        super().__init__(args, writer)
        self.create_subscription(Imu, args.base_topic,
                                 lambda msg: self.raw_imu("base", msg), qos_profile_sensor_data)
        self.create_subscription(Imu, args.platform_topic,
                                 lambda msg: self.raw_imu("platform", msg), qos_profile_sensor_data)

    def raw_imu(self, side, msg):
        at = time.monotonic_ns()
        self.writer.submit(dict(
            stream=f"imu_{side}", receive_ns=at, header_ns=header_ns(msg),
            frame_id=msg.header.frame_id, gyro_rad_s=vector(msg.angular_velocity),
            accel_m_s2=vector(msg.linear_acceleration),
            gyro_available=bool(msg.angular_velocity_covariance[0] != -1.0),
            accel_available=bool(msg.linear_acceleration_covariance[0] != -1.0)))


def record(args):
    writer = AsyncJsonlWriter(args.out)
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = RawObserver(args, writer)

    def stop(*_):
        node.done = True

    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, stop)
    try:
        while not node.done:
            rclpy.spin_once(node, timeout_sec=.05)
    finally:
        result = node.result()
        # Observer.done also controls the loop. Derive window completion from
        # the steady clock so an early interrupt cannot mark the run complete.
        result["completed_window"] = node.clock_steady.now().nanoseconds >= node.end
        result["writer"] = writer.close()
        (args.out / "health.json").write_text(json.dumps(result, indent=2) + "\n")
        node.destroy_node()
        rclpy.shutdown()
    assert not {"serial", "pus6_motor_driver"} & {m.split(".")[0] for m in sys.modules}
    health = result["writer"]
    return int(not result["completed_window"] or not health["closed"] or
               bool(health["dropped"] or health["error"]))


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--seconds", type=int, required=True)
    parser.add_argument("--warmup", type=float, required=True)
    parser.add_argument("--source", choices=("hardware", "mock"), required=True)
    for name in ("base", "platform", "encoder", "state"):
        parser.add_argument(f"--{name}-topic", required=True)
    args = parser.parse_args()
    args.out.mkdir(exist_ok=False)
    raise SystemExit(record(args))
