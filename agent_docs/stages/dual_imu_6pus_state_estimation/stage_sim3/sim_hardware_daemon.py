"""Stage Sim-3: Real-Time Simulated Hardware Daemon (Virtual UART + 1000Hz Plant + 200Hz Dual IMU ROS2).

Replaces ONLY physical hardware (STM32/motors + H30 IMUs):
1. Creates a virtual PTY (/dev/pts/N) via VirtualUartMotorBus for unmodified UART Child.
2. Runs SixPusForceActuatedPlant at 1000 Hz driven by real binary UART commands.
3. Publishes 200 Hz sensor_msgs/Imu on /pus6/imu_base/data and /pus6/imu_platform/data
   using exact measured extrinsics (C_B_IB, l_B_m, C_P_IP, l_P_m, biases), configurable
   noise, transport delay/jitter, and optional IMU stale/freeze fault injection.
4. Logs 200 Hz ground-truth plant telemetry to <out>/sim_plant_truth.jsonl.
"""
from __future__ import annotations

import argparse
from collections import deque
import gc
import json
import os
from pathlib import Path
import signal
import sys
import threading
import time

import numpy as np
from scipy.spatial.transform import Rotation

import bootstrap_sim3
from sim_plant_physics import G_W, SixPusForceActuatedPlant, make_disturbance
from sim_uart_emulator import UartChannelConfig, VirtualUartMotorBus

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu


class SimHardwareDaemon:
    def __init__(self, args: argparse.Namespace) -> None:
        self.args = args
        self.out_dir = Path(args.out).resolve()
        self.out_dir.mkdir(parents=True, exist_ok=True)

        # Load real measured IMU extrinsics
        self.cal = json.loads(Path(args.calibration).read_text())
        self.C_B = np.asarray(self.cal["C_B_IB"], dtype=float)
        self.l_B = np.asarray(self.cal["l_B_m"], dtype=float)
        self.C_P = np.asarray(self.cal["C_P_IP"], dtype=float)
        self.l_P = np.asarray(self.cal["l_P_m"], dtype=float)
        self.bg_B = np.asarray(self.cal["biases"]["gyro_bias_B"], dtype=float)
        self.ba_B = np.asarray(self.cal["biases"]["accel_bias_B"], dtype=float)
        self.bg_P = np.asarray(self.cal["biases"]["gyro_bias_P"], dtype=float)
        self.ba_P = np.asarray(self.cal["biases"]["accel_bias_P"], dtype=float)

        init_steps = [int(x) for x in args.initial_steps.split(",")]
        hold_g = [420, -180, -350, 210, -190, -310]

        self.plant = SixPusForceActuatedPlant(
            dt=0.001,
            initial_steps=init_steps,
            hold_forces_g=hold_g,
            mass_base=args.mass_base,
            mass_platform=args.mass_platform,
            hand_stiffness=args.hand_stiffness,
            hand_damping=args.hand_damping,
            coulomb_stiction_n=args.stiction_n,
        )
        self.disturbance = make_disturbance(args.profile, seed=args.seed, scale=args.dist_scale)

        channel = UartChannelConfig(
            delay_ms=args.uart_delay_ms,
            jitter_ms=args.uart_jitter_ms,
            fragment_rx=not args.no_fragment_rx,
            drop_rate=args.uart_drop_rate,
            outage_start_s=args.uart_outage_start_s,
            outage_duration_s=args.uart_outage_duration_s,
            seed=args.seed + 17,
        )
        self.uart_bus = VirtualUartMotorBus(
            initial_steps=init_steps,
            hold_forces_g=hold_g,
            channel=channel,
        )

        self.rng = np.random.RandomState(args.seed + 7)
        self.acc_noise_std = float(args.acc_noise_std)
        self.gyro_noise_std = float(args.gyro_noise_std)
        self.imu_delay_s = float(args.imu_delay_ms) * 1e-3
        self.imu_jitter_s = float(args.imu_jitter_ms) * 1e-3

        self._state_lock = threading.Lock()
        self._latest_state = self.plant.snapshot()
        self._latest_f_ext = np.zeros(3)
        self._latest_tau_ext = np.zeros(3)
        self._dist_active = False
        self._stop = threading.Event()

        # Delay queue for IMU samples (supports realistic IMU transport latency + jitter)
        self._imu_queue: deque[tuple[float, dict]] = deque(maxlen=256)
        self._imu_pub_count = {"B": 0, "P": 0}
        self._imu_dropped_count = 0
        self._truth_lines: list[str] = []

    def _disturbance_clock(self, now_mono: float) -> float | None:
        m3 = self.uart_bus.mode3_first_entered_mono
        if m3 is None:
            return None
        elapsed = now_mono - m3
        t_start = float(self.args.dist_start_s)
        t_end = t_start + float(self.args.dist_duration_s)
        if elapsed < t_start or elapsed > t_end:
            return None
        return elapsed - t_start

    def _imu_in_outage(self, now_mono: float) -> bool:
        if self.args.imu_outage_start_s is None or self.args.imu_outage_duration_s <= 0.0:
            return False
        m3 = self.uart_bus.mode3_first_entered_mono
        if m3 is None:
            return False
        elapsed = now_mono - m3
        return self.args.imu_outage_start_s <= elapsed < (
            self.args.imu_outage_start_s + self.args.imu_outage_duration_s
        )

    def _step_physics_chunk(self, t_chunk_start: float, n_substeps: int = 5) -> tuple[dict, np.ndarray, np.ndarray, bool]:
        """Advance 1000 Hz plant physics by n_substeps (5 x 1 ms = 5 ms) synchronously without GIL contention."""
        dt = self.plant.dt
        snap = self._latest_state
        f_ext = np.zeros(3)
        tau_ext = np.zeros(3)
        dist_on = False
        for k in range(n_substeps):
            t_sub = t_chunk_start + k * dt
            modes, tgt_pos, tgt_force, paused = self.uart_bus.get_commands()
            t_dist = self._disturbance_clock(t_sub)
            if t_dist is not None:
                f_ext, tau_ext = self.disturbance(t_dist)
                dist_on = True
            else:
                f_ext, tau_ext = np.zeros(3), np.zeros(3)
                dist_on = False

            snap = self.plant.step(
                modes=modes,
                target_positions_steps=tgt_pos,
                target_forces_g=tgt_force,
                paused=paused,
                f_ext_base_W=f_ext,
                tau_ext_base_W=tau_ext,
            )
            self.uart_bus.update_plant_feedback(
                actual_positions_steps=snap["q_steps"],
                actual_forces_g=snap["actual_force_g"],
                currents_ma=snap["currents_ma"],
            )
        self._latest_state = snap
        self._latest_f_ext = f_ext
        self._latest_tau_ext = tau_ext
        self._dist_active = dist_on
        return snap, f_ext, tau_ext, dist_on

    def _build_imu_sample(self, snap: dict) -> dict:
        R_B = snap["R_B"]
        w_B_body = R_B.T @ snap["omega_B_W"]
        a_B_body_alpha = R_B.T @ snap["alpha_B_W"]
        a_IB_W = snap["a_B"] + R_B @ (
            np.cross(a_B_body_alpha, self.l_B) + np.cross(w_B_body, np.cross(w_B_body, self.l_B))
        )
        f_IB = self.C_B.T @ (R_B.T @ (a_IB_W - G_W)) + self.ba_B + self.rng.randn(3) * self.acc_noise_std
        w_IB = self.C_B.T @ w_B_body + self.bg_B + self.rng.randn(3) * self.gyro_noise_std
        q_B = Rotation.from_matrix(R_B @ self.C_B).as_quat()

        R_P = snap["R_P"]
        w_P_body = R_P.T @ snap["omega_P_W"]
        a_P_body_alpha = R_P.T @ snap["alpha_P_W"]
        a_IP_W = snap["a_P"] + R_P @ (
            np.cross(a_P_body_alpha, self.l_P) + np.cross(w_P_body, np.cross(w_P_body, self.l_P))
        )
        f_IP = self.C_P.T @ (R_P.T @ (a_IP_W - G_W)) + self.ba_P + self.rng.randn(3) * self.acc_noise_std
        w_IP = self.C_P.T @ w_P_body + self.bg_P + self.rng.randn(3) * self.gyro_noise_std
        q_P = Rotation.from_matrix(R_P @ self.C_P).as_quat()

        return {
            "B": (q_B, w_IB, f_IB),
            "P": (q_P, w_IP, f_IP),
        }

    def run(self) -> int:
        self.uart_bus.start()

        rclpy.init()
        node = Node("sim_hardware_plant_node")
        pubs = {
            "B": node.create_publisher(Imu, "/pus6/imu_base/data", qos_profile_sensor_data),
            "P": node.create_publisher(Imu, "/pus6/imu_platform/data", qos_profile_sensor_data),
        }

        def publish_pair(sample: dict) -> None:
            stamp = node.get_clock().now().to_msg()
            for key in ("B", "P"):
                q, w, a = sample[key]
                msg = Imu()
                msg.header.stamp = stamp
                msg.header.frame_id = "imu_base" if key == "B" else "imu_platform"
                msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w = map(float, q)
                msg.orientation_covariance[0] = 1e-4
                msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = map(float, w)
                msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = map(float, a)
                pubs[key].publish(msg)
                self._imu_pub_count[key] += 1

        # Signal ready file ONLY after ROS publishers and virtual PTY are live
        ready_info = {
            "pty_path": self.uart_bus.slave_path,
            "pid": os.getpid(),
            "ros_domain_id": os.environ.get("ROS_DOMAIN_ID"),
            "profile": self.args.profile,
            "initial_steps": self.plant.initial_steps,
            "hold_forces_g": self.plant.hold_forces_g,
            "rates_per_s": self.plant.rates_per_s.tolist(),
            "hardware_write_count": 0,
            "virtual_hardware": True,
        }
        ready_path = self.out_dir / "sim_hardware_ready.json"
        tmp_path = self.out_dir / "sim_hardware_ready.json.tmp"
        tmp_path.write_text(json.dumps(ready_info, indent=2) + "\n")
        tmp_path.replace(ready_path)
        print(f"SIM_HARDWARE_READY pty={self.uart_bus.slave_path} profile={self.args.profile}", flush=True)

        def _sig_handler(*_):
            self._stop.set()

        signal.signal(signal.SIGINT, _sig_handler)
        signal.signal(signal.SIGTERM, _sig_handler)

        next_imu = time.monotonic()
        imu_period = 0.005  # 200 Hz
        # Real hardware sensors have no Python GC pauses; disable cyclic GC during 200 Hz loop
        gc.collect()
        gc.disable()
        try:
            while not self._stop.is_set():
                now = time.monotonic()
                if now >= next_imu:
                    snap, f_ext, tau_ext, dist_on = self._step_physics_chunk(next_imu - imu_period, n_substeps=5)

                    sample = self._build_imu_sample(snap)
                    delay = max(0.0, self.imu_delay_s + self.rng.uniform(-self.imu_jitter_s, self.imu_jitter_s))
                    self._imu_queue.append((now + delay, sample))

                    # Log 200 Hz ground truth
                    m3 = self.uart_bus.mode3_first_entered_mono
                    modes, tgt_pos, tgt_force, _ = self.uart_bus.get_commands()
                    row = {
                        "mono_ns": time.monotonic_ns(),
                        "mode3_elapsed_s": None if m3 is None else round(now - m3, 5),
                        "dist_active": dist_on,
                        "modes": modes,
                        "q_steps": snap["q_steps"],
                        "target_force_g": tgt_force,
                        "actual_force_g": snap["actual_force_g"],
                        "currents_ma": snap["currents_ma"],
                        "p_B": [round(float(x), 6) for x in snap["p_B"]],
                        "a_B": [round(float(x), 5) for x in snap["a_B"]],
                        "p_P": [round(float(x), 6) for x in snap["p_P"]],
                        "a_P": [round(float(x), 5) for x in snap["a_P"]],
                        "rpy_B_deg": [round(float(x), 4) for x in Rotation.from_matrix(snap["R_B"]).as_euler("xyz", degrees=True)],
                        "rpy_P_deg": [round(float(x), 4) for x in Rotation.from_matrix(snap["R_P"]).as_euler("xyz", degrees=True)],
                        "f_ext": [round(float(x), 4) for x in f_ext],
                        "tau_ext": [round(float(x), 4) for x in tau_ext],
                    }
                    self._truth_lines.append(json.dumps(row, separators=(",", ":")))

                    next_imu += imu_period
                    if now - next_imu > 0.020:
                        next_imu = now

                # Flush due IMU samples
                now2 = time.monotonic()
                while self._imu_queue and self._imu_queue[0][0] <= now2:
                    _, due_sample = self._imu_queue.popleft()
                    if self._imu_in_outage(now2):
                        self._imu_dropped_count += 1
                    else:
                        publish_pair(due_sample)

                # Publisher-only node: sleep cleanly until next due event (zero busy-wait)
                next_due = next_imu
                if self._imu_queue:
                    next_due = min(next_due, self._imu_queue[0][0])
                sleep_s = next_due - time.monotonic()
                if sleep_s > 0.0005:
                    time.sleep(min(sleep_s, 0.004))
        finally:
            self._stop.set()
            gc.enable()
            self.uart_bus.close()
            with (self.out_dir / "sim_plant_truth.jsonl").open("w") as tf:
                for line in self._truth_lines:
                    tf.write(line + "\n")
            summary = {
                "profile": self.args.profile,
                "imu_published": self._imu_pub_count,
                "imu_outage_dropped": self._imu_dropped_count,
                "uart_audit": self.uart_bus.audit,
                "real_hardware_touched": False,
            }
            (self.out_dir / "sim_hardware_summary.json").write_text(json.dumps(summary, indent=2) + "\n")
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        return 0


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="Stage Sim-3 Simulated Hardware & 6PUS Plant Daemon")
    p.add_argument("--out", required=True, help="Output directory for truth logs and ready file")
    p.add_argument("--calibration", default=str(bootstrap_sim3.DEFAULT_CALIBRATION))
    p.add_argument("--profile", default="zero", help="Disturbance profile")
    p.add_argument("--dist-scale", type=float, default=1.0)
    p.add_argument("--dist-start-s", type=float, default=3.5, help="Seconds after Mode 3 entry to start disturbance")
    p.add_argument("--dist-duration-s", type=float, default=6.0, help="Duration of active disturbance")
    p.add_argument("--initial-steps", default="1000,1000,1000,1000,1000,1000")
    p.add_argument("--mass-base", type=float, default=1.2)
    p.add_argument("--mass-platform", type=float, default=1.5)
    p.add_argument("--hand-stiffness", type=float, default=500.0)
    p.add_argument("--hand-damping", type=float, default=50.0)
    p.add_argument("--stiction-n", type=float, default=0.35)
    p.add_argument("--acc-noise-std", type=float, default=0.005)
    p.add_argument("--gyro-noise-std", type=float, default=0.0008)
    p.add_argument("--imu-delay-ms", type=float, default=2.0)
    p.add_argument("--imu-jitter-ms", type=float, default=0.5)
    p.add_argument("--imu-outage-start-s", type=float, default=None)
    p.add_argument("--imu-outage-duration-s", type=float, default=0.0)
    p.add_argument("--uart-delay-ms", type=float, default=0.15)
    p.add_argument("--uart-jitter-ms", type=float, default=0.05)
    p.add_argument("--no-fragment-rx", action="store_true")
    p.add_argument("--uart-drop-rate", type=float, default=0.0)
    p.add_argument("--uart-outage-start-s", type=float, default=None)
    p.add_argument("--uart-outage-duration-s", type=float, default=0.0)
    p.add_argument("--seed", type=int, default=42)
    return p.parse_args()


if __name__ == "__main__":
    raise SystemExit(SimHardwareDaemon(parse_args()).run())
