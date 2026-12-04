"""Bounded legacy read-only owner, with existing bus register-write counters.

Use only for an operator-confirmed static robot and an idle UART. Never co-run
with another motor owner. No Mode3 runner, mode changes, pause or recovery.
"""
import argparse
from pathlib import Path
import subprocess
import time

import rclpy
from rclpy.parameter import Parameter
from pus6_motor_driver.motor_driver_node import Pus6MotorDriverNode
from .recording import save_json


def idle_port(port):
    if not Path(port).exists():
        raise RuntimeError('serial port does not exist: '+port)
    result = subprocess.run(['fuser', '-s', str(Path(port).resolve())], capture_output=True)
    if result.returncode != 1:
        raise RuntimeError('port occupied or occupancy cannot be checked: '+port)


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', default='/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0')
    parser.add_argument('--duration', type=float, default=75.)
    parser.add_argument('--poll-rate', type=float, default=10., help='Full six-axis read-only scans/s, maximum 50')
    parser.add_argument('--output-dir', required=True)
    parser.add_argument('--static-confirmed', action='store_true')
    opts = parser.parse_args(args)
    if not opts.static_confirmed or opts.duration <= 0 or not 0 < opts.poll_rate <= 50:
        parser.error('positive duration and operator --static-confirmed required')
    directory = Path(opts.output_dir).resolve()
    directory.mkdir(parents=True, exist_ok=True)
    idle_port(opts.port)
    rclpy.init(args=[])
    node = None
    report = dict(source='HARDWARE_READ_ONLY', motor_register_write_count=0,
                  status='not_started', started_wall_time_ns=time.time_ns(),
                  permitted_commands=['0x30', '0x31'])
    try:
        # Constructor keyword values take precedence over inherited ROS CLI settings.
        # Keep the exact existing legacy polling implementation; no control changes.
        node = Pus6MotorDriverNode(hardware_mode='read_only', use_j7_servo=False,
            auto_connect=True, auto_configure=False, write_rate_hz=0.,
            poll_rate_hz=opts.poll_rate, read_mode='full_state', port=opts.port, baudrate=921600,
            timeout=.05, telemetry_publish_mode='inline',
            parameter_overrides=[Parameter('hardware_mode', value='read_only'),
                Parameter('use_j7_servo', value=False), Parameter('auto_configure', value=False),
                Parameter('write_rate_hz', value=0.), Parameter('read_mode', value='full_state'),
                Parameter('poll_rate_hz', value=float(opts.poll_rate)), Parameter('port', value=opts.port),
                Parameter('baudrate', value=921600), Parameter('timeout', value=.05),
                Parameter('telemetry_publish_mode', value='inline')])
        if not node.controller.is_connected or not node.controller.bus.read_only:
            raise RuntimeError('read-only bus connection unavailable')
        report['effective_parameters'] = {k: node.get_parameter(k).value
            for k in node.list_parameters([], 10).names}
        report['status'] = 'reading'
        save_json(directory/'driver_report.json', report)
        end = time.monotonic()+opts.duration
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.1)
        report['status'] = 'duration_elapsed'
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        report['status'] = 'interrupted'
    except Exception as exc:
        report.update(status='error', error=f'{type(exc).__name__}: {exc}')
    finally:
        if node:
            report['motor_register_write_count'] = node.controller.write_count
            report['bus_telemetry'] = node.controller.bus.get_telemetry() if node.controller.bus else None
            node.destroy_node()  # existing READ_ONLY branch closes without Pause
            report['register_write_count_after_close'] = node.controller.write_count
        report['ended_wall_time_ns'] = time.time_ns()
        save_json(directory/'driver_report.json', report)
        if rclpy.ok():
            rclpy.shutdown()
    telemetry = report.get('bus_telemetry') or {}
    tx_commands = telemetry.get('tx_cmd_counts', {})
    return 0 if (report['status'] == 'duration_elapsed' and report['motor_register_write_count'] == 0
                 and set(tx_commands) <= {'0x30', '0x31'} and telemetry.get('total_tx_count', 0) > 0) else 2
