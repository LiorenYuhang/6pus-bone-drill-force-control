"""Orchestrator for E0 real machine static collection.

Manages clean startup and shutdown of:
1. Base H30 IMU node
2. Platform H30 IMU node
3. Read-only 6PUS motor feedback node (0 register writes)
4. State estimation collector

Strictly enforces:
- Operator confirmation (--static-confirmed)
- Port availability check (fuser -s)
- Zero motor register writes (hardware_mode='read_only')
- Clean signal handling and shutdown
"""
import argparse
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import time

from .recording import new_session, save_json


DEFAULT_BASE_IMU_PORT = '/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B32028000-if00'
DEFAULT_PLAT_IMU_PORT = '/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B0B029000-if00'
DEFAULT_MOTOR_PORT = '/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0'


def check_port_idle(port: str):
    p = Path(port)
    if not p.exists():
        raise RuntimeError(f"Serial port does not exist: {port}")
    resolved = str(p.resolve())
    result = subprocess.run(['fuser', '-s', resolved], capture_output=True)
    if result.returncode != 1:
        raise RuntimeError(f"Port {port} ({resolved}) is occupied or occupancy cannot be confirmed (fuser exitcode={result.returncode})")


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--duration', type=float, default=60.0, help='Collection duration in seconds (default 60.0)')
    parser.add_argument('--static-confirmed', action='store_true', required=True,
                        help='Explicit confirmation that 6PUS robot is statically supported and stationary')
    parser.add_argument('--output-root', default=str(Path.cwd() / 'results/dual_imu_6pus_state_estimation'),
                        help='Root output directory for results')
    parser.add_argument('--base-imu-port', default=DEFAULT_BASE_IMU_PORT)
    parser.add_argument('--plat-imu-port', default=DEFAULT_PLAT_IMU_PORT)
    parser.add_argument('--motor-port', default=DEFAULT_MOTOR_PORT)
    parser.add_argument('--driver-config', default=str(Path.cwd() / 'bone_ws/src/pus6_state_estimation/config/e0_readonly_motor.yaml'))

    opts = parser.parse_args(args)
    if opts.duration <= 0:
        parser.error('Duration must be positive')

    print("=" * 70)
    print("E0 REAL MACHINE STATIC COLLECTION ORCHESTRATOR")
    print(f"Duration: {opts.duration:.1f} s")
    print(f"Base IMU Port:     {opts.base_imu_port}")
    print(f"Platform IMU Port: {opts.plat_imu_port}")
    print(f"6PUS Motor Port:   {opts.motor_port}")
    print("=" * 70)

    # 1. Pre-flight port checks
    print("[1/6] Checking serial port occupancy...")
    check_port_idle(opts.base_imu_port)
    check_port_idle(opts.plat_imu_port)
    check_port_idle(opts.motor_port)
    print("      All 3 serial ports exist and are idle.")

    # 2. Create session directory
    session_dir = new_session(opts.output_root, 'e0')
    driver_dir = session_dir / 'driver'
    driver_dir.mkdir(parents=True, exist_ok=True)
    logs_dir = session_dir / 'process_logs'
    logs_dir.mkdir(parents=True, exist_ok=True)
    print(f"[2/6] Session directory created: {session_dir}")

    procs = []
    log_files = []

    def cleanup_processes():
        print("\n[TEARDOWN] Stopping spawned background processes...")
        for name, p in reversed(procs):
            if p.poll() is None:
                print(f"           Sending SIGINT to {name} group (PGID {p.pid})...")
                try:
                    os.killpg(p.pid, signal.SIGINT)
                except ProcessLookupError:
                    pass
        for name, p in reversed(procs):
            if p.poll() is None:
                try:
                    p.wait(timeout=3.0)
                    print(f"           {name} exited cleanly.")
                except subprocess.TimeoutExpired:
                    print(f"           {name} timed out, sending SIGTERM...")
                    try:
                        os.killpg(p.pid, signal.SIGTERM)
                        p.wait(timeout=2.0)
                    except ProcessLookupError:
                        pass
        for f in log_files:
            try:
                f.close()
            except Exception:
                pass

    try:
        # 3. Spawn H30 Base IMU
        print("[3/6] Starting dual H30 IMUs and read-only motor feedback...")
        base_log = (logs_dir / 'base_imu.log').open('w')
        log_files.append(base_log)
        base_cmd = [
            'ros2', 'run', 'h30_imu', 'h30_imu_node',
            '--ros-args',
            '-r', '__ns:=/pus6/imu_base',
            '-p', f'port:={opts.base_imu_port}',
            '-p', 'baud_rate:=460800',
            '-p', 'frame_id:=pus6_base_imu_link',
            '-p', 'world_frame:=world',
            '-p', 'imu_topic:=/pus6/imu_base/data'
        ]
        p_base = subprocess.Popen(base_cmd, stdout=base_log, stderr=subprocess.STDOUT, start_new_session=True)
        procs.append(('Base_IMU', p_base))

        # Spawn H30 Platform IMU
        plat_log = (logs_dir / 'plat_imu.log').open('w')
        log_files.append(plat_log)
        plat_cmd = [
            'ros2', 'run', 'h30_imu', 'h30_imu_node',
            '--ros-args',
            '-r', '__ns:=/pus6/imu_platform',
            '-p', f'port:={opts.plat_imu_port}',
            '-p', 'baud_rate:=460800',
            '-p', 'frame_id:=pus6_platform_imu_link',
            '-p', 'world_frame:=world',
            '-p', 'imu_topic:=/pus6/imu_platform/data'
        ]
        p_plat = subprocess.Popen(plat_cmd, stdout=plat_log, stderr=subprocess.STDOUT, start_new_session=True)
        procs.append(('Platform_IMU', p_plat))

        # Spawn Read-Only Motor Feedback Node
        motor_log = (logs_dir / 'motor_driver.log').open('w')
        log_files.append(motor_log)
        motor_cmd = [
            'ros2', 'run', 'pus6_state_estimation', 'read_only_feedback',
            '--port', opts.motor_port,
            '--duration', str(opts.duration + 15.0),
            '--output-dir', str(driver_dir),
            '--static-confirmed'
        ]
        p_motor = subprocess.Popen(motor_cmd, stdout=motor_log, stderr=subprocess.STDOUT, start_new_session=True)
        procs.append(('Motor_ReadOnly_Driver', p_motor))

        print("      Waiting 2.0s for nodes and topics to stabilize...")
        time.sleep(2.0)

        # Check early crash
        for name, p in procs:
            if p.poll() is not None:
                raise RuntimeError(f"Process {name} terminated prematurely with code {p.returncode}. Check logs in {logs_dir}")

        # 4. Run Collector
        print(f"[4/6] Starting independent collector for {opts.duration:.1f}s...")
        collector_log = (logs_dir / 'collector.log').open('w')
        log_files.append(collector_log)
        collect_cmd = [
            'ros2', 'run', 'pus6_state_estimation', 'collect',
            '--ros-args',
            '-p', 'experiment:=e0',
            '-p', 'data_source:=hardware',
            '-p', f'duration_s:={opts.duration}',
            '-p', f'minimum_overlap_s:={max(0.0, opts.duration - 5.0)}',
            '-p', f'driver_configuration_path:={opts.driver_config}',
            '-p', f'session_dir:={str(session_dir)}'
        ]
        p_collect = subprocess.run(collect_cmd, stdout=collector_log, stderr=subprocess.STDOUT)
        print(f"      Collector process completed with exit code: {p_collect.returncode}")

    finally:
        cleanup_processes()

    # 5. Copy driver_report.json up to session_dir if inside driver/
    rep_sub = driver_dir / 'driver_report.json'
    rep_main = session_dir / 'driver_report.json'
    if rep_sub.exists() and not rep_main.exists():
        shutil.copy2(rep_sub, rep_main)

    # 6. Evaluation and verification
    print("\n[5/6] Verifying session outputs and safety constraints...")
    summary_file = session_dir / 'summary.json'
    if not summary_file.exists():
        print("ERROR: summary.json was not created!")
        return 1

    summary = json.loads(summary_file.read_text())
    driver_report = json.loads(rep_main.read_text()) if rep_main.exists() else {}

    motor_write_count = driver_report.get('motor_register_write_count', -1)
    close_write_count = driver_report.get('register_write_count_after_close', -1)
    rec_complete = summary.get('recording_complete', False)
    received = summary.get('received', {})
    writer_stats = summary.get('writer', {})
    dropped = writer_stats.get('dropped', {})

    print("=" * 70)
    print("COLLECTION SUMMARY & VERIFICATION")
    print(f"Session directory:              {session_dir}")
    print(f"Recording complete:             {rec_complete}")
    print(f"Overlap duration:               {summary.get('overlap_s', 0.0):.2f} s")
    print(f"Received streams:               {received}")
    print(f"Written streams:                {writer_stats.get('written', {})}")
    print(f"Dropped frames:                 {dropped}")
    print(f"Motor register write count:     {motor_write_count}")
    print(f"Register write count post-close:{close_write_count}")
    print(f"Motor bus telemetry:            {driver_report.get('bus_telemetry', {})}")
    print("=" * 70)

    if motor_write_count != 0:
        print(f"CRITICAL SAFETY VIOLATION: motor register write count was {motor_write_count} != 0!")
        return 2

    if not rec_complete:
        print("WARNING: recording_complete is False. Check summary.json issues!")
        return 3

    print("[6/6] E0 STATIC HARDWARE COLLECTION SUCCEEDED WITH STRICT 0 MOTOR WRITES!")
    return 0


if __name__ == '__main__':
    sys.exit(main())
