"""One existing Stage-5-style Force owner for a bounded Classical A or B trial."""

from argparse import ArgumentParser
from dataclasses import asdict, replace
import json
import os
from pathlib import Path
import signal
import subprocess
import time
import yaml

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.signals import SignalHandlerOptions
from rosidl_runtime_py.convert import message_to_ordereddict
from std_srvs.srv import SetBool
from pus6_msgs.msg import TimedJointFeedback
from pus6_force_control.force_pipeline import raw_steps_to_slider_m
from pus6_force_control.joint_position_force_pid import JointPositionForcePID
from pus6_force_control.stage5_experiment import Mode3OnlyTrace
from pus6_motor_driver.force_units import g_to_n, n_to_g, quantize_force_g_with_n_limits
from pus6_motor_driver.j14_feedback_bridge import populate_force_feedback
from pus6_motor_driver.j14_process_uart import ServoCore
from pus6_motor_driver.motor import Motor
from pus6_state_estimation.recording import AsyncJsonlWriter, event, save_json
from controller import AttitudeFeedbackNode
from feedback import ROOT, bootstrap_v2

PROFILE = ROOT / "bone_ws/src/pus6_force_control/config/active_stabilization_joint_force_v2.yaml"
PORT = "/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0"
MODES = {"A": "pid", "B": "pid_dual_gyro"}
ACTIVE_SOURCE = {"A": "pid", "B": "dual_gyro"}
PERIOD_NS = 20_000_000


class OwnedNode(AttitudeFeedbackNode):
    """The actuator command stays inside the process that owns ServoCore."""

    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        self.destroy_subscription(self.feedback_sub)
        self.destroy_service(self.enable_service)
        self.destroy_service(self.reset_service)

    def create_publisher(self, msg_type, topic, *args, **kwargs):
        if topic == "/pus6/command_axial_forces":
            topic = "/pus6/classical_ab/requested_axial_forces"
        return super().create_publisher(msg_type, topic, *args, **kwargs)

    def _imu(self, msg, history):
        now = self.clock()
        side = "base_imu" if history is self.base_imu else "platform_imu"
        record = getattr(self, "record", None)
        if record is not None:
            record.submit(event(side, message_to_ordereddict(msg), record.accepted[side],
                                now, time.time_ns(), self.get_clock().now().nanoseconds))
        super()._imu(msg, history)


def controller_parameters(mode, physical):
    # Only ownership/transport flags and the experimental input selector
    # override the common Classical YAML.
    return [Parameter(k, value=v) for k, v in dict(
        attitude_feedback=MODES[mode], dry_run=not physical,
        hardware_write_enabled=physical, is_hardware_qualified=physical,
        auto_enable=False, fault_stop_policy="external_position_reanchor",
    ).items()]


def software_version():
    def _git(*args):
        try:
            return subprocess.check_output(["git", "-C", str(ROOT), *args], text=True, stderr=subprocess.DEVNULL).strip()
        except Exception:
            return None

    status = _git("status", "--porcelain")
    return dict(
        git_commit=_git("rev-parse", "HEAD"),
        git_branch=_git("rev-parse", "--abbrev-ref", "HEAD"),
        git_dirty=None if status is None else bool(status),
    )


def dual_gyro_config():
    return dict(
        calibration_path=str(bootstrap_v2.DEFAULT_CALIBRATION),
        geometry_path=str(bootstrap_v2.DEFAULT_GEOMETRY),
        calibration=json.loads(bootstrap_v2.DEFAULT_CALIBRATION.read_text()),
        geometry=yaml.safe_load(bootstrap_v2.DEFAULT_GEOMETRY.read_text()),
    )


def owner_configuration(node, path, physical):
    drive, comp = node.drive.limits, node.pipeline.compensation
    return dict(output_dir=str(path), epoch=time.monotonic_ns(), port=PORT, baudrate=921600,
                hardware_mode="active" if physical else "mock", control_mode="force",
                maintenance_only=True, force_fault_recovery="position_reanchor",
                dry_run=False, hardware_write_enabled=physical, is_hardware_qualified=physical,
                target_timeout_sec=.2, force_mode_check_period_s=1., max_current_ma=node.max_current_ma,
                direction=comp.direction, newtons_per_g=comp.newtons_per_g,
                min_force_n=drive.min_force_n, max_force_n=drive.max_force_n,
                allow_negative_forces=drive.allow_negative_forces)


def stroke_bounds(core, node):
    geom = node.kinematics.geometry_config
    with core.writer.uart_lock:
        device = [(Motor(core.bus, i).read_register(0x24).values[0],
                   Motor(core.bus, i).read_register(0x23).values[0]) for i in range(1, 7)]
    lower = [max(a,geom.normal_motion_min_steps,geom.absolute_raw_min_steps) for a, _ in device]
    upper = [min(b,geom.normal_motion_max_steps,geom.absolute_raw_max_steps,geom.software_command_max_steps)
             for _, b in device]
    if any(lo >= hi for lo, hi in zip(lower, upper)):
        raise RuntimeError("Device/software stroke intersection is empty")
    config = node.joint_pid.config
    lo_m = raw_steps_to_slider_m(lower, geom)
    hi_m = raw_steps_to_slider_m(upper, geom)
    cfg = replace(config, joint_min_position_m=tuple(max(a,b) for a,b in zip(config.joint_min_position_m,lo_m)),
                  joint_max_position_m=tuple(min(a,b) for a,b in zip(config.joint_max_position_m,hi_m)))
    if any(lo>=hi for lo,hi in zip(cfg.joint_min_position_m,cfg.joint_max_position_m)):
        raise RuntimeError("Effective joint PID stroke intersection is empty")
    node.joint_pid = JointPositionForcePID(cfg, clock=node.clock)
    return list(zip(lower,upper)), device


def six_axis_status(core, bounds, current_limit):
    for i, (lo, hi) in enumerate(bounds):
        if not lo <= core.positions[i] <= hi:
            raise RuntimeError(f"Axis {i+1} outside effective stroke")
        if abs(core.currents[i]) > current_limit or core.faults[i]:
            raise RuntimeError(f"Axis {i+1} current/fault status outside existing limits")



def force_cycle(core, sequence):
    """Stage 5's post-PID execution; the original controller owns force slew."""
    now = time.monotonic_ns()
    config = core.config
    direction, scales = config["direction"], config["newtons_per_g"]
    cmd = core.command
    if cmd.command_ns == 0 and now-core.force_entry_ns > cmd.timeout_ns:
        raise RuntimeError("force_target_timeout: PID did not produce its first command")
    hold = g_to_n(core.last_command_force_g, direction, scales)
    warning = core.feedback.is_feedback_stale_warning(now)
    dispatched = cmd.command_ns > 0 and not warning and not cmd.consumed
    target = cmd.candidate_force(hold, warning, now)
    if not config["allow_negative_forces"] and any(n < 0 for n in target):
        raise RuntimeError("Negative force requested")
    target_g = quantize_force_g_with_n_limits(n_to_g(target, direction, scales),
        config["min_force_n"], config["max_force_n"], direction, scales)
    core.check_hardware_write_permission()
    audit = core.writer.send_force_cycle(target_g,cycle_id=sequence,target_timestamp_ns=now)
    feedback = core.feedback.ingest_cycle_feedback(audit.feedbacks,servo_cycle_id=sequence,
        servo_cycle_timestamp_ns=audit.cycle_start_ns,per_axis_rx_done_ns=audit.feedback_rx_done_ns)
    core.update(feedback)
    core.last_command_force_g = list(target_g)
    if core.feedback.stopped or core.writer.stopped or not all(core.force_valid):
        raise RuntimeError("Transport stopped or incomplete valid force feedback")
    return dict(type="feedback", cycle_seq=sequence, command_seq=cmd.seq,
        command_publish_ns=cmd.command_ns, cycle_start_ns=audit.cycle_start_ns,
        cycle_end_ns=time.monotonic_ns(), positions=list(core.positions), currents=list(core.currents),
        faults=list(core.faults), rx_ns=list(core.rx_ns), dispatched_forces_g=list(target_g),
        control_mode=3, dry_run=False, feedback_complete=len(audit.feedbacks)==6,
        command_dispatched=dispatched, feedback_warning_hold=warning,
        tx_start_ns=[r.tx_start_ns for r in audit.tx_records], tx_end_ns=[r.tx_end_ns for r in audit.tx_records],
        **core.force_feedback_fields())

def feed_accepted_feedback(node, packet):
    msg = TimedJointFeedback()
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.uart_cycle_sequence = packet["cycle_seq"]
    msg.snapshot_start_monotonic_ns = packet["cycle_start_ns"]
    msg.snapshot_end_monotonic_ns = packet["cycle_end_ns"]
    msg.per_axis_rx_done_monotonic_ns = packet["rx_ns"]
    msg.raw_steps = packet["positions"]
    msg.positions_meters = raw_steps_to_slider_m(msg.raw_steps, node.kinematics.geometry_config).tolist()
    msg.currents_ma, msg.fault_codes = packet["currents"], packet["faults"]
    populate_force_feedback(msg, packet)
    node._handle_timed_feedback(msg)
    return msg


def run(node, profile, output, *, mode, seconds, physical, operator_stop, spin,
        stimulus, core_factory=ServoCore, wait_until=None):
    output.mkdir(parents=True, exist_ok=False)
    recorder = AsyncJsonlWriter(output)
    node.record = recorder
    node.timer.cancel()
    owner_path = output / "owner"
    report = dict(mode=mode, stimulus=stimulus, requested_seconds=seconds,
                  source="REAL_HARDWARE" if physical else "MOCK", outcome="starting",
                  physical_stop_confirmed=False, hardware_write_count=0)
    core = trace = None
    error = None
    try:
        if physical:
            deadline = time.monotonic() + 5.
            while time.monotonic() < deadline and not operator_stop():
                spin()
                if all(0<node.clock()-h.latest_complete_ns<node.imu_timeout_ns
                       for h in (node.base_imu,node.platform_imu)):
                    break
                if node.fault_latched:
                    raise RuntimeError(node.fault_reason)
                time.sleep(.005)
            else:
                raise RuntimeError("No fresh dual IMU input or stopped before entry")
        if operator_stop():
            raise RuntimeError("Operator stopped before entry")
        owner_cfg = owner_configuration(node, owner_path, physical)
        core = core_factory(owner_cfg)
        if core.serial is not None:
            trace = Mode3OnlyTrace(core.serial, owner_path)
            core.serial = core.bus.serial = trace
        core.initialize()  # existing maintenance startup is read-only
        bounds, device = stroke_bounds(core, node)
        six_axis_status(core, bounds, node.max_current_ma)
        handover = core.prepare_force_handover()
        report.update(initial_steps=list(core.positions), device_stroke_steps=device,
                      effective_stroke_steps=bounds, initial_handover=handover)
        save_json(output/"configuration.json", dict(
            profile=profile,
            software=software_version(),
            experiment=dict(
                mode=mode,
                attitude_feedback_mode=MODES[mode],
                stimulus=stimulus,
                requested_seconds=seconds,
                physical=physical,
                ros_domain_id=os.environ.get("ROS_DOMAIN_ID"),
                rate_hz=1.0 / node.period_s,
                fixed_lag_delay_ms=node.fixed_lag_delay_ns / 1e6,
                imu_timeout_s=node.imu_timeout_ns / 1e9,
                max_current_ma=node.max_current_ma,
            ),
            owner=owner_cfg,
            yaml_profile=Path(profile).read_text(),
            attitude=asdict(node.stabilizer.config),
            joint=asdict(node.joint_pid.config),
            dual_gyro=dual_gyro_config(),
        ))
        for i, row in enumerate(handover["axes"]):
            lo, hi = bounds[i]
            if not lo <= row["position_steps"] <= hi:
                raise RuntimeError(f"Axis {i+1} handover position outside effective stroke")
        if operator_stop():
            raise RuntimeError("Operator stopped before Mode 3")
        def verify_entry_axis(mid, status):
            lo, hi = bounds[mid-1]
            if not lo <= status.current_position <= hi or abs(status.current_mA) > node.max_current_ma:
                raise RuntimeError(f"Axis {mid} Mode 3 acknowledgement violates the stroke/current limit")

        core.enter_force_mode_with_handover(handover["holding_forces_g"],
            static_baseline_g=handover["baseline_g"], handover_tolerance_g=0.,
            axis_status_verifier=verify_entry_axis)
        request = SetBool.Request()
        request.data = True
        enabled = node._enable(request, SetBool.Response())
        if not enabled.success:
            raise RuntimeError(enabled.message)
        spin()  # drain any IMU messages queued during UART initialization
        due = time.monotonic_ns()
        active_begin = None
        pending = None
        last_mode_check = time.monotonic_ns()
        sequence = 0
        while not operator_stop():
            if active_begin is not None and time.monotonic_ns()-active_begin >= seconds*1e9:
                break
            # Each cycle uses the canonical six-axis force writer/acknowledgement,
            # force mode checks, stale-target detection and terminal handover.
            packet = force_cycle(core, sequence)
            sequence += 1
            recorder.submit(dict(stream="owner_cycles", packet=packet, accepted_pid=pending))
            if packet["type"] != "feedback" or not packet["feedback_complete"]:
                raise RuntimeError(packet.get("communication_fault") or "Incomplete owner feedback")
            if pending is not None and packet["command_seq"] != pending["command_seq"]:
                raise RuntimeError("Owner command sequence does not match the offered six-axis PID command")
            if active_begin is None and pending is not None and packet["command_dispatched"]:
                info = pending["diagnostics"].get("attitude_feedback", {})
                if info.get("used") == ACTIVE_SOURCE[mode]:
                    active_begin = packet["cycle_start_ns"]
                    report["active_start_ns"] = active_begin
                    print(f"EXPERIMENT_{mode}_ACTIVE {stimulus} {seconds:g}s", flush=True)
            six_axis_status(core, bounds, node.max_current_ma)
            spin()
            msg = feed_accepted_feedback(node, packet)
            recorder.submit(dict(stream="joint_feedback", raw=message_to_ordereddict(msg)))
            last_time = node.last_control_cycle_ns
            node._control_cycle()
            if node.fault_latched:
                raise RuntimeError(node.fault_reason)
            if node.last_control_cycle_ns != last_time:
                now = time.monotonic_ns()
                pending = dict(command_seq=packet["cycle_seq"], publish_ns=node.last_control_cycle_ns,
                    controller_feedback_seq=node.last_processed_cycle_seq, requested_force_n=list(map(float,node.last_axial_command_n)),
                    diagnostics=dict(node.stabilization_diagnostics),
                    actuator_limited=node.last_cycle_result.actuator_limited,
                    sync_measurement_ns=node.last_sync_stamp_ns,
                    commanded_wrench_n_nm=node.last_cycle_result.commanded_wrench.tolist(),
                    applied_wrench_n_nm=node.last_cycle_result.applied_wrench.tolist())
                current = pending["diagnostics"].get("attitude_feedback", {})
                if current.get("fallback") and not report.get("fallback"):
                    report["fallback"] = current["fallback"]
                    recorder.submit(dict(stream="events", ns=now, event="attitude_fallback",
                                         reason=current["fallback"], command_seq=pending["command_seq"]))
                if node.imu_target_suspended and not report.get("suspension"):
                    report["suspension"] = node.imu_suspension_reason
                    recorder.submit(dict(stream="events", ns=now, event="attitude_suspended",
                                         reason=node.imu_suspension_reason, command_seq=pending["command_seq"]))
                core.command.ingest([dict(type="state", mode="force", allowed=True,
                    epoch=owner_cfg["epoch"], lease_ns=now, command=dict(
                        seq=pending["command_seq"], publish_ns=pending["publish_ns"],
                        forces_n=pending["requested_force_n"]))], now, core.positions)
                recorder.submit(dict(stream="pid_cycles", **pending))
            if recorder.error:
                raise RuntimeError(f"Recorder failed: {recorder.error}")
            if time.monotonic_ns()-last_mode_check >= owner_cfg["force_mode_check_period_s"]*1e9:
                with core.writer.uart_lock:
                    modes = [Motor(core.bus,i).read_register(0x25).values[0] for i in range(1,7)]
                last_mode_check = time.monotonic_ns()
                recorder.submit(dict(stream="events", ns=last_mode_check, event="mode_readback", modes=modes))
                if modes != [3]*6:
                    raise RuntimeError(f"Lost Mode 3: {modes}")
            due = max(due + PERIOD_NS, time.monotonic_ns())
            if wait_until is None:
                time.sleep(max(0.,(due-time.monotonic_ns())*1e-9))
            else:
                wait_until(due)
        report["outcome"] = "operator_stopped" if operator_stop() else "completed"
        report["stop_request_ns"] = time.monotonic_ns()
        print("STOP_DISTURBANCE", flush=True)
    except BaseException as exc:
        error = exc
        report.update(outcome="fault", error=f"{type(exc).__name__}: {exc}")
        recorder.submit(dict(stream="events", ns=time.monotonic_ns(), event="fault", error=report["error"]))
        print("STOP_DISTURBANCE", flush=True)
    finally:
        try:
            if core is not None:
                try:
                    terminal = core.finish_force_control("classical_ab_exit", fault=error is not None)
                    report["terminal"] = terminal
                    report["physical_stop_confirmed"] = bool(physical and terminal and terminal["hardware_stop_confirmed"])
                    if terminal and not terminal["position_hold_confirmed"]:
                        report["outcome"] = "exit_unconfirmed"
                finally:
                    core.close("normal_exit" if error is None else "classical_ab_fault")
        except Exception as exc:
            report.update(outcome="exit_unconfirmed", exit_error=str(exc))
        finally:
            report["hardware_write_count"] = len(trace.write_commands) if physical and trace else 0
            report["recorder"] = recorder.close()
            save_json(output/"experiment.json", report)
    return report


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=MODES, required=True)
    parser.add_argument("--axis", choices=("roll","pitch","yaw","combined"), required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--duration", type=float, required=True)
    parser.add_argument("--execute", action="store_true")
    parser.add_argument("--hardware-qualified", action="store_true")
    args = parser.parse_args()
    if not args.execute or not args.hardware_qualified or not 0 < args.duration <= 120:
        parser.error("Active execution requires --execute --hardware-qualified and a bounded duration (0,120] s")
    profile = str(PROFILE)
    rclpy.init(args=["--ros-args","--params-file",profile], signal_handler_options=SignalHandlerOptions.NO)
    stopped = False

    def stop(*_):
        nonlocal stopped
        stopped = True

    for sig in (signal.SIGINT,signal.SIGTERM):
        signal.signal(sig,stop)
    node = None
    executor = SingleThreadedExecutor()
    try:
        node = OwnedNode(parameter_overrides=controller_parameters(args.mode,True))
        executor.add_node(node)

        def spin():
            for _ in range(64):
                executor.spin_once(timeout_sec=0.)

        def wait_until(due_ns):
            while not stopped:
                remaining = (due_ns - time.monotonic_ns()) * 1e-9
                if remaining <= 0.:
                    break
                executor.spin_once(timeout_sec=min(0.002, remaining))

        report = run(node, profile, args.out, mode=args.mode, seconds=args.duration,
                     physical=True, operator_stop=lambda:stopped, spin=spin,
                     stimulus=args.axis, wait_until=wait_until)
        print(json.dumps({k:report[k] for k in ("outcome","hardware_write_count","physical_stop_confirmed")}),flush=True)
        return 0 if report["outcome"]=="completed" and report["physical_stop_confirmed"] else 2
    finally:
        executor.shutdown()
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
