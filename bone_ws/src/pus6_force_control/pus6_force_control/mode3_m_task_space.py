"""M-estimator + 6-DoF pose & velocity-damping Force control on the J14 3-process chain.

Reuses:
- M estimator (QualifiedMotion / QualifiedGeometry) from shadow_refinement_20261204
- 6-DoF TaskReference + project_to_stroke from task_space_force_study_20261204
- Retained DualImuPlan, PositionLadrcAttitude, Mode 3 Child/Bridge, JointPositionForcePID,
  and 50 N/axis force limits without modifying the original Force chain.
"""
import argparse
from dataclasses import asdict
from datetime import datetime
from functools import partial
import json
from pathlib import Path
import sys
from threading import Lock
import time

import numpy as np
from scipy.spatial.transform import Rotation
import yaml

from .dual_imu_attitude import AXES, load_attitude_parameters
from .force_pipeline import raw_steps_to_slider_m
from .mode3_dual_imu import (
    DualImuMotionConfig,
    DualImuPlan,
    RosDualImuSource,
    SyntheticImuSource,
)
from .mode3_process_runtime import run as run_three_process
from .process_recording import AsyncRecords
from .z_position_motion import slider_to_steps

STAGES_REL = Path('agent_docs/stages/dual_imu_6pus_state_estimation')
DEFAULT_REPO_ROOT = Path('/home/lyapunov/6pus_bone_drill_force_control_state_estimation')
STAGE_NAMES = (
    'task_space_force_study_20261204',
    'shadow_refinement_20261204',
    'velocity_constraint_study_20261204',
    'closure_error_study_20261204',
    'dual_gyro_v5_1',
    'dual_gyro_v5',
    'dual_gyro_v4',
    'dual_gyro_attitude_feedback',
    'ccsv_online_v2_1_a072',
)


def discover_repo_root(repo_root=None):
    if repo_root is not None:
        root = Path(repo_root).resolve()
        if (root / STAGES_REL / 'shadow_refinement_20261204').is_dir():
            return root
        raise FileNotFoundError(f'Missing research stage directory under {root}')
    candidates = [Path.cwd(), *Path(__file__).resolve().parents, DEFAULT_REPO_ROOT]
    for cand in candidates:
        cand = cand.resolve()
        if (cand / STAGES_REL / 'shadow_refinement_20261204').is_dir():
            return cand
    raise FileNotFoundError('Unable to locate repository root containing shadow_refinement_20261204')


def load_m_modules(repo_root=None):
    root = discover_repo_root(repo_root)
    stage = root / STAGES_REL
    for name in reversed(STAGE_NAMES):
        path = stage / name
        if not path.is_dir():
            raise FileNotFoundError(path)
        s = str(path)
        if s not in sys.path:
            sys.path.insert(0, s)
    return root


def load_task_space_config(path=None):
    if path is None:
        from ament_index_python.packages import get_package_share_directory
        path = Path(get_package_share_directory('pus6_force_control')) / 'config/mode3_m_task_space.yaml'
    data = yaml.safe_load(Path(path).read_text())
    if not isinstance(data, dict) or 'task_space' not in data or 'estimator' not in data:
        raise ValueError('mode3_m_task_space.yaml requires task_space and estimator sections')
    return data


def build_m_estimator(repo_root, task_cfg):
    root = load_m_modules(repo_root)
    from refined import QUALIFIED, model_for

    cal_path = root / task_cfg['estimator']['calibration']
    geo_path = root / task_cfg['estimator']['kinematic_model']
    cal = json.loads(cal_path.read_text())
    geo = yaml.safe_load(geo_path.read_text())
    return model_for('M', cal, geo, QUALIFIED)


_Z90_ROT = Rotation.from_euler('z', 90, degrees=True)


def pose_to_sample(sample, ladrc, base_rot, platform_rot, stamp):
    return dict(
        sample,
        sample_ns=int(stamp),
        platform_q_xyzw=(Rotation.from_quat(ladrc.qp0) * _Z90_ROT.inv() * Rotation.from_matrix(ladrc.r0).inv() * platform_rot * _Z90_ROT).as_quat().tolist(),
        base_q_xyzw=(Rotation.from_quat(ladrc.qb0) * _Z90_ROT.inv() * base_rot * _Z90_ROT).as_quat().tolist(),
    )


def _cov_available(cov):
    return cov is not None and len(cov) > 0 and cov[0] is not None and np.isfinite(cov[0]) and cov[0] >= 0


def _finite3(vec):
    a = np.asarray(vec, dtype=float)
    return a.shape == (3,) and np.isfinite(a).all()


class MEstimatorImuSource(RosDualImuSource):
    """Dual H30 ROS source feeding both DualQuaternionBuffer and frozen M estimator."""

    kind = 'ROS_DUAL_IMU_M'

    def __init__(self, parameters, *, est, m_lock=None, records=None, **kwargs):
        self.est = est
        self.m_lock = m_lock or Lock()
        self.records = records
        from feedback import stamp_from_ros
        self._stamp_from_ros = stamp_from_ros
        super().__init__(parameters, **kwargs)

    def receive(self, name, msg):
        super().receive(name, msg)
        side = 'B' if name == 'base' else 'P'
        header_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        g = [msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z]
        f = [msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z]
        q = [msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w]
        gyro_good = _cov_available(msg.angular_velocity_covariance) and _finite3(g)
        accel_good = _cov_available(msg.linear_acceleration_covariance) and _finite3(f)
        quat_good = _cov_available(msg.orientation_covariance) and np.isfinite(q).all() and np.linalg.norm(q) > 1e-10
        source_ns = None
        m_ingest_status = 'accepted'
        # Capture receipt_ns inside m_lock so event_ns stays strictly monotonic
        # relative to M.estimate() and M.joint() calls on the Parent thread.
        with self.m_lock:
            receipt_ns = time.monotonic_ns()
            ros_now = self.node.get_clock().now().nanoseconds
            try:
                source_ns = self._stamp_from_ros(header_ns, ros_now, receipt_ns)
            except ValueError:
                m_ingest_status = 'invalid_imu_stamp'
                self.est.invalidate_imu(side, 'invalid_imu_measurement_or_stamp')
            else:
                try:
                    self.est.imu(
                        side,
                        receipt_ns,
                        header_ns,
                        source_ns,
                        g if gyro_good else None,
                        q if side == 'B' and quat_good else None,
                    )
                except ValueError:
                    m_ingest_status = 'invalid_imu_measurement'
                    self.est.invalidate_imu(side, 'invalid_imu_measurement_or_stamp')
                else:
                    if accel_good:
                        self.est.observe_accel(side, source_ns, f)
        if self.records is not None:
            self.records.submit('raw_imu.jsonl', dict(
                sensor=name,
                receipt_ns=receipt_ns,
                receiver_ros_ns=ros_now,
                header_ns=header_ns,
                source_ns=source_ns,
                frame_id=msg.header.frame_id,
                orientation_xyzw=q,
                orientation_covariance=list(msg.orientation_covariance),
                gyro_rad_s=g,
                angular_velocity_covariance=list(msg.angular_velocity_covariance),
                acceleration_m_s2=f,
                linear_acceleration_covariance=list(msg.linear_acceleration_covariance),
                m_ingest_status=m_ingest_status,
            ))


class SyntheticMImuSource(SyntheticImuSource):
    """Synthetic dual-IMU source feeding M for offline/mock 3-process verification."""

    kind = 'SYNTHETIC_IMU_M'

    def __init__(self, duration_s, est, m_lock=None, amplitude_deg=.2, records=None):
        super().__init__(duration_s, amplitude_deg=amplitude_deg)
        self.est = est
        self.m_lock = m_lock or Lock()
        self.records = records
        self._previous = None

    def snapshot(self, now_ns):
        sample = super().snapshot(now_ns)
        q = sample['base_q_xyzw']
        rotation = Rotation.from_quat(q)
        if self._previous is None:
            gyro = np.zeros(3)
        else:
            stamp, previous = self._previous
            if stamp == now_ns:
                return sample
            gyro = (previous.inv() * rotation).as_rotvec() / ((now_ns - stamp) * 1e-9)
        self._previous = (now_ns, rotation)
        gravity_b = rotation.inv().apply([0., 0., 9.80665])
        with self.m_lock:
            now_ns = time.monotonic_ns() if self.records is not None else now_ns
            for side, name in (('B', 'base'), ('P', 'platform')):
                w_raw = self.est.mount[side].T @ gyro + self.est.bias[side]
                a_raw = self.est.mount[side].T @ gravity_b
                self.est.imu(side, now_ns, now_ns, now_ns, w_raw, q if side == 'B' else None)
                self.est.observe_accel(side, now_ns, a_raw)
                if self.records is not None:
                    q_out = q if side == 'B' else sample['platform_q_xyzw']
                    self.records.submit('raw_imu.jsonl', dict(
                        sensor=name, receipt_ns=now_ns, receiver_ros_ns=now_ns,
                        header_ns=now_ns, source_ns=now_ns, frame_id=f'synthetic_{name}',
                        orientation_xyzw=list(q_out), orientation_covariance=[0.]*9,
                        gyro_rad_s=w_raw.tolist(), angular_velocity_covariance=[0.]*9,
                        acceleration_m_s2=a_raw.tolist(), linear_acceleration_covariance=[0.]*9,
                        m_ingest_status='synthetic',
                    ))
        return sample


class MTaskSpacePlan(DualImuPlan):
    """M-estimator Force control: 6-DoF task-space (C) or 3-DoF fusion-only (B), retaining Force PID/IK/limits."""

    def __init__(self, initial_steps, settings=None, *, source, parameters, axes=AXES,
                 duration_s=60., kinematics=None, device_limits=None, clock=time.monotonic_ns,
                 est=None, m_lock=None, task_config=None, enable_task_space=True):
        super().__init__(initial_steps, settings=settings, source=source, parameters=parameters,
                         axes=axes, duration_s=duration_s, kinematics=kinematics,
                         device_limits=device_limits, clock=clock)
        self.est = est
        self.m_lock = m_lock or getattr(source, 'm_lock', Lock())
        self.enable_task_space = bool(enable_task_space)
        cfg = task_config or load_task_space_config()
        ts = cfg['task_space']
        from task_control import Gains, TaskReference, project_to_stroke
        self._TaskReference = TaskReference
        self._project_to_stroke = project_to_stroke
        self.task_gains = Gains(
            position_ff=float(ts['position_ff']),
            position_p=float(ts['position_p']),
            rotation_p=float(ts['rotation_p']),
            linear_d_s=float(ts['linear_d_s']),
            angular_d_s=float(ts['angular_d_s']),
            rate_cutoff_hz=float(ts['rate_cutoff_hz']),
        )
        self.task_dt = float(ts.get('control_dt_s', 0.02))
        self.fallback_to_native = bool(ts.get('fallback_to_native_attitude', True))
        self.ik_offset = self.initial_q - self.ik_start
        self.target_min_m = raw_steps_to_slider_m(self.target_min_steps, self.geometry)
        self.target_max_m = raw_steps_to_slider_m(self.target_max_steps, self.geometry)
        self.task_ref = None
        self._pending_task = None
        self.m_fallback_count = 0

    def ingest_joint_feedback(self, cycle_seq, actual_positions_steps, per_axis_rx_ns, fault_codes):
        if self.est is None:
            return
        with self.m_lock:
            now_ns = self.clock()
            self.est.joint(now_ns, cycle_seq, actual_positions_steps, per_axis_rx_ns, fault_codes)

    def constrain_pose(self, requested_pose):
        if self._pending_task is None:
            return super().constrain_pose(requested_pose)
        baseline, proposed, states = self._pending_task
        self._pending_task = None
        from pus6_kinematics.kinematics_interface import KinematicsError

        try:
            pose, target_q, scale = self._project_to_stroke(
                self.kinematics, baseline, proposed, self.ik_offset, self.target_min_m, self.target_max_m
            )
            steps = slider_to_steps(target_q, self.geometry)
            if not np.isfinite(steps).all():
                raise ValueError('nonfinite projected IK')
            reachable = True
            reason = 'NONE'
        except (KinematicsError, ValueError) as exc:
            pose = steps = target_q = scale = None
            reachable = False
            reason = f'IK_TASK_SPACE_UNREACHABLE: {exc}'

        diagnostic = dict(
            target_reachable=reachable,
            kinematic_reachable=steps is not None,
            saturated=not reachable or (scale is not None and scale < 1.0),
            ik_saturated=not reachable,
            stroke_scale=scale,
            reason=reason,
            action='task_space_projected_ik' if reachable else 'reject_before_force_write',
            requested_pose_m_rad=np.asarray(proposed, dtype=float).tolist(),
            bounded_pose_m_rad=None if pose is None else np.asarray(pose, dtype=float).tolist(),
            requested_positions_steps=None if steps is None else steps.tolist(),
            bounded_positions_steps=None if steps is None else steps.tolist(),
            lower_steps=self.target_min_steps.tolist(),
            upper_steps=self.target_max_steps.tolist(),
        )
        self.target_checks += 1
        self.unreachable_targets += int(not reachable)
        self.target_request = dict(self.target_request or {}, **diagnostic)
        self.control_diagnostics = dict(self.control_diagnostics, target_constraint=diagnostic)
        if not reachable:
            raise RuntimeError(reason + ': ' + json.dumps(diagnostic))
        return np.asarray(pose, dtype=float), np.asarray(target_q, dtype=float), diagnostic

    def target(self, phase, elapsed_s):
        if phase != 'stabilize' or self.est is None:
            self._pending_task = None
            return super().target(phase, elapsed_s)

        self.target_request = dict(ns=self.clock(), phase=phase, phase_elapsed_s=elapsed_s)
        if hasattr(self.source, 'activate'):
            self.source.activate(elapsed_s)
        sample = self.source.snapshot(self.clock())

        with self.m_lock:
            now_ns = self.clock()
            states = self.est.estimate(now_ns, self.controller.qb0)
            omega_base = self.est.gyros['B'][1].copy() if 'B' in self.est.gyros else None

        if not states.get('valid'):
            if not self.fallback_to_native:
                raise RuntimeError('M_ESTIMATOR_INVALID: ' + str(states.get('reason')))
            self.m_fallback_count += 1
            pose, diag = self.controller.update(sample)
            self.control_diagnostics = dict(
                diag,
                native_imu=sample,
                m_valid=False,
                m_reason=states.get('reason'),
                m_occurrence_ns=now_ns,
                fallback_to_native=True,
                m_fallback_count=self.m_fallback_count,
                task_space_enabled=self.enable_task_space,
            )
            self.target_request['requested_pose_m_rad'] = pose.tolist()
            pose, q, constraint = self.constrain_pose(pose)
            self.target_request.update(constraint)
            self.control_diagnostics = dict(self.control_diagnostics, target_constraint=constraint)
            self.last_pose = pose.copy()
            return pose, q

        ref_base = Rotation.from_matrix(states['r_wb'])
        ref_platform = Rotation.from_matrix(states['r_wp'])
        mapped_sample = pose_to_sample(sample, self.controller, ref_base, ref_platform, sample['sample_ns'])
        baseline, diag = self.controller.update(mapped_sample)

        if self.enable_task_space:
            if self.task_ref is None:
                self.task_ref = self._TaskReference(
                    self.task_gains,
                    ref_base.apply(states['p_bp_m']),
                    ref_platform,
                    self.task_dt,
                )

            proposed, task_err, task_rate = self.task_ref.propose(
                baseline,
                ref_base,
                ref_platform,
                states['p_bp_m'],
                states['v_bp_m_s'],
                omega_base,
                states['omega_world_rad_s'],
            )
            self._pending_task = (baseline, proposed, states)
        else:
            proposed = baseline
            task_err = None
            task_rate = None
            self._pending_task = None

        self.control_diagnostics = dict(
            diag,
            native_imu=sample,
            m_valid=True,
            m_reason='ready',
            m_occurrence_ns=now_ns,
            fallback_to_native=False,
            m_fallback_count=self.m_fallback_count,
            task_space_enabled=self.enable_task_space,
            m_state_ns=states['state_ns'],
            m_r_wb=np.asarray(states['r_wb'], dtype=float).tolist(),
            m_r_wp=np.asarray(states['r_wp'], dtype=float).tolist(),
            p_bp_m=np.asarray(states['p_bp_m'], dtype=float).tolist(),
            v_bp_m_s=np.asarray(states['v_bp_m_s'], dtype=float).tolist(),
            omega_world_rad_s=np.asarray(states['omega_world_rad_s'], dtype=float).tolist(),
        )
        if task_err is not None and task_rate is not None:
            self.control_diagnostics['task_error'] = np.asarray(task_err, dtype=float).tolist()
            self.control_diagnostics['task_rate'] = np.asarray(task_rate, dtype=float).tolist()
        self.target_request['requested_pose_m_rad'] = proposed.tolist()
        pose, q, constraint = self.constrain_pose(proposed)
        self.target_request.update(constraint)
        self.control_diagnostics = dict(self.control_diagnostics, target_constraint=constraint)
        self.last_pose = pose.copy()
        return pose, q

    def summary(self):
        base = super().summary()
        if self.enable_task_space:
            base.update(
                trajectory='dual_imu_m_6dof_task_space_force',
                estimator='M_qualified_motion',
                task_space_enabled=True,
                task_space_gains=asdict(self.task_gains),
                task_dt_s=self.task_dt,
                fallback_to_native_attitude=self.fallback_to_native,
                translation_reference='6dof_task_space_p_bp_and_velocity_damping',
                target_constraint='project_to_stroke_along_so3_geodesic_and_linear_position',
            )
        else:
            base.update(
                trajectory='dual_imu_m_fusion_attitude_force',
                estimator='M_qualified_motion',
                task_space_enabled=False,
                task_space_gains=None,
                task_dt_s=self.task_dt,
                fallback_to_native_attitude=self.fallback_to_native,
                translation_reference='captured actual FK XYZ, held constant',
                target_constraint='exact IK in absolute target workspace; unreachable request faults before force write; no scaling',
            )
        return base


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group()
    group.add_argument('--hardware', action='store_true')
    group.add_argument('--dry-run', action='store_true')
    parser.add_argument('--three-process', action='store_true', default=True,
                        help='Run J14 Parent / UART Child / Feedback Bridge 3-process architecture (default)')
    parser.add_argument('--hardware-qualified', action='store_true')
    parser.add_argument('--imu-source', choices=['synthetic', 'ros'])
    parser.add_argument('--start-imus', action='store_true',
                        help='Start only missing H30 publishers; never a Position motor node')
    parser.add_argument('--axes', default='roll,pitch,yaw')
    parser.add_argument('--duration-seconds', type=float)
    parser.add_argument('--parameters', help='Path to attitude YAML (default: mode3_dual_imu.yaml)')
    parser.add_argument('--task-config', help='Path to task-space YAML (default: mode3_m_task_space.yaml)')
    parser.add_argument('--fusion-only', action='store_true',
                        help='Experiment B: M kinematic fusion + 3-DoF attitude Force only (disable 6-DoF task-space XYZ & velocity damping)')
    parser.add_argument('--repo-root', help='Repository root containing frozen M & task_control modules')
    parser.add_argument('--output-dir')
    parser.add_argument('--initial-steps', nargs=6, type=float, default=[1000.] * 6, help='Mock only')
    parser.add_argument('--port', default='/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0')
    args = parser.parse_args(argv)

    axes = tuple(args.axes.lower().split(','))
    if not axes or any(a not in AXES for a in axes) or len(set(axes)) != len(axes):
        parser.error('select unique axes: roll,pitch,yaw')
    duration = args.duration_seconds if args.duration_seconds is not None else (60. if args.hardware else 6.)
    if not np.isfinite(duration) or duration <= 0:
        parser.error('positive finite duration required')
    if args.hardware and (not args.hardware_qualified or args.imu_source == 'synthetic'):
        parser.error('hardware requires --hardware-qualified and real ROS IMUs')
    source_name = args.imu_source or ('ros' if args.hardware else 'synthetic')
    if args.start_imus and source_name != 'ros':
        parser.error('--start-imus requires --imu-source ros or --hardware')

    repo_root = discover_repo_root(args.repo_root)
    task_cfg = load_task_space_config(args.task_config)
    est = build_m_estimator(repo_root, task_cfg)
    m_lock = Lock()
    parameters = load_attitude_parameters(args.parameters)

    root_out = repo_root / 'results/dual_imu_6pus_state_estimation'
    prefix = ('mode3_m_fusion_' if args.fusion_only else 'mode3_m_6dof_')
    if not args.hardware:
        prefix += 'mock_'
    out = Path(args.output_dir) if args.output_dir else (
        root_out / (prefix + datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    )
    out.mkdir(parents=True, exist_ok=False)
    print('RESULT_DIRECTORY:', out, flush=True)

    source = None
    imu_records = AsyncRecords(out)
    motor_runner_started = False
    try:
        source = (
            SyntheticMImuSource(duration, est, m_lock=m_lock, records=imu_records)
            if source_name == 'synthetic'
            else MEstimatorImuSource(parameters, est=est, m_lock=m_lock, records=imu_records, start_imus=args.start_imus, output_dir=out)
        )
        config = dict(
            epoch=int(time.time()),
            hardware_mode='active' if args.hardware else 'mock',
            port=args.port,
            baudrate=921600,
            output_dir=str(out),
            report_filename='dual_imu_m_fusion_report.json' if args.fusion_only else 'dual_imu_m_6dof_report.json',
            execute=True,
            dry_run=False,
            hardware_write_enabled=True,
            is_hardware_qualified=True,
            control_mode='force',
            maintenance_only=True,
            force_fault_recovery='position_reanchor',
            max_force_handover_displacement_steps=6,
            mock_initial_positions=[int(x) for x in args.initial_steps],
            realtime_diagnostics=True,
            compact_reference_diagnostics=True,
            fixed_parent_cadence=True,
            finish_after_stabilize=True,
        )
        factory = partial(
            MTaskSpacePlan,
            est=est,
            m_lock=m_lock,
            task_config=task_cfg,
            enable_task_space=not args.fusion_only,
        )
        motor_runner_started = True
        report = run_three_process(
            config,
            DualImuMotionConfig(),
            source=source,
            parameters=parameters,
            axes=axes,
            duration=duration,
            plan_factory=factory,
        )
        source.close()
        source = None
        (out / 'raw_imu_recording.json').write_text(json.dumps(imu_records.close(), indent=2) + '\n')
        imu_records = None
        reason = report.get('error') or report.get('exit_error') or report.get('close_error') or 'none'
        print(
            'OUTCOME:', report['outcome'],
            'ERROR:', reason.split(': {', 1)[0],
            'MODE0:', report.get('all_mode0_exit_confirmed'),
            'hardware_write_count:', report['hardware_write_count'],
            flush=True,
        )
        return 0 if report['outcome'] == 'motion_complete' and report.get('all_mode0_exit_confirmed') else 2
    except Exception as exc:
        (out / 'startup_error.json').write_text(
            json.dumps(dict(error=str(exc), motor_runner_started=motor_runner_started), indent=2) + '\n'
        )
        print('OUTCOME: startup_error ERROR:', str(exc).split(': {', 1)[0], flush=True)
        return 2
    finally:
        if source is not None:
            source.close()
        if imu_records is not None:
            (out / 'raw_imu_recording.json').write_text(json.dumps(imu_records.close(), indent=2) + '\n')


if __name__ == '__main__':
    raise SystemExit(main())
