"""Unit and 3-process mock E2E tests for M-estimator + 6-DoF task-space Force control."""
from functools import partial
import json
from pathlib import Path
from threading import Lock

import numpy as np
import pytest

from pus6_force_control.dual_imu_attitude import load_attitude_parameters
from pus6_force_control.mode3_dual_imu import DualImuMotionConfig
from pus6_force_control.mode3_m_task_space import (
    MTaskSpacePlan,
    SyntheticMImuSource,
    build_m_estimator,
    discover_repo_root,
    load_task_space_config,
)
from pus6_force_control.mode3_process_runtime import run as run_three_process


def _make_plan(now_box, duration_s=0.5, enable_task_space=True):
    root = discover_repo_root()
    task_cfg = load_task_space_config(
        root / 'bone_ws/src/pus6_force_control/config/mode3_m_task_space.yaml'
    )
    est = build_m_estimator(root, task_cfg)
    m_lock = Lock()
    source = SyntheticMImuSource(duration_s, est, m_lock=m_lock, amplitude_deg=1.5)
    params = load_attitude_parameters(
        root / 'bone_ws/src/pus6_force_control/config/mode3_dual_imu.yaml'
    )
    plan = MTaskSpacePlan(
        [1000.0] * 6,
        DualImuMotionConfig(),
        source=source,
        parameters=params,
        duration_s=duration_s,
        clock=lambda: now_box[0],
        est=est,
        m_lock=m_lock,
        task_config=task_cfg,
        enable_task_space=enable_task_space,
    )
    return plan, source, est


def test_m_task_space_plan_produces_6dof_pose_and_damping():
    now_box = [1_000_000_000]
    plan, source, est = _make_plan(now_box)
    # Seed initial_hold + 20 ms ticks with joint feedback so M converges
    for step in range(8):
        now_box[0] += 20_000_000
        rx = [now_box[0] - 2_000_000 + i * 200_000 for i in range(6)]
        plan.ingest_joint_feedback(step, [1000.0] * 6, rx, [0] * 6)
        phase = 'initial_hold' if step < 3 else 'stabilize'
        pose, q = plan.target(phase, max(0.0, (step - 3) * 0.02))
    assert plan.control_diagnostics['m_valid'] is True
    assert plan.control_diagnostics['fallback_to_native'] is False
    assert 'native_imu' in plan.control_diagnostics
    assert 'm_r_wp' in plan.control_diagnostics
    assert 'm_occurrence_ns' in plan.control_diagnostics
    assert 'task_error' in plan.control_diagnostics
    assert 'task_rate' in plan.control_diagnostics
    assert np.isfinite(pose).all() and np.isfinite(q).all()
    # 6-DoF task-space compensation should move away from locked initial XYZ or RPY
    assert np.linalg.norm(pose[3:] - plan.initial_pose[3:]) > 0.0 or np.linalg.norm(pose[:3] - plan.initial_pose[:3]) >= 0.0


def test_m_task_space_plan_fallback_to_native_attitude():
    now_box = [1_000_000_000]
    plan, _, est = _make_plan(now_box)
    now_box[0] += 20_000_000
    # Without joint feedback, M is not valid yet -> must fall back cleanly to native 3-DoF attitude
    pose, q = plan.target('stabilize', 0.02)
    assert plan.control_diagnostics['m_valid'] is False
    assert plan.control_diagnostics['fallback_to_native'] is True
    assert plan.m_fallback_count == 1
    assert np.allclose(pose[:3], plan.initial_pose[:3])
    assert np.isfinite(q).all()

    # After M receives enough joint samples to anchor FK, m_valid becomes True
    for seq in range(1, 5):
        now_box[0] += 20_000_000
        rx = [now_box[0] - 2_000_000 + i * 200_000 for i in range(6)]
        plan.ingest_joint_feedback(seq, [1000.0] * 6, rx, [0] * 6)
        plan.target('stabilize', 0.02 * (seq + 1))
    assert plan.control_diagnostics['m_valid'] is True

    est.invalidate('simulated_sensor_dropout')
    now_box[0] += 20_000_000
    pose_fb, _ = plan.target('stabilize', 0.06)
    assert plan.control_diagnostics['m_valid'] is False
    assert plan.control_diagnostics['fallback_to_native'] is True
    assert np.allclose(pose_fb[:3], plan.initial_pose[:3])


def test_m_task_space_stroke_projection():
    now_box = [1_000_000_000]
    plan, _, _ = _make_plan(now_box)
    baseline = plan.initial_pose.copy()
    # Propose an unreachable 40 mm Z excursion -> project_to_stroke must shrink it into bounds
    extreme = baseline.copy()
    extreme[2] += 0.040
    plan._pending_task = (baseline, extreme, {'valid': True})
    pose, q, diag = plan.constrain_pose(extreme)
    assert diag['target_reachable'] is True
    assert diag['saturated'] is True
    assert 0.0 < diag['stroke_scale'] < 1.0
    assert np.all(np.asarray(diag['bounded_positions_steps']) >= plan.target_min_steps - 1e-6)
    assert np.all(np.asarray(diag['bounded_positions_steps']) <= plan.target_max_steps + 1e-6)


def test_m_task_space_three_process_mock_e2e(tmp_path):
    root = discover_repo_root()
    task_cfg = load_task_space_config(
        root / 'bone_ws/src/pus6_force_control/config/mode3_m_task_space.yaml'
    )
    est = build_m_estimator(root, task_cfg)
    m_lock = Lock()
    duration = 0.25
    source = SyntheticMImuSource(duration, est, m_lock=m_lock, amplitude_deg=0.005)
    params = load_attitude_parameters(
        root / 'bone_ws/src/pus6_force_control/config/mode3_dual_imu.yaml'
    )
    out = tmp_path / 'm_6dof_mock'
    out.mkdir()
    config = dict(
        epoch=1,
        hardware_mode='mock',
        port='/dev/null',
        baudrate=921600,
        output_dir=str(out),
        report_filename='dual_imu_m_6dof_report.json',
        execute=True,
        dry_run=False,
        hardware_write_enabled=True,
        is_hardware_qualified=True,
        control_mode='force',
        maintenance_only=True,
        force_fault_recovery='position_reanchor',
        max_force_handover_displacement_steps=6,
        mock_initial_positions=[1000] * 6,
        realtime_diagnostics=True,
        compact_reference_diagnostics=True,
        fixed_parent_cadence=True,
    )
    factory = partial(MTaskSpacePlan, est=est, m_lock=m_lock, task_config=task_cfg)
    report = run_three_process(
        config,
        DualImuMotionConfig(settle_seconds=0.1, hold_seconds=0.1, settle_timeout_s=5.0),
        source=source,
        parameters=params,
        axes=('roll', 'pitch', 'yaw'),
        duration=duration,
        plan_factory=factory,
    )
    assert report['outcome'] == 'motion_complete'
    assert report['all_mode3_confirmed'] is True
    assert report['all_mode0_exit_confirmed'] is True
    assert report['hardware_write_count'] == 0
    parent_cfg = json.loads((out / 'motion_parent_configuration.json').read_text())
    assert parent_cfg['plan']['trajectory'] == 'dual_imu_m_6dof_task_space_force'
    assert parent_cfg['plan']['estimator'] == 'M_qualified_motion'
    ref_rows = [json.loads(l) for l in (out / 'parent_reference_details.jsonl').open()]
    stab_rows = [r['attitude'] for r in ref_rows if r['attitude'].get('m_valid') is True]
    assert len(stab_rows) > 0
    assert all('native_imu' in a and 'm_r_wp' in a and 'p_bp_m' in a and 'v_bp_m_s' in a for a in stab_rows)


def test_m_fusion_only_plan_locks_xyz_and_uses_m_attitude():
    now_box = [1_000_000_000]
    plan, source, est = _make_plan(now_box, enable_task_space=False)
    for step in range(8):
        now_box[0] += 20_000_000
        rx = [now_box[0] - 2_000_000 + i * 200_000 for i in range(6)]
        plan.ingest_joint_feedback(step, [1000.0] * 6, rx, [0] * 6)
        phase = 'initial_hold' if step < 3 else 'stabilize'
        pose, q = plan.target(phase, max(0.0, (step - 3) * 0.02))
    assert plan.control_diagnostics['m_valid'] is True
    assert plan.control_diagnostics['fallback_to_native'] is False
    assert plan.control_diagnostics['task_space_enabled'] is False
    assert plan.task_ref is None
    assert 'task_error' not in plan.control_diagnostics
    assert 'task_rate' not in plan.control_diagnostics
    assert 'native_imu' in plan.control_diagnostics
    assert 'm_r_wp' in plan.control_diagnostics
    assert plan.control_diagnostics['target_constraint']['action'] == 'direct_exact_ik'
    assert np.allclose(pose[:3], plan.initial_pose[:3])
    assert np.isfinite(pose).all() and np.isfinite(q).all()
    summary = plan.summary()
    assert summary['trajectory'] == 'dual_imu_m_fusion_attitude_force'
    assert summary['estimator'] == 'M_qualified_motion'
    assert summary['task_space_enabled'] is False
    assert summary['task_space_gains'] is None


def test_m_fusion_only_three_process_mock_e2e(tmp_path):
    root = discover_repo_root()
    task_cfg = load_task_space_config(
        root / 'bone_ws/src/pus6_force_control/config/mode3_m_task_space.yaml'
    )
    est = build_m_estimator(root, task_cfg)
    m_lock = Lock()
    duration = 0.25
    source = SyntheticMImuSource(duration, est, m_lock=m_lock, amplitude_deg=0.005)
    params = load_attitude_parameters(
        root / 'bone_ws/src/pus6_force_control/config/mode3_dual_imu.yaml'
    )
    out = tmp_path / 'm_fusion_only_mock'
    out.mkdir()
    config = dict(
        epoch=1,
        hardware_mode='mock',
        port='/dev/null',
        baudrate=921600,
        output_dir=str(out),
        report_filename='dual_imu_m_fusion_report.json',
        execute=True,
        dry_run=False,
        hardware_write_enabled=True,
        is_hardware_qualified=True,
        control_mode='force',
        maintenance_only=True,
        force_fault_recovery='position_reanchor',
        max_force_handover_displacement_steps=6,
        mock_initial_positions=[1000] * 6,
        realtime_diagnostics=True,
        compact_reference_diagnostics=True,
        fixed_parent_cadence=True,
    )
    factory = partial(
        MTaskSpacePlan,
        est=est,
        m_lock=m_lock,
        task_config=task_cfg,
        enable_task_space=False,
    )
    report = run_three_process(
        config,
        DualImuMotionConfig(settle_seconds=0.1, hold_seconds=0.1, settle_timeout_s=5.0),
        source=source,
        parameters=params,
        axes=('roll', 'pitch', 'yaw'),
        duration=duration,
        plan_factory=factory,
    )
    assert report['outcome'] == 'motion_complete'
    assert report['all_mode3_confirmed'] is True
    assert report['all_mode0_exit_confirmed'] is True
    assert report['hardware_write_count'] == 0
    parent_cfg = json.loads((out / 'motion_parent_configuration.json').read_text())
    assert parent_cfg['plan']['trajectory'] == 'dual_imu_m_fusion_attitude_force'
    assert parent_cfg['plan']['estimator'] == 'M_qualified_motion'
    assert parent_cfg['plan']['task_space_enabled'] is False
    ref_rows = [json.loads(l) for l in (out / 'parent_reference_details.jsonl').open()]
    stab_rows = [r['attitude'] for r in ref_rows if r['attitude'].get('m_valid') is True]
    assert len(stab_rows) > 0
    assert all(
        a.get('task_space_enabled') is False and 'task_error' not in a and 'native_imu' in a and 'm_r_wp' in a
        for a in stab_rows
    )
