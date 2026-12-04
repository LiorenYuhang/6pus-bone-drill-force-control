import sys
from pathlib import Path
import numpy as np
import pytest
ROOT=Path(__file__).resolve().parents[5]
sys.path.insert(0,str(ROOT/'bone_ws/src/pus6_force_control'))
from pus6_force_control.quantized_hold_velocity import QuantizedHoldVelocity

STEP=25e-6;LIMIT=50e-6


def simulate(code,seconds=6.):
    e=QuantizedHoldVelocity(STEP);result=[]
    for t in np.arange(0,seconds,.02):
        stamp=10_000_000_000+round(t*1e9);q=int(code(t))
        r=e.update([q]*6,[stamp]*6,stamp+1_000_000)
        result.append((t,r,r['valid'] and max(r['speed_bound_m_s'])<=LIMIT))
    return result


def test_constant_and_adjacent_jitter_keep_velocity_interval_not_forced_zero():
    for function in [lambda t:1000,lambda t:1000+int(round(t/.02))%2]:
        r=simulate(function)
        assert not any(ok for t,_,ok in r if t<1.)
        assert all(ok for t,_,ok in r if t>=1.02)
    a=simulate(lambda t:1000)[-1][1]['axes'][0]
    assert a['velocity_lower_m_s']<0<a['velocity_upper_m_s']
    assert a['speed_bound_m_s']>0


@pytest.mark.parametrize('speed',[80e-6,-80e-6,.002,-.002])
def test_sustained_motion_not_classified_settled(speed):
    r=simulate(lambda t:1000+round(speed*t/STEP))
    assert not any(ok for t,_,ok in r if t>1.1)


def test_dynamic_motion_and_abrupt_displacement():
    r=simulate(lambda t:1000+round(.002*np.sin(2*np.pi*.5*t)/STEP))
    assert not any(ok for t,_,ok in r if t>=1.)
    r=simulate(lambda t:1000+(4 if t>=3 else 0))
    assert any(ok for t,_,ok in r if 1.1<t<3)
    assert not next(ok for t,_,ok in r if t>=3)
    assert all(ok for t,_,ok in r if t>4.1)


def test_below_resolution_single_step_is_explicitly_ambiguous():
    r=simulate(lambda t:1000+(1 if t>=3 else 0))
    # A single code transition cannot prove physical speed. Do not claim this
    # unresolved case was detected; retain the encoder-cell model in output.
    assert 'sub-cell' in r[-1][1]['model']
    assert r[-1][1]['axes'][0]['span_steps']==0


def test_quantized_constant_velocity_truth_inside_feasible_bounds():
    speed=40e-6
    for t,r,_ in simulate(lambda t:1000+round(speed*t/STEP)):
        if r['valid']:
            a=r['axes'][0]
            assert a['velocity_lower_m_s']-1e-12<=speed<=a['velocity_upper_m_s']+1e-12


@pytest.mark.parametrize('case',['gap','reverse','changed_duplicate','future','stale'])
def test_missing_and_bad_timestamps_cannot_certify_hold(case):
    e=QuantizedHoldVelocity(STEP)
    for i in range(60):
        t=10_000_000_000+i*20_000_000;e.update([1000]*6,[t]*6,t)
    q=1000;now=t+20_000_000;stamp=now
    if case=='gap':stamp=now=t+200_000_000
    if case=='reverse':stamp=t-1
    if case=='changed_duplicate':stamp=t;q=1001
    if case=='future':stamp=now+1
    if case=='stale':stamp=t;now=t+200_000_001
    assert not e.update([q]*6,[stamp]*6,now)['valid']


def test_duplicate_unchanged_sample_does_not_refresh_source_or_window():
    e=QuantizedHoldVelocity(STEP)
    for i in range(60):
        t=10_000_000_000+i*20_000_000;r=e.update([1000]*6,[t]*6,t)
    again=e.update([1000]*6,[t]*6,t+10_000_000)
    assert again['valid'] and again['axes'][0]['samples']==r['axes'][0]['samples']
    assert again['axes'][0]['source_rx_ns']==t


def test_completion_uses_bound_while_original_pid_velocity_is_retained():
    from types import SimpleNamespace
    from pus6_force_control.mode3_process_bridge import MotionFeedbackBridge
    from pus6_force_control.mode3_dual_imu import DualImuMotionConfig
    from pus6_kinematics.analytical_6pus import Analytical6PusKinematics
    kin=Analytical6PusKinematics();g=kin.geometry_config
    pose=list(kin.forward_kinematics_with_metrics(g.operating_home_stroke_m).pose)
    bridge=SimpleNamespace(kinematics=kin,guess=None,settings=DualImuMotionConfig(),
        hold_velocity=QuantizedHoldVelocity(g.meters_per_step),stable_since=None,fk_status=None)
    first_complete=None
    for i in range(301):
        t=10_000_000_000+i*20_000_000
        row=dict(ns=t,phase='final_hold',uart_cycle_sequence=i,actual_positions_steps=[1000]*6,feedback_rx_ns=[t]*6,
            position_error_steps=[0.]*6,target_pose_m_rad=pose,pid=dict(joint_velocity_m_s=[.0002]*6))
        saved=MotionFeedbackBridge.with_fk(bridge,'tracking.jsonl',row)
        assert saved['pid']['joint_velocity_m_s']==[.0002]*6
        assert not saved['original_pid_hold_settled']
        if bridge.fk_status['hold_complete'] and first_complete is None:first_complete=i*.02
    assert first_complete is not None and 5.<=first_complete<=5.04


def test_native_three_process_mock_with_completion_estimator(tmp_path):
    import sys,time
    sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
    import stage_a_native as native
    from functools import partial
    settings=native.DualImuMotionConfig(hold_seconds=.03,settle_seconds=.03,settle_timeout_s=1.)
    spec=dict(native.SPEC,duration_s=2.,hold_s=.2,ramp_s=.3,amplitudes_m_rad=[0.]*6)
    config=dict(epoch=time.monotonic_ns(),hardware_mode='mock',output_dir=str(tmp_path),
        execute=True,dry_run=False,hardware_write_enabled=True,is_hardware_qualified=True,
        control_mode='force',maintenance_only=True,force_fault_recovery='position_reanchor',
        max_force_handover_displacement_steps=6,experiment_hold_velocity='encoder_cell_velocity_interval_v1')
    result=native.run(config,settings,source=native.SyntheticImuSource(2),
        parameters=native.load_attitude_parameters(native.ROOT/'bone_ws/src/pus6_force_control/config/mode3_dual_imu.yaml'),
        axes=('roll','pitch','yaw'),duration=2.,plan_factory=partial(native.CalibrationPlan,spec=spec))
    assert result['outcome']=='motion_complete' and result['all_mode0_exit_confirmed']
    assert result['all_mode3_confirmed'] and result['hardware_write_count']==0
