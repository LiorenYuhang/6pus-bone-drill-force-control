"""Targeted native regressions; injected buses/clocks, never real UART."""
import sys
import time
from pathlib import Path
from dataclasses import replace
import pytest

ROOT=Path(__file__).resolve().parents[5]
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
for p in ('pus6_motor_driver','pus6_force_control','pus6_kinematics','pus6_control'):
    sys.path.insert(0,str(ROOT/'bone_ws/src'/p))
from pus6_motor_driver.fake_bus import MockServoBus
from pus6_motor_driver.protocol import parse_frame,unpack_read_register_response
from pus6_motor_driver.j7_six_axis_servo_transport import J7SixAxisServoTransport
from pus6_motor_driver.force_lifecycle import finish_force_control
from pus6_motor_driver.j14_process_uart import ServoCore
from pus6_force_control.mode3_process_child import JointPositionServoCore


class Clock:
    ns=10_000_000_000
    def now(self):
        self.ns+=1000  # allow transport's bounded busy wait to progress too
        return self.ns
    def advance(self,seconds):self.ns+=int(seconds*1e9)


def test_waiting_first_reference_polling_over_one_second_then_true_gap_still_stops(tmp_path,monkeypatch):
    import pus6_force_control.mode3_process_child as child
    clock=Clock();monkeypatch.setattr(child.time,'monotonic_ns',clock.now)
    monkeypatch.setattr(child.time,'sleep',clock.advance)
    bus=MockServoBus(initial_positions=[1000]*6,initial_modes=[0]*6)
    request=bus.request
    def timed_request(*args,**kwargs):
        clock.advance(.001)
        return request(*args,**kwargs)
    bus.request=timed_request
    core=JointPositionServoCore(dict(epoch=1,hardware_mode='mock',output_dir=str(tmp_path),
        control_mode='force',maintenance_only=True,dry_run=False,max_current_ma=1500),bus)
    try:
        core.initialize()
        assert core.feedback.hard_stop_feedback_age_ns==1_000_000_000
        for _ in range(80):
            clock.advance(.02)
            assert core.cycle(clock.now())['type']=='feedback'
            assert 0<=clock.now()-min(core.rx_ns)<=6_000_000
        assert not core.feedback.stopped and bus.write_audit==[]
        # Enter through the actual native handover after this long no-reference wait.
        import stage_a_native as native
        from dataclasses import asdict
        from pus6_force_control.z_position_motion import pid_config,slider_to_steps
        from pus6_force_control.mode3_process_policy import PID_OVERRIDES
        plan=native.CalibrationPlan([1000]*6,source=native.SyntheticImuSource(100),
            parameters=native.load_attitude_parameters(native.ROOT/'bone_ws/src/pus6_force_control/config/mode3_dual_imu.yaml'),
            duration_s=100,spec=native.SPEC,clock=clock.now)
        def command(seq):
            pose,q=plan.target('initial_hold',0.)
            return dict(seq=seq,publish_ns=clock.now(),receive_ns=clock.now(),target_m=q.tolist(),
                target_steps=slider_to_steps(q,plan.geometry).tolist(),target_pose_m_rad=pose.tolist(),
                phase='initial_hold',phase_elapsed_s=0.,attitude=plan.control_diagnostics,
                target_request=plan.target_request,pid_config=asdict(replace(pid_config(plan),**PID_OVERRIDES)))
        core.command.latest=command(1)
        assert core.cycle(clock.now())['type']=='feedback'
        assert core.pid is not None and core.modes==[3]*6
        clock.advance(.02);core.command.latest=command(2)
        assert core.cycle(clock.now())['type']=='feedback' and core.normal_cycles==1
        # Same armed scheduler, now an actual >1s execution gap, no timestamp reset.
        clock.advance(1.001)
        with pytest.raises(Exception,match='scheduler deadline exceeded'):
            core._read_positions()
        assert core.feedback.stopped and core.writer.stopped
    finally:core.close()


def test_static_hold_guard_and_zero_reference(tmp_path):
    import stage_a_native as native
    spec=dict(native.SPEC,duration_s=5.,hold_s=.2,ramp_s=.3,amplitudes_m_rad=[0.]*6)
    plan=native.CalibrationPlan([1000]*6,source=native.SyntheticImuSource(10),
        parameters=native.load_attitude_parameters(native.ROOT/'bone_ws/src/pus6_force_control/config/mode3_dual_imu.yaml'),
        duration_s=5.,spec=spec)
    import numpy as np
    for phase in ['initial_hold','stabilize','final_hold']:
        for t in [0.,1.,4.9]:
            pose,q=plan.target(phase,t)
            np.testing.assert_array_equal(pose,plan.initial_pose)
            np.testing.assert_allclose(q,plan.initial_q,atol=1e-16)
    prediction,_=native.predict([1000]*6,spec,dt=.02)
    assert not prediction['all_six_axes_excited']
    assert prediction['expected_counts']==dict(base_imu=1000,platform_imu=1000,joints=250)
    bus=MockServoBus(initial_positions=[1000]*6,initial_modes=[0]*6)
    c=JointPositionServoCore(dict(epoch=1,hardware_mode='mock',output_dir=str(tmp_path),
        control_mode='force',maintenance_only=True,dry_run=False,max_current_ma=1500,
        static_hold_max_displacement_steps=2),bus)
    try:
        c.initialize();bus.positions[4]=1002;c._read_positions()
        bus.positions[4]=1003
        with pytest.raises(RuntimeError,match='STATIC_HOLD_DISPLACEMENT'):c._read_positions()
        assert bus.write_audit==[]
    finally:c.close()


class MismatchBus(MockServoBus):
    def __init__(self,bad=None):
        super().__init__(initial_positions=[1000]*6,initial_modes=[0]*6)
        self.target_reads=0;self.status_reads=0;self.bad=bad
    def request(self,raw,**kw):
        f=parse_frame(raw)
        if f.motor_id==4 and f.command==0x31 and f.register_addr==0x29:
            self.target_reads+=1
            self.targets[4]=1001 if self.target_reads==2 else 1000
        if f.motor_id==4 and f.command==0x30:
            self.status_reads+=1;self.targets[4]=1000
            if self.status_reads==2:
                if self.bad=='target':self.targets[4]=1001
                if self.bad=='position':self.positions[4]=1003
                if self.bad=='span':self.positions[4]=1002
                if self.bad=='current':self.currents[4]=1501
                if self.bad=='fault':self.faults[4]=1
                if self.bad=='mode':self.modes[4]=3
            elif self.status_reads==3:
                self.positions[4]=1000;self.currents[4]=0;self.faults[4]=0;self.modes[4]=0
        return super().request(raw,**kw)


@pytest.mark.parametrize('bad',[None,'target','position','span','current','fault','mode'])
def test_id4_three_full_states_are_strict_and_never_write(bad,monkeypatch):
    import pus6_motor_driver.force_lifecycle as lifecycle
    clock=Clock();monkeypatch.setattr(lifecycle.time,'sleep',clock.advance)
    bus=MismatchBus(bad);writer=J7SixAxisServoTransport(bus)
    report=finish_force_control(writer,reason='startup_failure',max_current_ma=1500,
        untouched_mode0_ids=(1,2,3,4,5,6),allow_pause_fallback=False)
    a=report['axes'][3]
    assert a['initial_anchor_mismatch']==dict(expected=1000,actual=1001)
    assert not a['initial_anchor_confirmed'] and a['readonly_recheck_eligible']
    assert len(a['observations'])==3 and bus.status_reads==3
    assert report['position_hold_confirmed']==(bad is None)
    assert a['anchor_confirmed']==(bad is None)
    assert bus.write_audit==[]  # no added 0x32 writes, including anchor/Pause


@pytest.mark.parametrize('history',['unknown','switched','anchor_attempted','pending_anchor'])
def test_recheck_never_applies_to_unknown_or_previously_written_axis(history):
    bus=MismatchBus();writer=J7SixAxisServoTransport(bus)
    if history=='switched':writer.force_switch_attempted_ids={4}
    if history=='anchor_attempted':writer.position_anchor_attempted_ids={4}
    r=finish_force_control(writer,reason='failure',max_current_ma=1500,observation_s=0,
        untouched_mode0_ids=() if history=='unknown' else (4,),
        skip_anchor_ids=(4,) if history=='pending_anchor' else (),allow_pause_fallback=False)
    assert not r['position_hold_confirmed'] and not r['axes'][3]['readonly_recheck_eligible']
    assert bus.write_audit==[]


def test_mode3_id1_rollback_unchanged_and_six_axis_integrity():
    bus=MismatchBus();bus.modes[1]=3
    writer=J7SixAxisServoTransport(bus);writer.force_switch_attempted_ids={1}
    r=finish_force_control(writer,reason='partial_entry',observation_s=0,max_current_ma=1500,
        untouched_mode0_ids=(2,3,4,5,6),allow_pause_fallback=False)
    assert r['position_hold_confirmed'] and len(r['axes'])==6
    assert r['axes'][0]['initial_mode']==3 and not r['axes'][0]['readonly_recheck_eligible']
    assert r['axes'][0]['anchor_steps']==1000
    assert [(w['motor_id'],w['register_address']) for w in bus.write_audit]==[(1,0x25)]
    assert [bus.modes[i] for i in range(1,7)]==[0]*6


def test_persistent_history_covers_lost_write_ack():
    class Lost(MockServoBus):
        def request(self,raw,**kw):
            f=parse_frame(raw);response=super().request(raw,**kw)
            if f.command==0x32 and f.motor_id==1 and f.register_addr==0x25:
                raise TimeoutError('lost mode ACK')
            return response
    bus=Lost(initial_positions=[1000]*6,initial_modes=[0]*6)
    writer=J7SixAxisServoTransport(bus)
    with pytest.raises(Exception):writer.configure_force_mode(initial_forces_g=[0]*6)
    assert writer.force_switch_attempted_ids=={1}
    assert writer.position_anchor_attempted_ids=={1}


def test_native_partial_entry_passes_only_untouched_axes_to_recheck(tmp_path):
    bus=MismatchBus()
    c=ServoCore(dict(epoch=1,hardware_mode='mock',output_dir=str(tmp_path),control_mode='force',
        maintenance_only=True,dry_run=False,max_current_ma=1500),bus)
    try:
        c.initialize();hold=c.prepare_force_handover()['holding_forces_g']
        def fail_after_id1(mid):raise RuntimeError('injected verifier failure')
        with pytest.raises(Exception):
            c.enter_force_mode_with_handover(hold,axis_verifier=fail_after_id1)
        report=c.force_shutdown_report
        assert report['position_hold_confirmed']
        assert report['axes'][3]['anchor_confirmation_source']=='three_complete_readonly_states'
        assert not report['axes'][0]['readonly_recheck_eligible']
        assert [(w['motor_id'],w['register_address']) for w in bus.write_audit]==[(1,0x25),(1,0x25)]
    finally:c.close()
