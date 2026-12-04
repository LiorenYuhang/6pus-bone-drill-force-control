"""Targeted offline regressions for the observed Stage D failure paths."""
from live_core import *
import json,pytest
from test_adapter import make_plan
from pus6_force_control.z_position_motion import pid_config
from pus6_motor_driver.j14_process_uart import PACKET_MAX
from control_adapter import BrakingReferenceGovernor,IncrementalTranslation,TranslationHandover
from control import ReferenceGovernor

def packet_band(band,stamp=1):
    return dict(stamp_ns=stamp,R_WB=np.eye(3),omega_B=np.zeros(3),
        filter_state=np.vstack([band.bias,band.z1,band.p]),filter_clock_s=band.elapsed,
        filter_low_rad_s=band.wl,filter_washout_rad_s=band.wh)

def test_pre_enable_history_and_constant_rest_offset_removed_without_changing_raw():
    band=RecordedBandFilter();a=np.array([.025,-.014,.004])
    for k in range(400):band.update(a+np.array([.02*np.sin(k*.03),0,0]),.005)
    raw0=packet_band(band);origin=IncrementalTranslation(raw0,a)
    assert np.linalg.norm(raw0['filter_state'][2])>1e-4
    np.testing.assert_allclose(origin.get(raw0).p_WB,0,atol=1e-15)
    maximum=0.
    for k in range(2000):
        band.update(a,.005);b=origin.get(packet_band(band))
        maximum=max(maximum,np.linalg.norm(b.p_WB),np.linalg.norm(b.v_WB))
    assert maximum<1e-11
    assert np.linalg.norm(band.bias)>0 # Raw sensor/filter state is NOT zeroed.

def test_finite_band_xyz_response_preserved_after_enable():
    band=RecordedBandFilter();a=np.array([.025,-.014,.004]);reference=RecordedBandFilter()
    for _ in range(400):band.update(a,.005)
    origin=IncrementalTranslation(packet_band(band),a);positions=[]
    for k in range(2400):
        signal=.04*np.sin(np.array([1.2,1.7,2.3])*k*.005)
        band.update(a+signal,.005);p,v=reference.update(signal,.005);b=origin.get(packet_band(band))
        np.testing.assert_allclose(b.p_WB,p,atol=1e-11);np.testing.assert_allclose(b.v_WB,v,atol=1e-11)
        positions.append(b.p_WB)
    assert np.min(np.ptp(positions,axis=0))>.005

def test_filter_clock_rollback_and_missing_state_rejected():
    band=RecordedBandFilter();origin=IncrementalTranslation(packet_band(band),np.zeros(3))
    bad=packet_band(band);bad['filter_clock_s']=-.001
    with pytest.raises(ValueError,match='rollback'):origin.get(bad)
    with pytest.raises(ValueError,match='filter state'):IncrementalTranslation({},np.zeros(3))

def test_quintic_handover_matches_previous_then_reaches_new_reference():
    old=np.array([.001,-.002,.13]);new=np.array([-.001,.001,.132]);h=TranslationHandover(old,new,10**9)
    np.testing.assert_allclose(h.apply(new,10**9),old,atol=1e-15)
    np.testing.assert_allclose(h.apply(new,2*10**9),new,atol=1e-15)
    assert np.linalg.norm(h.apply(new,10**9+10000)-old)<1e-12
    assert np.linalg.norm(h.apply(new,2*10**9-10000)-new)<1e-12

def test_switch_captures_actual_position_keeps_attitude_states_and_no_ik_jump():
    p,s=make_plan();p.target('initial_hold',0.)
    # Actual relative state can differ from the startup reference. Keep the
    # encoder-defined pose as measured; never substitute desired motion.
    s.u.r_BP_m+=np.array([.0006,-.0003,.0002])
    for k in range(30):s.now+=20_000_000;p.target('stabilize',7.4+k*.02)
    before_q=p.last_q.copy();before_pose=p.last_pose.copy();controller=p.controller
    s.now+=20_000_000;p.target('stabilize',8.)
    np.testing.assert_allclose(p.world_target_p,s.u.r_BP_m,atol=1e-12)
    np.testing.assert_allclose(p.target_request['requested_pose_m_rad'][:3],before_pose[:3],atol=1e-15)
    np.testing.assert_allclose(p.last_q,before_q,atol=1e-12)
    assert p.controller is controller and p.controller.last_ns==s.now
    assert 'ladrc_residual_rad' in p.control_diagnostics['legacy']
    np.testing.assert_allclose(p.control_diagnostics['base']['v_WB'],0,atol=1e-15)
    assert p.control_diagnostics['base_raw']==s.packet['base']

def test_stationary_input_over_both_modes_has_no_autonomous_motion():
    p,s=make_plan();p.target('initial_hold',0.);qs=[]
    for k in range(800):
        s.now+=20_000_000;p.target('stabilize',k*.02);qs.append(p.last_q.copy())
    assert np.max(np.ptp(qs,axis=0))<1e-10
    assert p.baseline_cycles==400 and p.full_cycles==400

def test_full_mode_payload_fits_native_ipc():
    from dataclasses import asdict
    p,s=make_plan();p.target('initial_hold',0.);s.now+=20_000_000;pose,q=p.target('stabilize',8.)
    cmd=dict(target_m=q.tolist(),target_steps=[1000]*6,target_pose_m_rad=pose.tolist(),attitude=p.control_diagnostics,
        target_request=p.target_request,pid_config=asdict(pid_config(p)))
    assert len(json.dumps(cmd).encode())<PACKET_MAX-1000

class DirectIK:
    """Only isolate the shaper dynamics; real IK covered by adapter tests."""
    def inverse_kinematics(self,pose):return np.r_[pose[:3],pose[:3]]+.05

def governor(kind):
    g=kind(np.full(6,.05));g.kin=DirectIK();return g

def test_old_step_overshoot_reproduced_and_new_governor_brakes():
    traces=[]
    for cls in [ReferenceGovernor,BrakingReferenceGovernor]:
        g=governor(cls);trace=[]
        for _ in range(200):trace.append(g.update(np.full(3,.001),np.eye(3),.02)['q'][0])
        traces.append(np.array(trace))
    assert traces[0].max()>.0512
    assert traces[1].max()<=.051+1e-12 and abs(traces[1][-1]-.051)<1e-10

def test_reversals_keep_existing_speed_acceleration_and_stroke_bounds():
    g=governor(BrakingReferenceGovernor);old=g.v.copy()
    for k in range(1000):
        target=.002*np.sin(k*.02*7);d=g.update(np.full(3,target),np.eye(3),.02)
        assert np.max(abs(d['qd']))<=g.vmax+1e-12
        assert np.max(abs((d['qd']-old)/.02))<=g.amax+1e-12
        assert np.all(d['q']>=g.low) and np.all(d['q']<=g.high);old=d['qd']
    with pytest.raises(ValueError,match='working range'):g.update(np.ones(3),np.eye(3),.02)
    with pytest.raises(ValueError,match='interval'):g.update(np.zeros(3),np.eye(3),0.)

def test_switch_at_nonzero_governor_speed_preserves_acceleration_bound():
    p,s=make_plan();p.target('initial_hold',0.);s.now+=20_000_000;p.target('stabilize',7.98)
    p.governor.v=np.array([.001,-.001,.001,-.001,.001,-.001]);old=p.governor.v.copy()
    s.now+=20_000_000;p.target('stabilize',8.)
    assert max(abs(p.governor.v-old))<=p.governor.amax*.02+1e-12

def test_static_noise_not_hard_zeroed_and_dynamic_signal_still_detected():
    rng=np.random.default_rng(72);band=RecordedBandFilter();origin=IncrementalTranslation(packet_band(band),np.zeros(3));values=[]
    for _ in range(2400):
        band.update(rng.normal(0,.003,3),.005);values.append(origin.get(packet_band(band)).p_WB)
    assert 0<np.max(np.abs(values))<.001
    prior=np.array(values[-1]);
    for k in range(600):band.update(np.array([.05*np.sin(k*.005*2*np.pi),0,0]),.005)
    assert np.linalg.norm(origin.get(packet_band(band)).p_WB-prior)>.0005
