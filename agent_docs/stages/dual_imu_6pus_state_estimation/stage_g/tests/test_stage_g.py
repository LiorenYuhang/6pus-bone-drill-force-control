import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from bootstrap import *
import numpy as np
from scipy.spatial.transform import Rotation
from pus6_force_control.dual_imu_attitude import PositionLadrcAttitude,load_attitude_parameters
from g_attitude import MeasuredMountAttitude
from g_translation import DualTranslation,TranslationOrigin
from g_reference import AttitudePriorityReference,CommonPathStop
from reference import CoordinatedReference,TaskSpaceStop
from reuse_c import bundle


def params():return load_attitude_parameters(ROOT/'bone_ws/src/pus6_force_control/config/mode3_dual_imu.yaml')
def sample(t,qb=None,qp=None):return dict(sample_ns=round(t*1e9),now_ns=round(t*1e9),base_q_xyzw=[0,0,0,1] if qb is None else qb,platform_q_xyzw=[0,0,0,1] if qp is None else qp)
def base(g):return dict(stage_g_translation=g,R_WB=np.eye(3).tolist(),omega_B=[0,0,0])
def origin(g):return TranslationOrigin(base(g),[0]*3,[0]*3,[1e-5]*3,[1e-5]*3,400)


def test_native_attitude_exact_equivalence_with_original_mounts():
    C=Rotation.from_euler('z',90,degrees=True).as_matrix();cal=dict(C_B_IB=C,C_P_IP=C)
    old=PositionLadrcAttitude(params());new=MeasuredMountAttitude(params(),cal);pose=[0,0,.1326,0,0,0]
    old.capture(pose,sample(0));new.capture(pose,sample(0))
    for j in range(1,120):
        s=sample(j*.02,Rotation.from_rotvec([.03*np.sin(j*.03),.02*np.cos(j*.04),.01*np.sin(j*.05)]).as_quat(),Rotation.from_rotvec([.002*np.sin(j*.03),0,.001*np.cos(j*.05)]).as_quat())
        a,da=old.update(s);b,db=new.update(s)
        assert np.allclose(a,b,atol=1e-12)
        assert np.allclose(da['ladrc_residual_rad'],db['ladrc_residual_rad'],atol=1e-12)


def test_measured_mount_feedforward_has_correct_mixed_rotation_direction():
    cal=bundle();m=MeasuredMountAttitude(params(),cal);m.capture([0,0,.1326,0,0,0],sample(0))
    R=Rotation.from_euler('xyz',[.12,-.08,.06]).as_matrix();C=np.array(cal['C_B_IB'])
    target,d=m.update(sample(.02,Rotation.from_matrix(C.T@R@C).as_quat()))
    assert np.allclose(R@Rotation.from_euler('xyz',target[3:]).as_matrix(),np.eye(3),atol=1e-10)
    assert np.allclose(d['platform_error_world_rad'],0,atol=1e-10)


def test_dual_translation_static_no_invented_motion():
    f=DualTranslation();g=f.step(1_000_000_000,[0]*3,[0]*3,[0,0,.13],[0]*3);o=origin(g)
    for j in range(1,501):
        g=f.step(1_000_000_000+j*5_000_000,[0]*3,[0]*3,[0,0,.13],[0]*3);b=o.get(base(g))
    assert np.linalg.norm(b.p_WB)<1e-12 and np.linalg.norm(b.v_WB)<1e-12
    assert o.last_diagnostics['position_absolute_observable'] is False


def test_platform_motion_does_not_become_false_base_motion():
    # The sinusoid has nonzero acceleration at t=0; supply that actual endpoint
    # sample, rather than silently giving the integrator a contradictory zero.
    f=DualTranslation();g=f.step(1_000_000_000,[0]*3,[.005*(2*np.pi*.5)**2,0,0],[0,0,.13],[0]*3);o=origin(g);maximum=0
    for j in range(1,2001):
        t=j*.005;w=2*np.pi*.5;p=.005*(1-np.cos(w*t));v=.005*w*np.sin(w*t);a=.005*w*w*np.cos(w*t)
        g=f.step(1_000_000_000+j*5_000_000,[0]*3,[a,0,0],[p,0,.13],[v,0,0]);b=o.get(base(g));maximum=max(maximum,abs(b.p_WB[0]))
    assert maximum<.00025 # finite causal ZOH error, not a zero-output override
    assert abs(g['P_state'][1][0])>.0001


def test_finite_band_estimate_has_documented_phase_and_bounded_stop():
    f=DualTranslation(.06);g=f.step(1_000_000_000,[0]*3,[0]*3,[0,0,.13],[0]*3);o=origin(g);observed=[]
    for j in range(1,6001):
        t=j*.005;u=np.clip(t/2,0,1);p=.005*u**3*(10-15*u+6*u*u)
        v=.005*(30*u*u-60*u**3+30*u**4)/2 if t<2 else 0
        a=.005*(60*u-180*u*u+120*u**3)/4 if t<2 else 0
        g=f.step(1_000_000_000+j*5_000_000,[a,0,0],[0]*3,[-p,0,.13],[-v,0,0]);b=o.get(base(g));observed.append(b.p_WB[0])
    assert np.max(abs(np.array(observed)))<.006
    assert abs(observed[-1])<.0001 # explicit finite-band washout, no zero overrides
    assert o.last_diagnostics['position_leak'] is True
    for freq in [.15,.25,.5,1.]:
        H=(1j*freq/(.06+1j*freq))**3
        assert H.real>0 # old sign crossover .216Hz; new .104Hz
    assert np.trace(np.array(o.last_diagnostics['covariance_p_v_conditional']))>0


def test_activation_origin_is_continuous_with_nonzero_geometry_velocity():
    f=DualTranslation();g=f.step(1_000_000_000,[0]*3,[0]*3,[.002,0,.13],[.001,0,0]);o=origin(g);b=o.get(base(g))
    assert np.linalg.norm(b.p_WB)<1e-12 and np.linalg.norm(b.v_WB)<1e-12


def test_invalid_source_time_is_rejected():
    f=DualTranslation();f.step(1_000_000_000,[0]*3,[0]*3,[0,0,.13],[0]*3)
    import pytest
    with pytest.raises(ValueError):f.step(999_000_000,[0]*3,[0]*3,[0,0,.13],[0]*3)


def test_XYZ_demand_never_changes_feasible_constant_attitude():
    g=AttitudePriorityReference(np.full(6,.05));g.budget_ns=1_000_000_000;p=g.p.copy();R=g.R.copy()
    for j in range(150):
        d=g.update(p+[.006*np.sin(j*.04),.004*np.cos(j*.05),.001*np.sin(j*.06)],R,.02)
        assert np.linalg.norm(Rotation.from_matrix(g.R@R.T).as_rotvec())<1e-7
        assert max(abs(d['qd']))<=g.vmax+1e-9 and max(abs(d['qdd']))<=g.amax+1e-7


def test_no_extra_error_timescale_slows_attitude_progress():
    old=CoordinatedReference(np.full(6,.05));g=AttitudePriorityReference(np.full(6,.05));g.budget_ns=1_000_000_000
    p=g.p.copy();R=Rotation.from_euler('xyz',[.04,.02,.015]).as_matrix();err_old=[];err_new=[]
    for _ in range(45):
        old.update(p,R,.02);g.update(p,R,.02)
        err_old.append(np.linalg.norm(Rotation.from_matrix(old.R@R.T).as_rotvec()));err_new.append(np.linalg.norm(Rotation.from_matrix(g.R@R.T).as_rotvec()))
    assert np.mean(err_new)<np.mean(err_old)


def test_irregular_interval_runout_retains_original_acceleration_bound():
    g=AttitudePriorityReference(np.full(6,.05));g.budget_ns=1_000_000_000;p=g.p.copy()
    for j in range(60):g.update(p+[.001*np.sin(j*.02),.001*np.cos(j*.02),0],Rotation.from_euler('xyz',[.015*np.sin(j*.02),0,0]).as_matrix(),.02)
    stop=CommonPathStop(g)
    complete=False
    for j in range(250):
        dt=[.031,.009,.02,.019,.021][j%5];d=stop.update(dt)
        assert max(abs(d['qd']))<=g.vmax+1e-9 and max(abs(d['qdd']))<=g.amax+1e-7
        if max(abs(d['qd']))<5e-5:complete=True;break
    assert complete

def test_nonzero_static_specific_force_reference_is_not_motion():
    f=DualTranslation();aa=np.array([.03,-.02,.01]);ap=np.array([-.05,.01,-.02]);g=None
    for j in range(401):g=f.step(1_000_000_000+j*5_000_000,aa,ap,[0,0,.13],[0]*3)
    o=TranslationOrigin(base(g),aa,ap,[1e-5]*3,[1e-5]*3,400)
    for j in range(401,2001):g=f.step(1_000_000_000+j*5_000_000,aa,ap,[0,0,.13],[0]*3)
    b=o.get(base(g));assert max(abs(b.p_WB))<1e-12 and max(abs(b.v_WB))<1e-12


def test_filter_exact_transition_matches_augmented_matrix_exponential():
    from scipy.linalg import expm
    from g_translation import transitions
    rate=2*np.pi*.08;A=np.array([[-rate,0,0],[-1,-rate,0],[0,1,-rate]]);B=np.array([rate,1,0]);M=np.zeros((5,5));M[:3,:3]=A;M[:3,3]=B;M[3,4]=1
    for dt in [.005,.009,.031,.5,4.]:
        F,G,J=transitions(rate,dt);E=expm(M*dt)
        assert np.allclose(F,E[:3,:3],atol=1e-12)
        assert np.allclose(G,E[:3,3],atol=1e-12)
        assert np.allclose(J,E[:3,4],atol=1e-12)


def test_causal_slots_reject_future_and_partial_current_message():
    from data import Slots
    s=Slots();raw=dict(angular_velocity=dict(x=1.,y=2.,z=3.),angular_velocity_covariance=[0.]*9,linear_acceleration=dict(x=1.,y=2.,z=3.),linear_acceleration_covariance=[0.]*9)
    r=dict(raw=raw,monotonic_ns=2_000_000_000,sequence=1)
    s.ingest('B',r);assert s.sample(1_999_999_999)[0]['gB'] is None
    assert s.sample(2_000_000_001)[0]['gB'] is not None
    raw=dict(raw,angular_velocity_covariance=[-1.]+[0.]*8);s.ingest('B',dict(r,raw=raw,sequence=2,monotonic_ns=2_005_000_000))
    assert s.sample(2_005_000_001)[0]['gB'] is None
    assert s.sample(2_005_000_001)[0]['aB'] is not None


def test_conditional_covariance_is_symmetric_PSD():
    f=DualTranslation();g=f.step(1_000_000_000,[0]*3,[0]*3,[0,0,.13],[0]*3);o=origin(g)
    for j in range(1,251):
        g=f.step(1_000_000_000+j*5_000_000,[.001*np.sin(j*.01),0,0],[0]*3,[0,0,.13],[0]*3);o.get(base(g))
        C=np.array(o.last_diagnostics['covariance_p_v_conditional']);assert np.allclose(C,C.T,atol=1e-12) and np.min(np.linalg.eigvalsh(C))>=-1e-12

def test_partial_dual_acceleration_is_prediction_not_carried_forward_observation():
    f=DualTranslation();g=f.step(1_000_000_000,[.1,0,0],[.1,0,0],[0,0,.13],[0]*3);o=origin(g)
    for j in range(1,25):g=f.step(1_000_000_000+j*5_000_000,[.1,0,0],None,[0,0,.13],[0]*3)
    assert g['a_P_W'] is None and g['current_acceleration_valid']==[True,False]
    assert g['missing_prediction_counts'][1]==24
    assert np.trace(np.array(g['P_cov']).sum(axis=0))>0
    assert np.isfinite(o.get(base(g)).p_WB).all()


def test_long_data_gap_is_explicit_missing_input_model_not_interpolation():
    f=DualTranslation();g=f.step(1_000_000_000,[0]*3,[0]*3,[0,0,.13],[0]*3);o=origin(g)
    g=f.step(1_160_000_000,[10,0,0],[10,0,0],[0,0,.13],[0]*3);b=o.get(base(g))
    assert len(g['input_gaps'])==1
    assert g['B_state']==[[0.]*3]*3 # new acceleration was NOT filled over the missing 160ms
    assert np.linalg.norm(b.p_WB)<1e-12
    assert o.last_diagnostics['post_origin_missing_propagation'] is True

def test_measured_mount_metadata_preserves_original_raw_reference_quaternions():
    s=sample(0,Rotation.from_euler('xyz',[.1,.2,.3]).as_quat(),Rotation.from_euler('xyz',[-.1,.1,-.2]).as_quat())
    m=MeasuredMountAttitude(params(),bundle());m.capture([0,0,.1326,0,0,0],s)
    assert np.allclose(m.reference['sample']['base_q_xyzw'],s['base_q_xyzw'])
    assert np.allclose(m.reference['sample']['platform_q_xyzw'],s['platform_q_xyzw'])
    assert np.allclose(m.diagnostics['imu']['base_q_xyzw'],s['base_q_xyzw'])
    assert not np.allclose(m.qb0,s['base_q_xyzw']) # private mapped reference retained
