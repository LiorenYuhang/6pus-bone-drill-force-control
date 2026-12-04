import sys,copy
from pathlib import Path
import numpy as np
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from reuse_c import *
from estimation import CausalLine,GeometryStream,MechanicalObserver
from control import *

def geo(p,v=None):
    return dict(p=np.array(p,float),v=np.zeros(3) if v is None else np.array(v),R=np.eye(3),omega=np.zeros(3),covariance=np.eye(12)*1e-6)
def raw_zero(b):
    return dict(gB=np.array(b['biases']['gyro_bias_B']),gP=np.array(b['biases']['gyro_bias_P']),
        aB=np.array(b['C_B_IB']).T@np.array([0.,0.,9.80665])+b['biases']['accel_bias_B'],aP=np.array(b['C_P_IP']).T@np.array([0.,0.,9.80665])+b['biases']['accel_bias_P'])

def test_causal_linear_velocity_and_no_future_or_gap_bridge():
    f=CausalLine()
    for t in np.arange(0,.22,.02):f.push(t,.05+.003*t)
    p,v,*_=f.at(.205);assert abs(v-.003)<1e-12 and abs(p-(.05+.003*.205))<1e-12
    assert f.at(.1) is None and f.at(.4) is None
    assert not f.push(.1,100.)
    f.push(.5,.1);assert f.at(.5) is None

def test_ten_hz_static_is_supported_with_recorded_longer_span():
    f=CausalLine()
    for t in [0.,.1,.2]:f.push(t,.05)
    r=f.at(.21);assert r is not None and r[-1]==.2 and abs(r[1])<1e-12

@pytest.mark.parametrize('velocity',[.00004,-.00004,.001,-.001])
def test_quantized_slow_motion_not_forced_zero(velocity):
    f=CausalLine(.1)
    estimates=[]
    for t in np.arange(0,3,.02):
        f.push(t,.05+round(velocity*t/25e-6)*25e-6)
        r=f.at(t)
        if r is not None:estimates.append(r[1])
    assert abs(np.mean(estimates)-velocity)<max(abs(velocity)*.3,1e-5)


def test_position_velocity_integrate_same_state():
    b=bundle();m=MechanicalObserver(b,accel_gain=0.);raw=raw_zero(b);old=None
    for t in np.arange(0,2,.005):
        g=geo([.001*t,0.,.1326],[.001,0.,0.]);m.advance(t,raw,dict(gB=t,gP=t),g)
        if old:
            lastp,lastv=old
            np.testing.assert_allclose((m.p-lastp)/.005,.5*(m.v+lastv),atol=1e-9)
        old=m.p.copy(),m.v.copy()
    assert abs(m.v[0]-.001)<1e-5


def test_missing_data_quality_and_covariance_not_false_observation():
    b=bundle();m=MechanicalObserver(b,accel_gain=0.);r=raw_zero(b);m.advance(0.,r,dict(gB=0.,gP=0.),geo([0,0,.1326]))
    m.advance(.01,dict(gB=None,gP=None,aB=None,aP=None),dict(gB=None,gP=None),None)
    u=m.unified(10000000,None,{},False);assert u.quality.value=='missing_propagation' and u.covariance is None
    assert not u.measurement_validity['world_translation']


def test_transport_and_world_velocity_composition():
    p=np.array([.02,-.01,.13]);R=exp([.1,.2,-.1]);v=np.array([.1,-.03,.02]);w=np.array([.2,.1,-.2]);RB=exp([.1,-.2,.3]);b=np.array([.3,-.2,.4]);vb=np.array([.2,.3,.1])
    u=UnifiedState(1,1,p,R,v,w,quality='normal');base=BaseReference(1,RB,np.array([1.,2.,3.]),vb,b,'external_reference');out=compose_world(u,base)
    h=1e-6;RB1=RB@exp(b*h);world1=base.p_WB+vb*h+RB1@(p+v*h)
    np.testing.assert_allclose((world1-out['p_WP'])/h,out['v_WP'],atol=1e-6)
    np.testing.assert_allclose(out['omega_WP_W_rad_s'],RB@(b+w))
    from state_io import from_archive
    archive=dict(stamp_ns=[1],publish_stamp_ns=[2],p=[p],q_xyzw=[Rotation.from_matrix(R).as_quat()],v=[v],omega=[w],covariance=[np.eye(12)],quality=['normal'],data_age_ms=[[0,1,0,1,2]],measurement_validity=[[True,True,False]])
    recovered=from_archive(archive,0);np.testing.assert_allclose(compose_world(recovered,base)['v_WP'],out['v_WP'])
    assert recovered.publish_stamp==2 and not recovered.measurement_validity['world_translation']
    target=desired_relative(out['p_WP'],out['R_WP'],base)
    np.testing.assert_allclose(target[0],p);np.testing.assert_allclose(target[1],R)
    with pytest.raises(ValueError):desired_relative(p,R,BaseReference(1,RB))


def test_governor_joint_speed_acceleration_and_reachability():
    kin=Analytical6PusKinematicsBaseline().kin;q=np.array(kin.geometry_config.operating_home_stroke_m);f=kin.forward_kinematics_with_metrics(q);g=ReferenceGovernor(q,kin);last=np.zeros(6)
    for _ in range(100):
        row=g.update(np.array(f.position_m)+[.001,0,.0005],np.array(f.rotation_matrix),.02)
        assert np.max(abs(row['qd']))<=g.vmax+1e-12
        assert np.max(abs(row['qd']-last))/.02<=g.amax+1e-12
        last=row['qd']
    with pytest.raises(ValueError):g.update(np.array(f.position_m)+[0,0,1.],np.eye(3),.02)


def test_band_filter_bias_rejection_not_absolute_world_claim():
    m=BandLimitedTranslation()
    for _ in range(20000):p,v=m.update([.02,0,0],.005)
    assert np.linalg.norm(p)<1e-10 and np.linalg.norm(v)<1e-10


def test_taskspace_residual_is_not_motor_force():
    u=UnifiedState(1,1,np.array([0.,0.,.1326]),np.eye(3),np.zeros(3),np.zeros(3),quality='normal');base=BaseReference(1,np.eye(3),np.zeros(3),np.zeros(3),np.zeros(3),'external_reference')
    c=TaskPD();p,R=c.reference(u.r_BP_m,u.R_BP,base,u)
    np.testing.assert_allclose(p,u.r_BP_m);np.testing.assert_allclose(R,np.eye(3))
    with pytest.raises(ValueError):c.reference(p,R,base,u,np.ones(6))


def test_geometry_async_rx_and_fault_are_explicit():
    import yaml
    kin=Analytical6PusKinematicsBaseline().kin;g=GeometryStream(yaml.safe_load(kin.geometry_config.path.read_text()))
    origin=100_000_000_000
    for i in range(8):
        stamp=origin+i*20_000_000
        row=dict(monotonic_ns=stamp,raw=dict(raw_steps=[1000]*6,per_axis_rx_done_monotonic_ns=[stamp-(5-k)*1_000_000 for k in range(6)],fault_codes=[0]*6))
        result=g.ingest(row,origin)
    assert result['scan_span_ms']==5 and not result['noncausal']
    np.testing.assert_allclose(result['q'],[.05]*6,atol=1e-12)
    np.testing.assert_allclose(result['v'],0,atol=1e-12)
    assert np.linalg.eigvalsh(result['covariance']).min()>0
    row['raw']['fault_codes'][3]=1
    assert g.ingest(row,origin) is None and g.at(.14) is None


def test_rigid_rotation_acceleration_equation_has_no_spurious_origin_acceleration():
    # Known constant rigid-body rotation about Base origin, no special zero-velocity rule.
    b=bundle();m=MechanicalObserver(b,accel_gain=1.);e=m.e;p=np.array([.002,-.001,.1326]);w=np.array([.3,-.2,.4]);f0=np.array([.2,-.1,9.8])
    for t in np.arange(0,.8,.005):
        fB=f0+np.cross(w,np.cross(w,e.l_B_m));fP=f0+np.cross(w,np.cross(w,p+e.l_P_m))
        raw=dict(gB=e.C_B_IB.T@w+b['biases']['gyro_bias_B'],gP=e.C_P_IP.T@w+b['biases']['gyro_bias_P'],aB=e.C_B_IB.T@fB+b['biases']['accel_bias_B'],aP=e.C_P_IP.T@fP+b['biases']['accel_bias_P'])
        m.advance(t,raw,dict(gB=t,gP=t),geo(p))
    assert np.linalg.norm(m.a_raw)<1e-8
    assert np.linalg.norm(m.v)<1e-9 and np.linalg.norm(m.p-p)<1e-10


def test_endpoint_transport_initialization_matches_mechanical_velocity():
    from initialization import endpoint_from_mechanical
    from model import mechanical
    b=bundle();e=extrinsics(b);raw=raw_zero(b);w=np.array([.3,-.2,.4]);R=exp([.1,-.2,.05]);p=np.array([.003,-.002,.133]);v=np.array([.002,.001,-.003])
    raw['gB']=e.C_B_IB.T@w+b['biases']['gyro_bias_B'];raw['gP']=e.C_P_IP.T@(R.T@w)+b['biases']['gyro_bias_P']
    state=endpoint_from_mechanical(p,R,v,raw,b);out=mechanical(state,e,raw)
    np.testing.assert_allclose(out[2],v,atol=1e-12)
    state.w[:]=0;assert np.linalg.norm(mechanical(state,e,raw)[2]-v)>.01


def test_visual_bridge_requires_mechanical_validity_and_two_actual_times():
    from interfaces import VisualReference
    from visual_bridge import base_from_visual
    bad=VisualReference(0.,1,None,None,validity=False);assert base_from_visual(bad) is None
    T=np.eye(4);T[2,3]=1.;P=T.copy();P[2,3]+=.13
    one=VisualReference(1.,1_000_000_000,T,P,validity=True)
    T2=T.copy();P2=P.copy();T2[0,3]+=.001;P2[0,3]+=.001
    two=VisualReference(1.02,1_020_000_000,T2,P2,validity=True)
    assert base_from_visual(one).v_WB is None
    np.testing.assert_allclose(base_from_visual(two,one).v_WB,[.05,0,0])


def test_effective_offset_buffer_never_uses_future_or_replaces_invalid_frame():
    from time_alignment import CausalEpochBuffer
    b=CausalEpochBuffer(offset_ns=-16_000_000)
    b.push(100_000_000,101_000_000,[1,2,3])
    assert b.at(84_000_000,100_000_000) is None
    r=b.at(84_000_000,101_000_000)
    assert r['mapped_stamp_ns']==84_000_000 and r['data_age_ns']==0
    b.push(105_000_000,106_000_000,None,valid=False)
    assert b.at(89_000_000,106_000_000)['value'] is None
    assert b.at(83_000_000,106_000_000) is None
    assert not b.at(130_000_000,140_000_000)['valid']
    with pytest.raises(ValueError):b.at(200_000_000,140_000_000)


def test_base_disturbance_removes_gravity_without_claiming_absolute_translation():
    from base_disturbance import BaseDisturbance
    b=bundle();m=BaseDisturbance(b,gravity_W_m_s2=[0,0,-9.80665]);r=raw_zero(b)
    assert m.update(1,None,r['gB'],r['aB']) is None
    for k in range(100):out=m.update(100_000_000_000+k*5_000_000,np.eye(3),r['gB'],r['aB'])
    assert out.translation_status=='band_limited' and np.linalg.norm(out.p_WB)<1e-12
    camera_basis=exp([np.pi/2,0,0]);m=BaseDisturbance(b,gravity_W_m_s2=camera_basis@np.array([0,0,-9.80665]))
    for k in range(100):out=m.update(100_000_000_000+k*5_000_000,camera_basis,r['gB'],r['aB'])
    assert np.linalg.norm(out.p_WB)<1e-12


def test_fk_failure_and_malformed_feedback_do_not_reuse_last_valid_geometry(monkeypatch):
    import yaml
    from types import SimpleNamespace
    kin=Analytical6PusKinematicsBaseline().kin;g=GeometryStream(yaml.safe_load(kin.geometry_config.path.read_text()))
    origin=100_000_000_000
    for k in range(8):
        stamp=origin+k*20_000_000;row=dict(monotonic_ns=stamp,raw=dict(raw_steps=[1000]*6,per_axis_rx_done_monotonic_ns=[stamp]*6))
        g.ingest(row,origin)
    assert g.latest is not None and g.at(.10) is None
    monkeypatch.setattr(g.baseline.kin,'forward_kinematics_with_metrics',lambda *args,**kw:SimpleNamespace(converged=False))
    row['monotonic_ns']+=20_000_000;row['raw']['per_axis_rx_done_monotonic_ns']=[row['monotonic_ns']]*6
    assert g.ingest(row,origin) is None and g.latest is None
    row['raw']['per_axis_rx_done_monotonic_ns']=None
    assert g.ingest(row,origin) is None and g.rejections[-1]['reason']=='malformed_axis_fields'
