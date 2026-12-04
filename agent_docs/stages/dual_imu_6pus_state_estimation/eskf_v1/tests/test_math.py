import sys
from pathlib import Path
import numpy as np
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from reuse import exp,log,hat,left_jacobian,quat_to_rot_matrix,quat_normalize
from model import (Extrinsics,State,EndpointESKF,Noise,linearize,inject,nominal_step,
    pose,pose_H,mechanical,discretize)


def extrinsics():return Extrinsics(exp([.1,-.2,.3]),exp([-.2,.1,.1]),np.array([.01,-.02,.01]),np.array([-.01,.01,.015]),'synthetic_known')
def state():return State(np.array([.01,.02,.14]),np.array([.03,-.02,.01]),exp([.03,.02,-.04]))
def raw(e):return dict(gB=e.C_B_IB.T@np.array([.12,-.07,.04]),gP=e.C_P_IP.T@np.array([-.05,.08,.1]),aB=e.C_B_IB.T@np.array([.3,.1,9.8]),aP=e.C_P_IP.T@np.array([.2,-.1,9.7]))
def difference(a,b):return np.r_[a.d-b.d,a.w-b.w,log(a.R@b.R.T),a.bgB-b.bgB,a.bgP-b.bgP,a.baB-b.baB,a.baP-b.baP]


def test_so3_and_quaternion_direction():
    r=exp([.2,-.1,.3]);np.testing.assert_allclose(exp(log(r)),r,atol=1e-12)
    np.testing.assert_allclose(quat_to_rot_matrix([0,0,np.sin(.2),np.cos(.2)]),exp([0,0,.4]),atol=1e-12)
    with pytest.raises(ValueError):quat_normalize([0,0,0,0])
    np.testing.assert_allclose(exp(log(exp([np.pi-1e-7,0,0]))),exp([np.pi-1e-7,0,0]),atol=1e-8)


def test_missing_extrinsics_cannot_enable_full_inertial():
    with pytest.raises(ValueError):Extrinsics(None,np.eye(3),[0,0,0],[0,0,0],'measured')
    with pytest.raises(ValueError):Extrinsics(np.eye(3),np.eye(3),[0,0,0],[0,0,0],'candidate')


def test_F_against_independent_perturbed_propagation():
    s=state();e=extrinsics();u=raw(e);F,G=linearize(s,e,u);dt=2e-5;eps=2e-5;J=np.zeros((21,21))
    base=s.copy();nominal_step(base,e,u,dt)
    for i in range(21):
        d=np.zeros(21);d[i]=eps;a=s.copy();b=s.copy();inject(a,d);inject(b,-d)
        nominal_step(a,e,u,dt);nominal_step(b,e,u,dt)
        J[:,i]=(difference(a,base)-difference(b,base))/(2*eps)
    np.testing.assert_allclose((J-np.eye(21))/dt,F,atol=.003,rtol=.002)
    L=G@Noise().matrix()@G.T
    assert np.linalg.norm(L[:3,6:9])>0 # shared Base gyro noise cross-correlation


def test_pose_and_velocity_output_jacobians():
    s=state();e=extrinsics();u=raw(e);H=pose_H(s,e);p,R=pose(s,e);*_,J=mechanical(s,e,u)
    observed=np.zeros((6,21));outJ=np.zeros((12,21));v0=mechanical(s,e,u)
    eps=1e-6
    for i in range(21):
        d=np.zeros(21);d[i]=eps;a=s.copy();inject(a,d);pa,Ra=pose(a,e)
        observed[:,i]=np.r_[pa-p,log(Ra@R.T)]/eps
        oo=mechanical(a,e,u);outJ[:,i]=np.r_[oo[0]-v0[0],log(oo[1]@v0[1].T),oo[2]-v0[2],oo[3]-v0[3]]/eps
    np.testing.assert_allclose(H,observed,atol=1e-7)
    np.testing.assert_allclose(J,outJ,atol=1e-6)


def test_left_reset_jacobian_sign():
    a=np.array([.1,-.15,.2]);eps=1e-7;J=np.column_stack([log(exp(a+np.eye(3)[i]*eps)@exp(-a))/eps for i in range(3)])
    np.testing.assert_allclose(J,left_jacobian(a),atol=1e-8)


def test_common_rotation_transport_and_lever_arms():
    e=extrinsics();p=np.array([.01,.02,.13]);b=np.array([0,0,.4]);d=p+e.l_P_m-e.l_B_m
    s=State(d,np.cross(b,d),np.eye(3));f=np.array([0.,0.,9.80665])
    u=dict(gB=e.C_B_IB.T@b,gP=e.C_P_IP.T@b,aB=e.C_B_IB.T@f,aP=e.C_P_IP.T@(f+np.cross(b,np.cross(b,d))))
    m=EndpointESKF(s,e,Noise())
    for _ in range(200):m.predict(u,.005)
    pp,rr,v,w,C=m.output(u)
    np.testing.assert_allclose(pp,p,atol=2e-8);np.testing.assert_allclose(v,0,atol=2e-8);np.testing.assert_allclose(w,0,atol=1e-12)


def test_covariance_psd_fk_update_outlier_and_missing():
    e=extrinsics();m=EndpointESKF(state(),e,Noise());u=raw(e);p,R=pose(m.state,e)
    for i in range(100):
        m.predict(u,.005)
        if i%4==0:m.update(p,R,np.diag([1e-7]*3+[1e-5]*3))
        assert np.linalg.eigvalsh(m.P).min()>0
    before=m.P.copy();a=m.update(p+1.,R,np.eye(6)*1e-8);assert not a['accepted'];np.testing.assert_array_equal(before,m.P)
    before=np.trace(m.P);m.predict_missing(.02);assert np.trace(m.P)>before


def test_bias_observable_difference_not_individual_static_bias():
    e=Extrinsics(np.eye(3),np.eye(3),[0,0,0],[0,0,0],'synthetic_known')
    s=State(np.array([0.,0.,.1326]),np.zeros(3),np.eye(3));m=EndpointESKF(s,e,Noise())
    u=dict(gB=np.zeros(3),gP=np.array([0.,0.,.005]),aB=np.array([0.,0.,9.8]),aP=np.array([0.,0.,9.8]))
    for i in range(1000):
        m.predict(u,.005)
        if i%4==0:m.update(np.array([0.,0.,.1326]),np.eye(3),np.diag([1e-7]*3+[1e-7]*3))
    assert abs((m.state.bgP-m.state.bgB)[2]-.005)<.0002


def test_gyro_only_frame_keeps_rotation_without_false_free_fall():
    e=Extrinsics(np.eye(3),np.eye(3),[0,0,0],[0,0,0],'synthetic_known')
    s=State(np.array([0.,0.,.1326]),np.zeros(3),np.eye(3));m=EndpointESKF(s,e,Noise())
    raw=dict(gB=np.zeros(3),gP=np.array([0.,0.,.2]),aB=np.array([0.,0.,9.8]),aP=None)
    initial=np.trace(m.P[3:6,3:6]);m.predict_gyro_only(raw,.005)
    p,R,v,w,C=m.output(raw)
    np.testing.assert_allclose(R,exp([0,0,.001]),atol=1e-12)
    np.testing.assert_allclose(p,[0,0,.1326],atol=1e-12)
    assert np.trace(m.P[3:6,3:6])>initial
    assert np.isfinite(v).all() and np.isfinite(C).all()
