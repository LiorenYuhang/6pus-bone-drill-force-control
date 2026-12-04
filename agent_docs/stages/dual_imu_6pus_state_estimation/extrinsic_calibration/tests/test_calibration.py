import sys
from pathlib import Path
import numpy as np
import pytest
from scipy.spatial.transform import Rotation
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from common import exp,log,compose_base,transform
from continuous import PoseSpline,jr_and_derivative,lever_matrix
from synthetic import stage_a_data,stage_b_data,TruthMotion
from stage_a import fit as fit_a
from stage_b import fit as fit_b,derive_base_uncertainty,shared_continuous
from trajectory import offset,SPEC,predict


def test_se3_chain():
    A=transform(exp([.1,-.2,.3]),[.02,-.01,.04]);BP=transform(exp([-.2,.1,.1]),[.001,.002,.13]);B=transform(exp([.3,-.1,.2]),[.03,-.02,.01])
    relative=np.linalg.inv(B)@BP@A
    np.testing.assert_allclose(compose_base(A,BP,relative),B,atol=1e-12)


def test_continuous_so3_derivatives_and_lever():
    truth=TruthMotion(seconds=10.);t=np.arange(0,10,.02);m=truth(t);s=PoseSpline(t,m['p'],m['R'],knot_s=.12);q=np.arange(.5,9,.005);f=s(q);actual=truth(q)
    assert np.max(np.linalg.norm(f['omega']-actual['omega'],axis=1))<.001
    assert np.sqrt(np.mean((f['alpha']-actual['alpha'])**2))<.003
    r=np.array([.02,-.04,.05]);A=lever_matrix(f['omega'],f['alpha'])
    expected=np.cross(f['alpha'],r)+np.cross(f['omega'],np.cross(f['omega'],r))
    np.testing.assert_allclose(A@r,expected,atol=1e-14)
    with pytest.raises(ValueError):s([-1.])


def test_right_jacobian_derivative():
    for r in [np.array([.1,-.2,.3]),np.array([1e-7,-2e-7,3e-7])]:
        rd=np.array([.3,-.1,.2]);J,Jd=jr_and_derivative(r,rd);eps=1e-5
        numerical=(jr_and_derivative(r+eps*rd,rd)[0]-jr_and_derivative(r-eps*rd,rd)[0])/(2*eps)
        np.testing.assert_allclose(Jd,numerical,atol=1e-8)


def test_stage_a_joint_identification():
    motion,g,a,x=stage_a_data();r,_=fit_a(motion,g,a);z=r['parameters']
    assert r['information']['rank']==16 and r['T_P_IP'] is not None
    assert np.linalg.norm(log(exp(z[:3])@exp(x[:3]).T))<np.deg2rad(.08)
    assert np.linalg.norm(z[3:6]-x[3:6])<.0006
    assert abs(z[15]-x[15])<.0003
    assert np.linalg.norm(z[6:9]-x[6:9])<.0002
    assert np.linalg.norm(z[9:12]-x[9:12])<.008
    assert r['metrics']['validation_accel']['vector_rmse']<.006
    assert np.linalg.eigvalsh(r['information']['covariance']).min()>0


def test_static_degeneracy_not_fake_installation():
    motion,g,a,_=stage_a_data(degenerate=True);r,_=fit_a(motion,g,a)
    assert r['information']['rank']<16
    assert r['T_P_IP'] is None and r['l_P_m'] is None
    assert r['effective_host_offset_P_to_FK_s'] is None


def test_stage_b_anchored_joint_identification():
    channels,truth=stage_b_data();_,_,_,xa=stage_a_data()
    anchor=dict(gyro_bias_P=truth['bgP'],accel_bias_P=truth['baP'],parameters=xa,
        T_P_IP=transform(exp(xa[:3]),xa[3:6]),effective_host_offset_P_to_FK_s=xa[15],
        information=dict(covariance=np.diag(np.r_[[1e-6]*3,[1e-7]*3,[1e-8]*3,[1e-6]*3,[1e-6]*3,1e-8])))
    r,_=fit_b(*channels,anchor=anchor);z=r['parameters']
    assert r['information']['rank']==13
    assert np.linalg.norm(log(exp(z[:3])@truth['C'].T))<np.deg2rad(.08)
    assert np.linalg.norm(z[3:6]-truth['r'])<.001
    assert abs(z[12]-truth['offset'])<.0004
    assert np.linalg.norm(z[6:9]-truth['bgB'])<.0004
    assert np.linalg.norm(z[9:12]-truth['baB'])<.008
    assert np.asarray(r['cross_covariance_A_B']).shape==(16,13)
    assert np.all(np.diag(r['covariance_including_A_bias_prior'])>=np.diag(r['information']['covariance']))
    anchor['information']['covariance']=anchor['information']['covariance'].tolist()  # JSON-loaded real anchor
    base=derive_base_uncertainty(anchor,r,transform(np.eye(3),[0.,0.,.133]))
    assert np.asarray(base['covariance']).shape==(7,7)
    assert np.linalg.eigvalsh(base['covariance']).min()>-1e-12
    assert abs(base['effective_host_offset_B_to_FK_s']-(xa[15]-z[12]))<1e-14


def test_stage_b_relative_bias_gauge():
    channels,truth=stage_b_data();r,_=fit_b(*channels,static_bgB=truth['bgB'])
    assert r['accel_bias_B'] is None and r['accel_bias_P'] is None
    assert np.linalg.norm(r['relative_accel_bias_combination']-(truth['C']@truth['baP']-truth['baB']))<.008
    with pytest.raises(ValueError):fit_b(*channels)


def test_trajectory_smooth_six_dof_no_home():
    np.testing.assert_array_equal(offset([0.,1.,99.,100.]),np.zeros((4,6)))
    for edge in [5.,95.]:
        h=1e-5;v=(offset(edge+h)-offset(edge-h))/(2*h);assert np.max(np.abs(v))<1e-8
    assert np.all(np.ptp(offset(np.arange(0,100,.02)),axis=0)>0)
    report,_=predict([1000]*6,dict(SPEC,duration_s=30.),dt=.02)
    assert report['stroke_pass'] and report['all_six_axes_excited']
    assert not report['ball_mechanical_clearance_verified']


def test_partial_channels_are_independent():
    from common import rows_channel
    rows=[]
    for t,kind in [(10,'angular_velocity'),(20,'linear_acceleration')]:
        row=dict(monotonic_ns=t,raw={})
        for name in ['angular_velocity','linear_acceleration']:
            row['raw'][name]=dict(x=1,y=2,z=3);row['raw'][name+'_covariance']=[0.]*9 if name==kind else [-1.]+[0.]*8
        rows.append(row)
    g=rows_channel(rows,'angular_velocity',10);a=rows_channel(rows,'linear_acceleration',10)
    assert len(g[0])==len(a[0])==1 and g[0][0]==0 and a[0][0]>0


def test_missing_reference_imu_block_not_smoothed_over():
    t=np.arange(0,20,.005);y=np.zeros((len(t),3));ok=(t<8)|(t>9)
    channels,support=shared_continuous([(t,y),(t[ok],y[ok]),(t,y),(t,y)])
    assert support['start_s']>=9 and support['end_s']>19
    assert all(pair[0][0]>9 for pair in channels)
