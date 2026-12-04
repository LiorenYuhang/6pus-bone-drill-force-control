import sys,json
from pathlib import Path
import numpy as np
import pytest
from scipy.spatial.transform import Rotation
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import bootstrap21
from coordinator import DynamicCoordinator
from execution_model import fit,predict
from return_path import SmoothReturn
from g2_stop import CommonPathStop


def governor(**kw):return DynamicCoordinator(np.full(6,.05),rates=np.array([4.,2.,3.,3.,4.,5.]),**kw)


def check(g,d):
    assert max(abs(d['qd']))<=g.vmax+1e-9
    assert max(abs(d['qdd']))<=g.amax+1e-7
    assert np.all(g.q>=g.low) and np.all(g.q<=g.high)
    assert max(abs(g.ik(g.p,g.R)-g.q))<1e-12


def test_stationary_target_has_no_invented_motion():
    g=governor();p=g.p.copy();R=g.R.copy()
    for _ in range(40):check(g,g.update(p,R,.02))
    assert np.max(abs(g.p-p))<1e-12 and max(abs(g.v))<1e-12


def test_jacobian_respects_units_and_native_axis_order():
    g=governor();J=g.jacobian(g.p,g.R,g.q)
    eps=1e-7;numeric=[]
    for i in range(6):
        x=np.zeros(6);x[i]=eps
        numeric.append((g.ik(g.p+x[:3],Rotation.from_rotvec(x[3:]/g.lc).as_matrix()@g.R)-g.q)/eps)
    assert np.allclose(J,np.array(numeric).T,atol=2e-5)
    assert g.lc==.0275


@pytest.mark.parametrize('flags',[(1,0,0),(0,1,0),(0,0,1),(1,1,1)])
def test_cartesian_allocation_keeps_exact_pose_and_all_constraints(flags):
    g=governor(full_budget=flags[0],dynamic=flags[1],braking=flags[2]);p=g.p.copy()
    for i in range(100):
        dt=[.019,.021,.025,.015][i%4]
        g.observe(dict(q_m=g.q.tolist(),qd_m_s=g.v.tolist(),qdd_m_s2=[0]*6,axis_rx_ns=[i*20000000]*6,age_s=[.01]*6))
        d=g.update(p+np.array([.003*np.sin(i*.09),.002*np.sin(i*.05),.001*np.cos(i*.06)]),Rotation.from_euler('xyz',[.02*np.sin(i*.07),.01*np.cos(i*.04),.015*np.sin(i*.08)]).as_matrix(),dt)
        check(g,d);assert g.diagnostics['same_tick_attitude_seed_preserved']


def test_fixed_positive_closed_loop_model_recovers_known_time_constants():
    k=np.array([1.,2.,3.,4.,5.,6.]);q=np.full(6,.05);rows=[]
    for i in range(1000):
        u=.05+.004*np.sin(.03*i+np.arange(6));rows.append(dict(ns=1000000000+i*20000000,actual_positions_steps=(1000+(q-.05)/25e-6).tolist(),target_positions_steps=(1000+(u-.05)/25e-6).tolist()))
        q=predict(q,u,.02,k)
    m=fit(rows,16_000_000_000)
    assert np.allclose(m['rates_per_s'],k,rtol=.01)


def test_model_training_ignores_every_sample_after_cut():
    rows=[dict(ns=1000000000+i*20000000,actual_positions_steps=[1000+i*.1]*6,target_positions_steps=[1002+i*.1]*6) for i in range(100)]
    a=fit(rows,2_000_000_000)
    for r in rows[50:]:r['actual_positions_steps']=[1e8]*6
    b=fit(rows,2_000_000_000)
    assert a['rates_per_s']==b['rates_per_s']


def test_future_command_suffix_cannot_change_prefix():
    def run(sign):
        g=governor();p=g.p.copy();values=[]
        for i in range(90):
            command=p+np.array([.002*np.sin(i*.1) if i<50 else sign*.004,0,0])
            g.update(command,np.eye(3),.02);values.append(g.q.copy())
        return values
    assert np.array_equal(run(1)[:50],run(-1)[:50])


@pytest.mark.parametrize('periods',[[.02],[.031,.009,.019,.021],[.005,.035]])
def test_return_is_a_captured_pose_not_HOME_and_reaches_zero_derivatives(periods):
    g=governor();home=np.r_[g.p,Rotation.from_matrix(g.R).as_euler('xyz')]
    target=home.copy();target[:3]+=[.003,-.002,.001];target[3:]+=[.02,-.015,.01]
    path=SmoothReturn(g,target)
    for i in range(2000):
        d=path.update(periods[i%len(periods)]);check(g,d)
        if path.complete:break
    else:raise AssertionError('return did not complete')
    assert max(abs(g.p-target[:3]))<1e-12
    assert np.linalg.norm(Rotation.from_matrix(g.R@Rotation.from_euler('xyz',target[3:]).as_matrix().T).as_rotvec())<1e-12
    assert max(abs(d['qd']))<1e-12 and max(abs(d['qdd']))<1e-10
    assert max(abs(g.q-.05))>1e-5


def test_return_refuses_unbraked_entry_and_invalid_intervals():
    g=governor();g.v[:]=.001
    with pytest.raises(ValueError,match='braking'):SmoothReturn(g,np.r_[g.p,[0,0,0]])
    g.v[:]=0;path=SmoothReturn(g,np.r_[g.p,[0,0,0]])
    for dt in [0,-.01,.1,float('nan')]:
        with pytest.raises(ValueError):path.update(dt)


def test_native_G2_ID6_hold_failure_remains_failure():
    from pus6_force_control.z_position_motion import MotionConfig,hold_sample_settled
    assert not hold_sample_settled([0]*5+[2.368742720217142],[0]*6,.13,.13,MotionConfig())


def test_phase_match_obeys_model_pole_and_derivative_and_is_causal():
    from phase_match import PhaseMatch
    tau=.5;f=.4;w=2*np.pi*f;m=PhaseMatch(tau);t=np.arange(0,30,.005);position=[];velocity=[]
    for i,x in enumerate(t):
        p,v=m.step(1000000000+i*5000000,np.full(3,.003*np.sin(w*x)),np.full(3,.003*w*np.cos(w*x)))
        position.append(p[0]);velocity.append(v[0])
    select=t>20;X=np.c_[np.sin(w*t[select]),np.cos(w*t[select])]
    coefficients=np.linalg.lstsq(X,np.array(position)[select],rcond=None)[0]
    expected=.003/(1+1j*w*tau)
    assert np.allclose(coefficients,[expected.real,expected.imag],atol=2e-7)
    assert np.max(abs(np.array(velocity)[select]-(.003*np.sin(w*t[select])-np.array(position)[select])/tau))<1e-12
    with pytest.raises(ValueError):m.step(0,[0]*3,[0]*3)


def test_model_loader_is_not_shadowed_by_historical_dataset_loader():
    from adapter21 import load_execution_model,STAGE
    assert len(load_execution_model(STAGE/'execution_model.json')['rates_per_s'])==6


def test_phase_origin_preserves_coordinate_and_quality_contract():
    from phase_match import PhaseMatchedOrigin
    from control import BaseReference
    class Original:
        reference=np.zeros(3);last_diagnostics={}
        def get(self,b):return BaseReference(1000000000,np.eye(3),np.zeros(3),np.zeros(3),np.array([1.,2.,3.]),'band_limited')
    o=PhaseMatchedOrigin(Original(),.5);b=o.get({})
    assert b.translation_status=='band_limited' and np.array_equal(b.omega_B,[1.,2.,3.]) and np.array_equal(b.R_WB,np.eye(3))


def test_selected_XY_phase_match_does_not_disable_or_filter_Z_compensation():
    from phase_match import PhaseMatch
    m=PhaseMatch([.5,.5,0])
    for i in range(30):
        p=np.array([.001,.002,np.sin(i*.1)*.003]);v=np.array([0.,0.,np.cos(i*.1)*.015])
        pp,vv=m.step(1000000000+i*20000000,p,v)
        assert pp[2]==p[2] and vv[2]==v[2]


