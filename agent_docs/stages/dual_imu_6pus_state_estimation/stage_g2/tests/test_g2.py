import sys,copy,json
from pathlib import Path
import numpy as np
import pytest
from scipy.spatial.transform import Rotation
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import g2_bootstrap
from g2_translation import Transfer,DualTranslation,TranslationOrigin
from g2_reference import ResourceReference
from g2_stop import CommonPathStop
from g_reference import AttitudePriorityReference
sys.path.insert(0,str(g2_bootstrap.STAGE_G2.parent/'stage_g/tests'))
from test_common_stop_g1 import recorded_stop,step_checked

def base(g):return dict(stage_g_translation=g,R_WB=np.eye(3),omega_B=np.zeros(3))
def origin(g):return TranslationOrigin(base(g),np.zeros(3),np.zeros(3),np.full(3,1e-5),np.full(3,1e-5),400)

def test_equal_poles_reduce_to_G1_transition_and_matched_transfer():
    from g_translation import transitions
    m=Transfer(.08,.08)
    for dt in [1e-5,.005,.02,.031,.1,3.]:
        for a,b in zip(m.transition(dt),transitions(m.w,dt)):assert np.allclose(a,b,atol=2e-13)
    assert np.allclose(m.Ch,[-1.,-2*m.w,m.w*m.w])

def test_static_inputs_do_not_make_motion_and_covariance_is_finite():
    f=DualTranslation();g=f.step(1_000_000_000,np.zeros(3),np.zeros(3),[0,0,.13],[0]*3);o=origin(g)
    for j in range(1,1500):
        g=f.step(1_000_000_000+j*5_000_000,np.zeros(3),np.zeros(3),[0,0,.13],[0]*3);b=o.get(base(g))
    assert np.linalg.norm(b.p_WB)<1e-12 and np.linalg.norm(b.v_WB)<1e-12
    assert np.isfinite(o.last_diagnostics['covariance_p_v_conditional']).all()

@pytest.mark.parametrize('params',[(.03,.08,1.),(.08,.09,2**-.5)])
def test_platform_only_motion_does_not_invent_Base_displacement(params):
    f=DualTranslation(*params);g=f.step(1_000_000_000,np.zeros(3),[0,0,0],[0,0,.13],[0]*3);o=origin(g);maximum=0.
    for j in range(1,4001):
        t=j*.005;w=2*np.pi*.4;p=.003*(1-np.cos(w*t));v=.003*w*np.sin(w*t);a=.003*w*w*np.cos(w*t)
        g=f.step(1_000_000_000+j*5_000_000,np.zeros(3),[a,0,0],[p,0,.13],[v,0,0]);b=o.get(base(g));maximum=max(maximum,abs(b.p_WB[0]))
    assert maximum<.0002

def test_butterworth_candidate_matches_declared_transfer_and_is_stable():
    m=Transfer(.08,.09,2**-.5)
    assert max(np.linalg.eigvals(m.A).real)<0
    for f in [.02,.125,.25,1.,5.]:
        s=2j*np.pi*f;actual=m.C@np.linalg.solve(s*np.eye(3)-m.A,m.B)
        expected=s/((s+m.b)*(s*s+2*m.damping*m.w*s+m.w*m.w))
        assert abs(actual-expected)<1e-12

def test_missing_acceleration_is_marked_and_time_rollback_rejected():
    f=DualTranslation();f.step(1_000_000_000,[1,0,0],[0]*3,[0,0,.13],[0]*3)
    g=f.step(1_005_000_000,None,[0]*3,[0,0,.13],[0]*3)
    assert g['a_B_W'] is None and not g['current_acceleration_valid'][0] and g['missing_prediction_counts'][0]==1
    with pytest.raises(ValueError):f.step(1_005_000_000,[0]*3,[0]*3,[0,0,.13],[0]*3)

def test_future_suffix_does_not_change_filter_prefix():
    def run(sign):
        f=DualTranslation();xs=[]
        for j in range(100):
            a=np.sin(j*.04) if j<50 else sign*100.;g=f.step(1_000_000_000+j*5_000_000,[a]*3,[a]*3,[0,0,.13],[0]*3);xs.append(g['B_state'])
        return xs
    assert np.array_equal(run(1)[:50],run(-1)[:50])

@pytest.mark.parametrize('dt',[.001,.005,.019,.020,.021,.025,.026154531,.035])
def test_real_ID5_fast_braking_keeps_exact_IK_and_original_bounds(dt):
    g,old=recorded_stop(True);s=CommonPathStop.__new__(CommonPathStop);s.__dict__.update(old.__dict__)
    assert max(abs(s.fast_q(s.s+.5*dt)-s.at(s.s+.5*dt)[2]))<1e-13
    step_checked(g,s,dt)

@pytest.mark.parametrize('pattern',[[.02],[.031,.009,.019,.021],[.005,.035]])
def test_fast_common_stop_finishes_under_unequal_intervals(pattern):
    g,old=recorded_stop();s=CommonPathStop.__new__(CommonPathStop);s.__dict__.update(old.__dict__)
    for k in range(160):
        d,_=step_checked(g,s,pattern[k%len(pattern)])
        if max(abs(d['qd']))<=5e-5:break
    else:raise AssertionError('stop did not complete')

def test_axis_allocator_preserves_same_tick_attitude_priority_seed():
    g=ResourceReference(np.full(6,.05),condition=False);g.budget_ns=1_000_000_000;p0=g.p.copy()
    for k in range(80):
        old=AttitudePriorityReference(g.q.copy());old.p=g.p.copy();old.R=g.R.copy();old.v=g.v.copy();old.budget_ns=g.budget_ns
        p=p0+np.array([.006*np.sin(k*.08),.004*np.cos(k*.09),.002*np.sin(k*.05)])
        R=Rotation.from_euler('xyz',[.025*np.sin(k*.03),.018*np.cos(k*.04),.02*np.sin(k*.07)]).as_matrix()
        seed=old.update(p,R,.02);d=g.update(p,R,.02)
        assert np.allclose(g.R,old.R,atol=1e-12)
        assert max(abs(g.ik(g.p,g.R)-d['q']))<1e-12 and max(abs(d['qd']))<=g.vmax+1e-9 and max(abs(d['qdd']))<=g.amax+1e-7
        assert g.extra['max_joint_refinement_steps']<=1+1e-8

def test_capacity_conditioner_is_continuous_and_does_not_reverse_XYZ():
    g=ResourceReference(np.full(6,.05));g.budget_ns=1_000_000_000;g.attitude_p=g.p.copy();R=g.R.copy()
    for d in [0.,1e-9,.001,.02]:
        p=g.attitude_p+np.array([d,-d,d]);g.update(p,R,.02);x=np.array(g.extra['conditioned_request_m'])-g.attitude_p
        assert np.all(x*np.array([d,-d,d])>=0) and np.max(abs(x))<=max(d,1e-15)

def test_axis_allocation_is_exercised_on_translation_not_only_a_noop():
    g=ResourceReference(np.full(6,.05),condition=False);g.budget_ns=1_000_000_000;p=g.p.copy();R=g.R.copy();count=0
    for j in range(80):
        g.update(p+np.array([.004*np.sin(.05*j),.001*np.cos(.04*j),.002*np.sin(.06*j)]),R,.02)
        count+=g.extra['axis_allocation_used']
    assert count>0

def test_fast_search_exhaustion_keeps_original_G1_correctness_fallback(monkeypatch):
    import g2_stop
    g,old=recorded_stop(True);s=CommonPathStop.__new__(CommonPathStop);s.__dict__.update(old.__dict__)
    def exhausted(*args,**kwargs):raise ValueError('no verified common braking progress within original bounds')
    monkeypatch.setattr(g2_stop,'first_feasible_progress',exhausted)
    d,_=step_checked(g,s,.02)
    assert d['solver']['native_fallback_reason']

