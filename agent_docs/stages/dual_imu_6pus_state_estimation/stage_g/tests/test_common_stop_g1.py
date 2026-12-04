"""Recorded ID5 failure, exact path constraints and non-monotone regressions."""
import sys,json,time
from pathlib import Path
from functools import lru_cache
import numpy as np
import pytest
from scipy.spatial.transform import Rotation
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from bootstrap import *
from g_reference import AttitudePriorityReference,CommonPathStop
from g_stop_intervals import first_feasible_progress

SESSION=ROOT/'results/dual_imu_6pus_state_estimation/Stage_G_real_20261129_125841'

@lru_cache(maxsize=1)
def recorded_rows():
    rows=[json.loads(l) for l in (SESSION/'control/parent_reference_details.jsonl').open()]
    before=next(r for r in reversed(rows) if r['target_request']['phase']=='stabilize')
    return before,[r for r in rows if r['target_request']['phase']=='runout']


def recorded_stop(last_saved=False):
    before,stops=recorded_rows();pose=np.array(stops[0]['attitude']['runout']['incoming_pose']);q=np.array(before['target_m'])
    g=AttitudePriorityReference(q);g.p=pose[:3].copy();g.R=Rotation.from_euler('xyz',pose[3:]).as_matrix();g.v=np.array(before['attitude']['reference_velocity_m_s'])
    stop=CommonPathStop(g)
    if last_saved:
        last=stops[-1];p=np.array(last['target_pose_m_rad'][:3]);stop.s=float((p-stop.p0)@stop.linear/(stop.linear@stop.linear))
        g.p=p;g.R=Rotation.from_euler('xyz',last['target_pose_m_rad'][3:]).as_matrix();g.q=np.array(last['target_m']);g.v=np.array(last['attitude']['reference_velocity_m_s'])
    return g,stop


def step_checked(g,stop,dt):
    qold=g.q.copy();vold=g.v.copy();s0=stop.s;lo,hi,_=g._bounds(dt)
    start=time.perf_counter_ns();d=stop.update(dt);elapsed=(time.perf_counter_ns()-start)*1e-6
    assert np.allclose(d['qd'],(d['q']-qold)/dt,atol=1e-15)
    assert np.allclose(d['qdd'],(d['qd']-vold)/dt,atol=1e-15)
    assert max(abs(d['qd']))<=g.vmax+1e-9 and max(abs(d['qdd']))<=g.amax+1e-7
    assert np.all(d['qd']>=lo-1e-12) and np.all(d['qd']<=hi+1e-12)
    assert np.all(d['q']>=g.low) and np.all(d['q']<=g.high)
    assert np.allclose(g.ik(g.p,g.R),d['q'],atol=1e-12,rtol=0)
    assert s0<=stop.s<=s0+dt
    return d,elapsed


@pytest.mark.parametrize('dt',[.019,.020,.021,.025,.026154531])
def test_recorded_ID5_local_extremum_does_not_reject_feasible_braking(dt):
    g,s=recorded_stop(True);q0=g.q.copy();qmid=s.at(s.s+.5*dt)[2];qend=s.at(s.s+dt)[2]
    outside=max(min(q0[4],qend[4])-qmid[4],qmid[4]-max(q0[4],qend[4]))
    assert outside>1e-10 # exact formerly failing predicate, not an increased tolerance
    d,_=step_checked(g,s,dt)
    assert d['solver']['IK_evaluations']>0
    assert max(abs(d['qd']))>5e-5 # no forced zero that would violate braking acceleration


@pytest.mark.parametrize('pattern',[[.020],[.031,.009,.020,.019,.021],[.027001793,.012945432,.019894857,.020],[.005,.035,.013,.027]])
def test_real_full_entry_stops_under_equal_and_unequal_sample_intervals(pattern):
    g,s=recorded_stop();complete=False;elapsed=0.
    for k in range(160):
        dt=pattern[k%len(pattern)];d,_=step_checked(g,s,dt);elapsed+=dt
        if max(abs(d['qd']))<=5e-5:complete=True;break
    assert complete and elapsed<2.


@pytest.mark.parametrize('speed',[0.,1e-8,-1e-8,4e-5,-4e-5])
def test_zero_or_near_zero_velocity_stops_only_when_original_acceleration_allows(speed):
    g=AttitudePriorityReference(np.full(6,.05));g.v=np.full(6,speed);stop=CommonPathStop(g)
    q=g.q.copy();d,_=step_checked(g,stop,.02)
    assert np.array_equal(q,d['q']);assert max(abs(d['qd']))==0.
    assert max(abs(d['qdd']))<=g.amax


def test_large_incoming_velocity_is_not_overwritten_at_short_dt():
    g,s=recorded_stop(True);d,_=step_checked(g,s,.001)
    assert max(abs(d['qd']))>0.003


def test_nonmonotone_interval_with_interior_only_feasible_set():
    # Neither endpoint is admissible. Both sides of the minimum are valid.
    center=.011234;halfwidth=1e-7
    def f(x):return np.r_[np.zeros(5),(x-center)**2]
    def bounds(a,b):
        va,vb=(a-center)**2,(b-center)**2;lo=0. if a<=center<=b else min(va,vb)
        return np.r_[np.zeros(5),lo],np.r_[np.zeros(5),max(va,vb)]
    lo=np.r_[-np.ones(5),0.];hi=np.r_[np.ones(5),halfwidth**2]
    s,info=first_feasible_progress(f,bounds,0.,.02,lo,hi)
    assert center-halfwidth<=s<=center+halfwidth
    assert np.all(f(s)>=lo)&np.all(f(s)<=hi)


def test_disconnected_nonmonotone_intervals_choose_early_branch():
    # Quartic has two minima and three interior extrema.
    from numpy.polynomial import Polynomial
    p=(Polynomial([-.004,1])*Polynomial([-.016,1]))**2;critical=p.deriv().roots();limit=1e-12
    def at(x):return np.full(6,p(x))
    def bounds(a,b):
        points=[a,b]+[float(v.real) for v in critical if abs(v.imag)<1e-12 and a<=v.real<=b];values=[p(x) for x in points]
        return np.full(6,min(values)-1e-23),np.full(6,max(values)+1e-23)
    s,_=first_feasible_progress(at,bounds,0.,.02,np.full(6,-1e-20),np.full(6,limit))
    assert s<.01 and np.max(at(s))<=limit


def test_infeasible_bounds_rejected_without_changing_governor_or_progress():
    g,s=recorded_stop(True);before=(g.p.copy(),g.R.copy(),g.q.copy(),g.v.copy(),s.s)
    g.low=g.q+.001;g.high=g.q+.002
    with pytest.raises(ValueError):s.update(.001)
    for old,new in zip(before[:4],[g.p,g.R,g.q,g.v]):assert np.array_equal(old,new)
    assert s.s==before[4]


@pytest.mark.parametrize('dt',[0.,-.01,.1,float('nan')])
def test_bad_sample_interval_is_not_redated_or_accepted(dt):
    g,s=recorded_stop(True);q=g.q.copy()
    with pytest.raises(ValueError):s.update(dt)
    assert np.array_equal(q,g.q)


def test_interval_enclosure_contains_exact_IK_across_recorded_turn():
    g,s=recorded_stop(True)
    for length in [.001,.009,.020,.031,.05]:
        lo,hi=s.enclosure(s.s,s.s+length)
        for u in np.linspace(s.s,s.s+length,121):
            q=s.at(u)[2];assert np.all(q>=lo) and np.all(q<=hi)


def test_stop_object_does_not_affect_normal_reference_advancement():
    a=AttitudePriorityReference(np.full(6,.05));b=AttitudePriorityReference(np.full(6,.05));a.budget_ns=b.budget_ns=1_000_000_000
    inactive=CommonPathStop(b);p=a.p.copy()
    for k in range(120):
        target=p+np.array([.001*np.sin(.04*k),.001*np.cos(.05*k),.0004*np.sin(.03*k)])
        R=Rotation.from_euler('xyz',[.015*np.sin(.03*k),.01*np.sin(.04*k),.009*np.cos(.03*k)]).as_matrix()
        da=a.update(target,R,.02);db=b.update(target,R,.02)
        assert np.allclose(da['q'],db['q'],atol=1e-13,rtol=0)
        assert np.allclose(da['qd'],db['qd'],atol=1e-13,rtol=0)
    assert inactive.s==0.
