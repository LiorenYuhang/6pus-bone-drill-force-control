"""Focused Stage E mathematics/integration tests, no ROS or serial."""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent))
from core import *
import pytest

def make():return CoordinatedReference(np.full(6,.05))

def test_static_task_has_no_autonomous_reference():
    g=make();p=g.p.copy();R=g.R.copy()
    for _ in range(50):d=g.update(p,R,.02)
    np.testing.assert_allclose(d['q'],.05,atol=1e-12);np.testing.assert_allclose(d['qd'],0,atol=1e-10)
    assert d['exact_feasible_full_target'] and d['solver_iterations']==0

def test_xyz_motion_cannot_invent_yaw_when_attitude_is_fixed():
    g=make();p0=g.p.copy();R=g.R.copy();maximum=0.
    for k in range(500):
        p=p0+np.array([.008*np.sin(k*.02*2),.006*np.sin(k*.02*2.7),.003*np.sin(k*.02*1.8)])
        d=g.update(p,R,.02);maximum=max(maximum,np.linalg.norm(log(g.R@R.T)))
        assert max(abs(d['qd']))<=g.vmax+1e-9 and max(abs(d['qdd']))<=g.amax+1e-7
        f=g.kin.forward_kinematics_with_metrics(d['q'],initial_guess=d['coordinated_pose'])
        np.testing.assert_allclose(f.pose[:3],g.p,atol=1e-8)
    assert maximum<np.deg2rad(.02)

def test_rotation_priority_reduces_translation_progress():
    g=make();p0=g.p.copy();values=[]
    for k in range(80):
        d=g.update(p0+[.015,-.012,.009],exp([.02,-.01,0]),.02);values.append([d['rotation_progress'],d['translation_progress']])
    assert any(r>p+.1 for r,p in values)
    assert max(abs(g.v))<=g.vmax+1e-9

def test_actual_prediction_consumes_workspace_margin():
    g=make();lo0,hi0,_=g._bounds(.02)
    g.observe(dict(q_m=(g.high-1e-5).tolist(),qd_m_s=[.003]*6,qdd_m_s2=[.01]*6,age_s=[.02]*6))
    lo,hi,p=g._bounds(.02)
    assert np.all(hi<=hi0) and np.all(p>g.high-1e-5)

def test_actuator_history_uses_per_axis_rx_and_causal_derivatives():
    kin=make().kin;h=ActuatorHistory(kin.geometry_config);epoch=10**12
    for k in range(8):h.ingest([1000+k]*6,[epoch+k*20_000_000+i*1000 for i in range(6)])
    assert h.at(epoch+139_999_999) is None
    a=h.at(epoch+141_000_000)
    np.testing.assert_allclose(a['qd_m_s'],.00125,atol=1e-10);np.testing.assert_allclose(a['qdd_m_s2'],0,atol=1e-10)
    assert len(set(a['axis_rx_ns']))==6
    assert h.at(epoch+400_000_000) is None

def test_actuator_history_recovers_quadratic_acceleration():
    g=make();h=ActuatorHistory(g.kin.geometry_config);epoch=10**12
    # Integer codes from exact 1 step per k² => constant acceleration.
    for k in range(8):h.ingest([1000+k*k]*6,[epoch+k*20_000_000]*6)
    a=h.at(epoch+140_000_000);np.testing.assert_allclose(a['qdd_m_s2'],.125,atol=1e-10)

def test_smooth_stop_preserves_v_a_limits_and_reaches_zero():
    g=make();p0=g.p.copy()
    for k in range(12):g.update(p0+[.005,-.003,.002],exp([.01,.02,-.005]),.02)
    assert np.linalg.norm(g.v)>1e-5
    stop=TaskSpaceStop(g);elapsed=0.;last=None
    for k in range(400):
        dt=.018 if k%2==0 else .022;elapsed+=dt;last=stop.update(elapsed,dt)
        assert max(abs(last['qd']))<=g.vmax+1e-9 and max(abs(last['qdd']))<=g.amax+1e-7
        if elapsed>stop.duration+.04:break
    np.testing.assert_allclose(last['qd'],0,atol=1e-12)
    assert np.all(g.q>=g.low) and np.all(g.q<=g.high)

def test_bad_interval_rejected():
    g=make()
    with pytest.raises(ValueError,match='interval'):g.update(g.p,g.R,0.)

def test_original_hold_constants_unchanged():
    from pus6_force_control.mode3_dual_imu import DualImuMotionConfig
    s=DualImuMotionConfig();assert s.hold_seconds+s.settle_seconds==4. and s.settle_timeout_s==20.

def test_analytic_constraint_derivative_matches_central_differences(monkeypatch):
    import reference
    original=reference.minimize;checked=[]
    def checked_minimize(fun,x0,**kwargs):
        c=kwargs['constraints'];x=np.full(len(x0),.47);eps=1e-5
        numerical=np.column_stack([(c['fun'](x+np.eye(len(x))[i]*eps)-
            c['fun'](x-np.eye(len(x))[i]*eps))/(2*eps) for i in range(len(x))])
        np.testing.assert_allclose(c['jac'](x),numerical,atol=3e-6,rtol=3e-5);checked.append(len(x))
        return original(fun,x0,**kwargs)
    monkeypatch.setattr(reference,'minimize',checked_minimize)
    g=make();p=g.p.copy()
    for k in range(12):g.update(p+[.008,-.006,.004],exp([.08,-.07,.06]),.02)
    assert checked.count(3)==12 and checked.count(2)==12
