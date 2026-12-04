import json,sys
from pathlib import Path
import numpy as np
import pytest
HERE=Path(__file__).resolve().parents[1];sys.path.insert(0,str(HERE))
from trajectories import predict,specs,smooth
from tracking_tail import TrackingTail,tracking_event
from timing_evidence import intervals

def test_trajectory_start_end_and_z_derivatives():
    spec=next(s for s in specs() if s['name']=='M1_z_representative');a,s=predict(spec,dt=.01)
    assert s['numerical_workspace_pass'] and s['planning_speed_acceleration_budget_pass']
    np.testing.assert_allclose(a[0,7:13],a[-1,7:13],atol=1e-12)
    assert max(s['peak_axis_speed_m_s'])==pytest.approx(.002*np.pi,rel=.003)
    steady=a[(a[:,0]>=10)&(a[:,0]<=50)]
    assert np.max(np.abs(steady[:,25:31]))==pytest.approx(.002*np.pi**2,rel=.003)
    assert max(s['peak_axis_acceleration_m_s2'])<1.05*.002*np.pi**2 # envelope derivatives included
    assert min(s['stroke_margin_steps'])>700
    assert not s['execution_authorized'] and not s['device_limits_verified']
def test_reject_start_outside_bounds():
    _,s=predict(specs()[0],initial_steps=[100]*6,dt=.01)
    assert not s['numerical_workspace_pass']
def test_tail_partial_restart_and_raw(tmp_path):
    p=tmp_path/'tracking.jsonl';p.write_text('{"old":1}\n');tail=TrackingTail(p)
    assert not tail.poll()
    with p.open('a') as f:f.write('{"ns":12,')
    assert not tail.poll()
    with p.open('a') as f:f.write('"source":"REAL_HARDWARE"}\n')
    rows=tail.poll();assert rows==[{'ns':12,'source':'REAL_HARDWARE'}]
    r=tracking_event(rows[0],0,100,1000,1000);assert r['raw']==rows[0] and r['derived']['capture_delay_ns']==88
    p.write_text('')
    with pytest.raises(RuntimeError):tail.poll()
def test_60hz_is_six_axis_not_divided_by_six():
    r=intervals(np.round(np.arange(601)*1e9/60).astype(np.int64));assert r['effective_hz']==pytest.approx(60)
def test_bounds_and_units():
    s=specs()[0]
    with pytest.raises(ValueError):predict(s,device_limits=[[100,200]]*5)
    assert smooth(0)==0 and smooth(1)==1


def test_noncausal_derivative_known_motion_and_missing():
    from analyze_dynamic import derivatives
    t=np.arange(0,2,.005);p=np.column_stack((t**2,np.zeros(len(t)),np.zeros(len(t))))
    from scipy.spatial.transform import Rotation
    R=Rotation.from_rotvec(np.column_stack((np.zeros(len(t)),np.zeros(len(t)),.3*t))).as_matrix();valid=np.ones(len(t),bool);valid[190:210]=False
    v,a,w,alpha=derivatives(t,p,R,valid)
    np.testing.assert_allclose(v[100],[2*t[100],0,0],atol=1e-8);np.testing.assert_allclose(a[100],[2,0,0],atol=1e-8)
    np.testing.assert_allclose(w[100],[0,0,.3],atol=1e-8);assert np.isnan(a[200]).all()
