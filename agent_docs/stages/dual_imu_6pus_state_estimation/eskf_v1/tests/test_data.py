import copy,json,sys
from pathlib import Path
import numpy as np
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from reuse import ROOT,SixAxisAsynchronousAligner,UnifiedState
from data import load,Slots,prepare_fk
from calibration import static_statistics
from synthetic import make
from replay import run
from degraded import NormConstrainedESKF
from model import Extrinsics
from observability import endpoint_gram


@pytest.fixture(scope='module')
def static():
    p=ROOT/'results/dual_imu_6pus_state_estimation/e0_20261126_140308_600495'
    return load(p,'e0'),static_statistics(p)


def test_e0_noise_bias_and_unidentified_accel(static):
    data,s=static
    assert s['base']['angular_velocity']['count']>5900
    assert s['base']['accel_bias'] is None
    assert 9.5<s['base']['gravity_plus_bias_norm_m_s2']<10
    for name in ['base','platform']:
        assert np.linalg.eigvalsh(s[name]['angular_velocity']['sample_covariance']).min()>0
        assert np.linalg.norm(s[name]['gyro_bias'])<.01


def test_async_availability_and_explicit_noncausal(static):
    data,_=static;rows=[]
    for seq,t in enumerate([900000000,1000000000]):
        rows.append(dict(sequence=seq,monotonic_ns=t+7000000,raw=dict(raw_steps=[1000+seq]*6,
            per_axis_rx_done_monotonic_ns=[t+i*1000000 for i in range(6)],fault_codes=[0]*6)))
    a=SixAxisAsynchronousAligner(rows,data.metadata['geometry'])
    causal=a.align(1005000000,method='causal_zoh');assert causal.is_valid
    np.testing.assert_array_equal(causal.raw_steps_interp,[1000]*6)
    assert (causal.source_available_ns<=1005000000).all() and not causal.noncausal
    future=a.align(950000000,method='offline_linear');assert future.is_valid and future.noncausal
    assert (future.source_available_ns>950000000).any()
    assert (causal.source_scan_spans_ms==5.).all()


def test_partial_imu_invalidates_only_current_channel(static):
    data,_=static;r=copy.deepcopy(data.base[0]);r['raw']['linear_acceleration_covariance'][0]=-1
    slots=Slots();slots.ingest('B',r);values,_,_=slots.sample(r['monotonic_ns'])
    assert values['gB'] is not None and values['aB'] is None
    r['monotonic_ns']+=5_000_000;r['raw']['angular_velocity_covariance'][0]=-1;slots.ingest('B',r)
    assert slots.sample(r['monotonic_ns'])[0]['gB'] is None
    assert slots.sample(r['monotonic_ns']+30_000_000)[0]['aB'] is None


def test_norm_constraint_is_rotation_invariant_and_not_direction_initialization():
    m=NormConstrainedESKF(np.zeros(3),np.eye(3));cov=np.eye(3)*1e-6
    a=m.gyro_interval(np.array([.12,0,0]),np.zeros(3),cov,cov)
    assert a['reason']=='direction_unobservable_at_zero'
    m.omega=np.array([.1,0,0]);a=m.gyro_interval(np.array([0,.12,0]),np.array([0,0,.001]),cov,cov)
    assert a['accepted'] and m.omega[0]>.1
    np.testing.assert_allclose(m.omega[1:],0)
    assert np.linalg.eigvalsh(m.P).min()>0


def test_future_suffix_cannot_change_causal_prefix(static,tmp_path):
    e0,s=static;d,e,truth,_=make(s,seconds=1.5,stress=False);d.metadata=e0.metadata
    obs,_=prepare_fk(d,e0);run(d,obs,s,tmp_path/'a','eskf_v1')
    d2=copy.deepcopy(d);cut=d.base[0]['monotonic_ns']+1_000_000_000
    for r in d2.platform:
        if r['monotonic_ns']>cut:r['raw']['angular_velocity']['z']+=1.
    for r in d2.joints:
        if r['monotonic_ns']>cut:r['raw']['raw_steps'][0]+=200
    obs2,_=prepare_fk(d2,e0);run(d2,obs2,s,tmp_path/'b','eskf_v1')
    a=np.load(tmp_path/'a/states.npz');b=np.load(tmp_path/'b/states.npz');mask=a['stamp_ns']<=cut
    for key in ['p','q_xyzw','v','omega','covariance']:
        np.testing.assert_array_equal(a[key][mask],b[key][mask])
    assert (a['source_stamp_ns']<=a['stamp_ns'][:,None]).all()
    assert json.loads((tmp_path/'a/metadata.json').read_text())['future_input_use_count']==0


def test_static_conditional_21d_observability_rank():
    e=Extrinsics(np.eye(3),np.eye(3),[.01,0,0],[0,.01,0],'synthetic_known')
    rows=[dict(stamp=1000000000+i*5000000,p=np.array([0,0,.1326]),R=np.eye(3),w_endpoint=np.zeros(3),
        raw=dict(gB=np.zeros(3),gP=np.zeros(3),aB=np.array([0,0,9.8]),aP=np.array([0,0,9.8]))) for i in range(400)]
    result=endpoint_gram(e,rows);assert result['rank']==15


def test_real_m1_input_has_complete_three_groups_and_timed_axes(static):
    path=ROOT/'results/dual_imu_6pus_state_estimation/M1_regression_20261127_123150'
    summary=json.loads((path/'regression_analysis_v2/summary.json').read_text())
    assert set(summary['trials'])=={'M1-B-X','M1-B-Y','M1-B-Z'}
    for trial in summary['trials'].values():assert trial['status']=='COMPLETED'
    # Control outcome is preserved; state-estimation replay does not turn it into PASS.
    assert summary['native_outcome']=='fault'
