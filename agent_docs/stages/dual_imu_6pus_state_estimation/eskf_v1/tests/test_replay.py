import copy,json,sys
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from reuse import ROOT,exp
from data import load,prepare_fk
from calibration import static_statistics
from synthetic import make
from replay import run,unified_at
from degraded import NormConstrainedESKF


def test_robust_reduced_update_retains_anchor_with_bounded_outlier_influence():
    model=NormConstrainedESKF(np.zeros(3),np.eye(3));Rm=np.diag([1e-8]*3+[1e-6]*3)
    bad=model.update(np.ones(3),exp([.4,0,0]),Rm)
    assert bad['accepted'] and bad['robust_weight']<1e-3
    assert np.linalg.norm(model.p)<.005
    good=model.update(np.array([.0001,0,0]),np.eye(3),Rm)
    assert good['accepted'];assert np.linalg.eigvalsh(model.P).min()>0


def test_synthetic_missing_channels_and_fk_recovery_full_and_degraded(tmp_path):
    path=ROOT/'results/dual_imu_6pus_state_estimation/e0_20261126_140308_600495'
    e0=load(path);stats=static_statistics(path);d,e,_,_=make(stats,seconds=1.5,stress=False);d.metadata=e0.metadata
    epoch=d.base[0]['monotonic_ns']
    for r in d.platform:
        if epoch+300_000_000<=r['monotonic_ns']<=epoch+500_000_000:
            r['raw']['angular_velocity_covariance'][0]=-1;r['raw']['linear_acceleration_covariance'][0]=-1
    d.joints=[r for r in d.joints if not epoch+250_000_000<r['monotonic_ns']<epoch+550_000_000]
    obs,_=prepare_fk(d,e0)
    for label,ext in [('full',e),('degraded',None)]:
        directory=tmp_path/label;meta=run(d,obs,stats,directory,'eskf_v1',extrinsics=ext)
        z=np.load(directory/'states.npz');assert 'missing_propagation' in z['quality']
        assert z['quality'][-1] in ('normal','degraded');assert meta['future_input_use_count']==0
        assert np.isfinite(z['p']).all() and np.linalg.eigvalsh(z['internal_covariance']).min()>0
        state=unified_at(z,-1,meta);state.to_dict()
        assert state.state_stamp==int(z['stamp_ns'][-1]) and state.covariance.shape==(12,12)


def test_explicit_noncausal_mode_reports_future_sources(tmp_path):
    from data import OfflineInterpolator
    path=ROOT/'results/dual_imu_6pus_state_estimation/e0_20261126_140308_600495'
    e0=load(path);a=OfflineInterpolator(e0);t=e0.base[1]['monotonic_ns']+1000
    raw,age,source=a.sample(t)
    assert raw['gB'] is not None and source['gB']>t


def test_offline_exact_sample_is_not_falsely_future_or_missing():
    from data import OfflineInterpolator,Dataset
    row=dict(sequence=0,monotonic_ns=100,raw=dict(angular_velocity=dict(x=1,y=2,z=3),
        angular_velocity_covariance=[0.]*9,linear_acceleration=dict(x=0,y=0,z=9.8),linear_acceleration_covariance=[0.]*9))
    d=Dataset('one',[row],[row],[],{},'synthetic',{});interp=OfflineInterpolator(d)
    raw,age,source=interp.sample(100)
    np.testing.assert_array_equal(raw['gB'],[1,2,3]);assert source['gB']==100 and age['gB']==0
