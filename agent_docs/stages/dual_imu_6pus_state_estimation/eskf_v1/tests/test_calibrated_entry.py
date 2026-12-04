import copy,json,sys
from pathlib import Path
import numpy as np
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from run_calibrated import calibrated_inputs
from reuse import ROOT
from data import load,prepare_fk
from calibration import static_statistics
from synthetic import make
from replay import run


def test_fixed_bundle_initializes_all_four_biases_without_changing_static_stats(tmp_path):
    path=ROOT/'results/dual_imu_6pus_state_estimation/e0_20261126_140308_600495'
    e0=load(path);stats=static_statistics(path);before=copy.deepcopy(stats)
    data,e,_,_=make(stats,seconds=.4,stress=False);data.metadata=e0.metadata
    biases=dict(gyro_bias_B=[.001,.002,.003],gyro_bias_P=[.003,.002,.001],accel_bias_B=[.01,.02,.03],accel_bias_P=[.03,.02,.01])
    bundle={**vars(e),'biases':biases};extrinsics,configured=calibrated_inputs(bundle,stats)
    assert stats==before
    obs,_=prepare_fk(data,e0)
    run(data,obs[:1],configured,tmp_path/'result','eskf_v1',extrinsics=extrinsics)
    z=np.load(tmp_path/'result/states.npz')
    assert z['internal_covariance'].shape[1:]==(21,21)
    np.testing.assert_allclose(z['bias'][0],np.r_[biases['gyro_bias_B'],biases['gyro_bias_P'],biases['accel_bias_B'],biases['accel_bias_P']],atol=.0001)
    assert np.isfinite(z['p']).all() and np.linalg.eigvalsh(z['internal_covariance']).min()>0
    assert json.loads((tmp_path/'result/metadata.json').read_text())['future_input_use_count']==0
    with pytest.raises(ValueError):calibrated_inputs(dict(bundle,l_B_m=None),stats)


def test_full_student_t_limits_outlier_influence_without_changing_default_gate():
    from model import EndpointESKF,State,Extrinsics,Noise,pose
    ext=Extrinsics(np.eye(3),np.eye(3),np.zeros(3),np.zeros(3),'synthetic_known')
    s=State(np.array([0.,0.,.1326]),np.zeros(3),np.eye(3))
    hard=EndpointESKF(s.copy(),ext,Noise());soft=EndpointESKF(s.copy(),ext,Noise(),robust_pose=True)
    p,R=pose(s,ext);bad=p+np.array([1.,1.,1.]);noise=np.eye(6)*1e-8
    assert not hard.update(bad,R,noise)['accepted']
    update=soft.update(bad,R,noise)
    assert update['accepted'] and update['robust_weight']<1e-3
    assert np.linalg.norm(soft.state.d-s.d)<.02
    for _ in range(20):assert soft.update(p,R,noise)['accepted']
    assert np.linalg.norm(soft.state.d-s.d)<.001
    assert np.linalg.eigvalsh(soft.P).min()>0
