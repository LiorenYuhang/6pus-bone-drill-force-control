"""Checks of actual complete replay artifacts, enabled after run_all finishes."""
import json,sys
from pathlib import Path
import numpy as np
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from reuse import ROOT
from replay import unified_at

RESULT=ROOT/'results/dual_imu_6pus_state_estimation/eskf_v1_20261127_final'
NONCAUSAL=ROOT/'results/dual_imu_6pus_state_estimation/eskf_v1_20261127_noncausal_v2'
pytestmark=pytest.mark.skipif(not (RESULT/'comparison.json').exists(),reason='run the documented full real-data benchmark first')


@pytest.mark.parametrize('name,minimum',[('e0',5900),('m1_original',23000),('m1_regression',42000)])
def test_saved_real_replay_causality_covariance_and_degradation(name,minimum):
    for method in ['cv_fk','platform_fk','dual_fk','eskf_v1']:
        path=RESULT/name/method;z=np.load(path/'states.npz');m=json.loads((path/'metadata.json').read_text());metrics=json.loads((path/'metrics.json').read_text())
        assert len(z['p'])>minimum and z['internal_covariance'].shape[1:]==(12,12)
        assert (z['source_stamp_ns']<=z['stamp_ns'][:,None]).all()
        assert z['measurement_validity'].shape==(len(z['p']),5)
        assert m['future_input_use_count']==0 and not m['accel_aiding_enabled'] and not m['gyro_direction_aiding_enabled']
        assert metrics['internal_covariance']['min_eigenvalue']>0
        assert np.isfinite(z['p']).all() and np.isfinite(z['v']).all() and np.isfinite(z['omega']).all()
        assert np.isnan(z['bias'][:,6:]).all() # no invented accelerometer calibration
        np.testing.assert_allclose(np.linalg.norm(z['q_xyzw'],axis=1),1.,atol=1e-12)
        state=unified_at(z,-1,m);assert state.quality.value==str(z['quality'][-1])
        assert state.quality.value in ('degraded','missing_propagation')
        # Both M1 logs continue IMU capture after the motor publisher stops.
        # Correct behavior is missing propagation, not a falsely healthy tail.
        if z['data_age_ms'][-1,-1]>150:
            assert state.quality.value=='missing_propagation'
            assert not state.measurement_validity['fk_constraint_recent']
    nofk=RESULT/name/'dual_no_fk'
    assert json.loads((nofk/'metrics.json').read_text())['status']=='UNAVAILABLE'
    assert not (nofk/'states.npz').exists()


@pytest.mark.parametrize('dataset',['synthetic_nominal','synthetic'])
def test_known_world_synthetic_full_21d_and_outlier_handling(dataset):
    path=RESULT/dataset/'eskf_v1';z=np.load(path/'states.npz');m=json.loads((path/'metrics.json').read_text())
    assert z['internal_covariance'].shape[1:]==(21,21)
    assert m['synthetic_truth']['position_m']['rms']<.0005
    assert m['synthetic_truth']['attitude_rad']['rms']<.01
    assert m['internal_covariance']['min_eigenvalue']>0
    assert np.isfinite(z['bias']).all()
    if dataset=='synthetic':assert m['rejected_fk']>=1


def test_noncausal_run_is_separate_and_explicit():
    assert (NONCAUSAL/'comparison.json').exists()
    for name in ['e0','m1_regression']:
        path=NONCAUSAL/name/'eskf_v1';m=json.loads((path/'metadata.json').read_text());z=np.load(path/'states.npz')
        assert m['mode']=='offline_linear' and m['future_input_use_count']>0
        assert (z['source_stamp_ns']>z['stamp_ns'][:,None]).any()
        assert m['noncausal_fk_count']>0
