"""Regression for real startup fault: no bulk prediction/I/O in owner handshake."""
import json,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import stage_a_native as native


def test_full_duration_factory_never_calls_bulk_prediction_or_writes(monkeypatch):
    def forbidden(*args,**kwargs):raise AssertionError('bulk work inside native startup handshake')
    monkeypatch.setattr(native,'predict',forbidden);monkeypatch.setattr(native,'save',forbidden)
    monkeypatch.setattr(native.np,'savetxt',forbidden)
    params=native.load_attitude_parameters(native.ROOT/'bone_ws/src/pus6_force_control/config/mode3_dual_imu.yaml')
    plan=native.CalibrationPlan([982,1006,998,1000,1007,983],source=native.SyntheticImuSource(100),parameters=params,duration_s=100,spec=native.SPEC)
    json.dumps(plan.summary())
    assert plan.prediction['full_derivative_prediction_deferred_until_native_closed']
    assert plan.construction_ns>0
