"""Regress burst delivery, genuine stale samples, and the causal velocity floor."""
import numpy as np
from dataclasses import replace
from core_acceptance import Target, GEO, CAL, ts
from online_estimator_v2 import CcsvOnlineEstimatorV2, _AnchorSnapV2


class Candidate(Target):
    def __init__(self):
        self.version=2
        self.estimator=CcsvOnlineEstimatorV2
        self.snap=_AnchorSnapV2


def test_bunched_new_base_frames_emit_but_duplicate_and_stale_frames_do_not():
    e=Candidate().build()
    def send(stamp, arrival):
        _,gyro,accel=e._imu_latest["B"]
        return e.on_imu("B",ts(stamp),gyro,accel,available_ns=ts(arrival),source_id_ns=ts(stamp))
    a=send(165,168)
    b=send(170,170)
    assert a and b and b["sequence"]==a["sequence"]+1
    assert send(170,171) is None
    assert send(175,201) is None
    assert e.stats["imu_ooo_or_dup"]==1
    assert e.stats["imu_source_age_rejected"]==1


def test_fitted_slope_keeps_real_short_horizon_motion():
    e=CcsvOnlineEstimatorV2(CAL,GEO)
    rates=np.full(6,0.001)
    for axis in e.geo.axes:
        for i in range(6):
            axis.push(.02*i,.05+.02*i*rates[0])
        axis.at(.1)
    confidence=e._velocity_confidence(rates)
    anchor=Candidate().build()._anchor
    assert confidence>.95
    assert e._cv_weight(anchor,0.0)<1e-20
    assert e._cv_weight(replace(anchor,cv_velocity_confidence=confidence),1e-6)==confidence
    assert e._velocity_confidence(np.zeros(6))==0
