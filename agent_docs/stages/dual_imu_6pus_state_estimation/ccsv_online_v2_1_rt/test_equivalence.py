"""Compare the timed candidate kernels with their frozen numerical references."""
import numpy as np
from scipy.spatial.transform import Rotation

from estimation import CausalLine
from fast_line import FastCausalLine
from model import Extrinsics, State, nominal_step
from online_estimator_v2 import CcsvOnlineEstimatorV2


def test_robust_scalar_fit_matches_frozen_reference():
    rng=np.random.default_rng(61202)
    for count in (3,5,17):
        for _ in range(40):
            times=np.cumsum(rng.uniform(.003,.014,size=count))
            y=.05+.0008*times+rng.normal(0,7e-6,size=count)
            y[-2]+=.0003
            ref,fast=CausalLine(),FastCausalLine()
            for stamp,q in zip(times,y):
                assert ref.push(stamp,q) == fast.push(stamp,q)
            a=ref.at(times[-1]+.003)
            b=fast.at(times[-1]+.003)
            np.testing.assert_allclose(b[:2],a[:2],rtol=0,atol=1e-12)
            np.testing.assert_allclose(b[2],a[2],rtol=1e-10,atol=1e-10)
            np.testing.assert_allclose(b[3:],a[3:],rtol=1e-10,atol=1e-15)


def test_midpoint_and_gyro_rotation_match_frozen_reference():
    rng=np.random.default_rng(61202)
    c=Extrinsics(np.eye(3),np.eye(3),np.zeros(3),np.zeros(3),"synthetic_known")
    est=CcsvOnlineEstimatorV2.__new__(CcsvOnlineEstimatorV2)
    est.cal=c
    state=State(np.array([0.,0.,.13]),np.zeros(3),np.eye(3))
    ref=state.copy()
    gyro=np.eye(3)
    ref_gyro=np.eye(3)
    for _ in range(400):
        raw={k:rng.normal(0,s,size=3) for k,s in (("gB",.15),("gP",.15),("aB",.5),("aP",.5))}
        dt=rng.uniform(.0003,.005)
        nominal_step(ref,c,raw,dt)
        ref_gyro=(Rotation.from_rotvec(-raw["gB"]*dt).as_matrix() @ ref_gyro
                  @ Rotation.from_rotvec(raw["gP"]*dt).as_matrix())
        gyro=est._propagate(state,gyro,raw,dt)
    for k in ("d","w","R"):
        np.testing.assert_allclose(getattr(state,k),getattr(ref,k),rtol=0,atol=1e-12)
    np.testing.assert_allclose(gyro,ref_gyro,rtol=0,atol=1e-12)
