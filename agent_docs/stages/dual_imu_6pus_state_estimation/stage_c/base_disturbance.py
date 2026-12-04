"""Calibrated Base IMU -> explicitly finite-band translational disturbance.

R_WB must come from the existing attitude estimator or valid mechanical vision.
It is not inferred from relative FK. Missing attitude/IMU means unavailable.
"""
from reuse_c import *
from estimation import CausalLine
from control import BandLimitedTranslation,BaseReference

class BaseDisturbance:
    def __init__(self,b,*,gravity_W_m_s2):
        self.e=extrinsics(b);self.bias=b['biases'];self.slopes=CausalLine(.06,.004)
        self.filter=BandLimitedTranslation();self.previous_ns=None;self.origin_ns=None
        # Camera optical W is not necessarily z-up. The caller must supply the
        # gravity vector in the SAME world frame as R_WB, never infer it from FK.
        self.gravity_W=np.asarray(gravity_W_m_s2,float)
        if self.gravity_W.shape!=(3,) or not np.isfinite(self.gravity_W).all():raise ValueError('explicit finite world gravity vector required')
    def update(self,stamp_ns,R_WB,gyro_IB,accel_IB):
        if R_WB is None or gyro_IB is None or accel_IB is None:return None
        if self.previous_ns is not None and stamp_ns<=self.previous_ns:raise ValueError('nonmonotonic Base IMU')
        if self.origin_ns is None:self.origin_ns=stamp_ns
        t=(stamp_ns-self.origin_ns)*1e-9;C=self.e.C_B_IB
        w=C@(np.asarray(gyro_IB)-self.bias['gyro_bias_B'])
        f=C@(np.asarray(accel_IB)-self.bias['accel_bias_B'])
        self.slopes.push(t,w);fit=self.slopes.at(t)
        last=self.previous_ns;self.previous_ns=stamp_ns
        if fit is None or last is None:return None
        dt=(stamp_ns-last)*1e-9
        if dt>.025:return None
        a_B=f-np.cross(fit[1],self.e.l_B_m)-np.cross(w,np.cross(w,self.e.l_B_m))
        a_W=np.asarray(R_WB)@a_B+self.gravity_W
        p,v=self.filter.update(a_W,dt)
        return BaseReference(int(stamp_ns),np.asarray(R_WB),p,v,w,'band_limited')
