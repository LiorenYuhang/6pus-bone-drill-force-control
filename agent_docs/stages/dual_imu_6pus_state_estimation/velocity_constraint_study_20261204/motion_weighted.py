"""Pose-only endpoint observer with activity-weighted differential specific force."""
import numpy as np

from feedback import DualGyro
from filter51 import BA, IMU_AGE_NS, propagate
from velocity_fusion import EndpointPoseFusion


class MotionWeightedEndpoint(EndpointPoseFusion):
    """Estimate effective bias at unit gain so scheduling preserves its units."""

    def __init__(self,calibration,geometry,settings,high_gain):
        self.high_gain=high_gain
        super().__init__(calibration,geometry,settings)

    def initialize_error_state(self):
        super().initialize_error_state()
        # Preserve the baseline physical prior when the gain is at its lower value.
        transform=np.ones(len(self.P))
        transform[BA]=1/self.settings.accel_weight
        self.P*=transform[:,None]*transform[None,:]

    def inputs(self,now):
        u,lever,base=super().inputs(now)
        if not base or self.anchor is None or now-self.anchor['stamp']>.075e9:
            return u,lever,base
        speed=np.max(abs(self.anchor['qd']))/self.geometry.a['meters_per_step']
        s=np.clip((speed-60.)/140.,0.,1.)
        activity=s*s*(3.-2.*s)
        return u,lever,base+activity*(self.high_gain-base)

    def _propagate(self,now):
        if self.rotation is None:
            return
        if not self._gyro_ready(now):
            self.invalidate('gyro_stale_or_missing')
            return
        dt=(now-self.state_ns)*1e-9
        if dt<=0.:
            return
        u,lever,gamma=self.inputs(now)
        nominal,F,G=propagate(self.p,self.v,self.rotation,gamma*self.ba,u,lever,gamma,dt,self.settings.accel_bias)
        F[:,BA]*=gamma
        F[BA,BA]=np.eye(3)
        dynamics=np.eye(len(self.P))
        dynamics[:12,:12]=F
        levels=np.repeat([np.deg2rad(.14)]*2+[.03]*2+[.08]*2,3)
        scaled=G*levels
        bias_rw=.014/self.settings.accel_weight if self.settings.accel_bias else 0.
        white=np.repeat([.00005,.020,0.,bias_rw],3)
        self.P=dynamics@self.P@dynamics.T
        self.P[:12,:12]+=(scaled@scaled.T)/dt+np.diag(dt*white**2)
        self.p,self.v,self.rotation,_=nominal
        self.state_ns=now

    def estimate(self,now,base_reference_q):
        out=DualGyro.estimate(self,now,base_reference_q)
        if out['valid']:
            u,lever,gamma=self.inputs(now)
            p,v,_,_=propagate(self.p,self.v,self.rotation,gamma*self.ba,u,lever,gamma,
                (now-self.state_ns)*1e-9,self.settings.accel_bias,jacobians=False)
            out.update(p_bp_m=p,v_bp_m_s=v,accel_weight=gamma)
        return out
