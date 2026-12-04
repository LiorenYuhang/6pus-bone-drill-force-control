"""Causal outer phase matching of finite-band Base displacement only.

The inherited .08Hz high-pass/dual-inertial estimator is unchanged. This
additional positive first-order pole uses the slowest fitted execution time
constant, not a fitted xcorr delay. Mechanical attitude-origin transport is
not filtered. Position and velocity follow the same continuous filter ODE.
"""
import numpy as np


class PhaseMatch:
    def __init__(self,tau):
        self.tau=np.broadcast_to(np.asarray(tau,float),(3,)).copy()
        if not np.isfinite(self.tau).all() or np.any(self.tau<0):raise ValueError('nonnegative identified execution timescales required')
        self.active=self.tau>0;self.stamp=None;self.input=None;self.p=None
    def step(self,stamp,p,v):
        p=np.asarray(p,float);v=np.asarray(v,float)
        if self.stamp is None:
            # Initialize a compatible first-order state with the measured
            # initial derivative; do not hard-code zero estimated velocity.
            self.p=p-self.tau*v;self.input=p.copy();self.stamp=stamp
            return self.p.copy(),v.copy()
        if stamp<self.stamp:raise ValueError('phase-match time rollback')
        if stamp==self.stamp:return self.p.copy(),np.divide(p-self.p,self.tau,out=v.copy(),where=self.active)
        dt=(stamp-self.stamp)*1e-9;decay=np.divide(-dt,self.tau,out=np.full(3,-np.inf),where=self.active);a=np.exp(decay)
        w=1-self.tau*(-np.expm1(decay))/dt
        self.p=a*self.p+(1-a)*self.input+w*(p-self.input)
        self.input=p.copy();self.stamp=stamp
        return self.p.copy(),np.divide(p-self.p,self.tau,out=v.copy(),where=self.active)


class PhaseMatchedOrigin:
    def __init__(self,original,tau):self.original=original;self.filter=PhaseMatch(tau);self.reference=original.reference
    def get(self,base):
        from control import BaseReference
        b=self.original.get(base);p,v=self.filter.step(b.stamp_ns,b.p_WB,b.v_WB)
        self.last_diagnostics=dict(self.original.last_diagnostics,phase_match_tau_s=self.filter.tau.tolist(),
            unconditioned_position_W_m=b.p_WB.tolist(),unconditioned_velocity_W_m_s=b.v_WB.tolist(),
            phase_matched_position_W_m=p.tolist(),phase_matched_velocity_W_m_s=v.tolist())
        return BaseReference(b.stamp_ns,b.R_WB,p,v,b.omega_B,b.translation_status)

