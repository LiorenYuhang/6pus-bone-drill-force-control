"""Separated washout/integration poles; matched dual-IMU/FK transfer.

L=s/[(s+b)(s+w)^2], H=s^2 L. No absolute position, ZUPT or future input.
The slower bias-rejection pole is an explicit phase/drift tradeoff.
"""
import g2_bootstrap
import numpy as np
from scipy.linalg import expm
from functools import lru_cache


class Transfer:
    def __init__(self,bias_hz=.03,integration_hz=.08,damping=1.):
        if not 0<bias_hz<=integration_hz<=.15:raise ValueError('invalid finite-band poles')
        self.b=2*np.pi*bias_hz;self.w=2*np.pi*integration_hz
        if not 0<damping<=1:raise ValueError('invalid stable integration damping')
        self.damping=damping
        self.A=np.array([[-self.b,0.,0.],[-1.,-self.w,0.],[0.,1.,-self.w]]) if damping==1. else np.array([[-self.b,0.,0.],[-1.,-2*damping*self.w,-self.w**2],[0.,1.,0.]])
        self.B=np.array([self.b,1.,0.]);self.C=np.array([0.,0.,1.]);self.Cv=self.C@self.A;self.Ch=self.C@self.A@self.A
        self.aug=np.zeros((5,5));self.aug[:3,:3]=self.A;self.aug[:3,3]=self.B;self.aug[3,4]=1.
    @lru_cache(maxsize=128)
    def transition(self,dt):
        if not np.isfinite(dt) or dt<0:raise ValueError('invalid transfer interval')
        E=expm(self.aug*dt);return E[:3,:3],E[:3,3],E[:3,4]


class DualTranslation:
    def __init__(self,bias_hz=.03,integration_hz=.08,damping=1.):
        self.model=Transfer(bias_hz,integration_hz,damping);self.last=None;self.clock=0.;self.x=np.zeros((2,3,3));self.cov=np.zeros((2,3,3,3));self.prev=[None,None];self.z=None;self.last_d=None;self.count=0;self.missing=[0,0];self.gaps=[]
    def step(self,stamp,aB,aP,d,d_dot):
        d=np.asarray(d,float);d_dot=np.asarray(d_dot,float);acc=[None if a is None else np.asarray(a,float) for a in [aB,aP]]
        if not all(x.shape==(3,) and np.isfinite(x).all() for x in [d,d_dot]+[a for a in acc if a is not None]):raise ValueError('invalid mechanical input')
        if self.last is None:
            self.z=np.outer(-np.linalg.solve(self.model.A,self.model.B),d)
        else:
            dt=(stamp-self.last)*1e-9
            if not 0<dt:raise ValueError('nonincreasing causal timestamp')
            F,G,J=self.model.transition(dt)
            if dt>.1:self.gaps.append(dict(start_ns=self.last,end_ns=stamp,duration_s=dt))
            for j,a in enumerate(acc):
                self.x[j]=F@self.x[j]
                if dt<=.1 and a is not None and self.prev[j] is not None:
                    self.x[j]+=np.outer(G,self.prev[j])+np.outer(J,(a-self.prev[j])/dt);variance=3.6e-5
                else:variance=.05**2
                self.cov[j]=np.array([F@P@F.T+variance*np.outer(G,G) for P in self.cov[j]])
            self.z=F@self.z+np.outer(G,self.last_d)+np.outer(J,(d-self.last_d)/dt)
            self.clock+=dt
        self.last=int(stamp);self.last_d=d.copy();self.prev=[None if a is None else a.copy() for a in acc];self.count+=1
        self.missing=[n+int(a is None) for n,a in zip(self.missing,acc)]
        return dict(stamp_ns=int(stamp),clock_s=self.clock,rate_rad_s=self.model.w,bias_rate_rad_s=self.model.b,damping=self.model.damping,
            B_state=self.x[0].tolist(),P_state=self.x[1].tolist(),B_cov=self.cov[0].tolist(),P_cov=self.cov[1].tolist(),geometry_lp=self.z.tolist(),
            d_W=d.tolist(),d_dot_W=d_dot.tolist(),a_B_W=None if aB is None else list(aB),a_P_W=None if aP is None else list(aP),
            current_acceleration_valid=[a is not None for a in acc],missing_prediction_counts=self.missing.copy(),input_gaps=self.gaps.copy(),gap_count=len(self.gaps),sample_count=self.count,
            method='G2 separated-pole matched dual-inertial/FK increment',absolute_world_position_observable=False,constant_common_velocity_observable=False)


class TranslationOrigin:
    def __init__(self,base,reference_B,reference_P,variance_B,variance_P,count):
        self.g0=base['stage_g_translation'];g=self.g0;self.clock0=g['clock_s'];self.refs=np.array([reference_B,reference_P]);self.vars=np.array([variance_B,variance_P]);self.n=count
        self.model=Transfer(g['bias_rate_rad_s']/(2*np.pi),g['rate_rad_s']/(2*np.pi),g.get('damping',1.));self.weight=(self.vars[1]+1e-10)/(self.vars.sum(axis=0)+2e-10);self.reference=self.refs[0];self.last_diagnostics=None
    def get(self,base):
        from control import BaseReference
        g=base['stage_g_translation'];t=g['clock_s']-self.clock0
        if t<0:raise ValueError('translation origin clock rollback')
        m=self.model;F,G,_=m.transition(t);delta=[];cov=[]
        for j,k in enumerate(['B','P']):
            delta.append(np.asarray(g[k+'_state'])-F@np.asarray(self.g0[k+'_state'])-np.outer(G,self.refs[j]))
            cov.append(np.array([P-F@P0@F.T+v/max(1,self.n)*np.outer(G,G) for P,P0,v in zip(np.asarray(g[k+'_cov']),np.asarray(self.g0[k+'_cov']),self.vars[j])]))
        dp=np.array(g['d_W'])-self.g0['d_W'];dz=np.asarray(g['geometry_lp'])-F@np.asarray(self.g0['geometry_lp'])-np.outer(G,self.g0['d_W'])
        hd=dp+m.Ch@dz;hdv=np.asarray(g['d_dot_W'])+m.Ch@(m.A@dz+np.outer(m.B,dp))
        v0=np.asarray(self.g0['d_dot_W']);impulse=m.C@F@m.B;impulse_v=m.Cv@F@m.B
        pb=m.C@delta[0];vb=m.Cv@delta[0];pp=m.C@delta[1]-hd+impulse*v0;vp=m.Cv@delta[1]-hdv+impulse_v*v0
        p=self.weight*pb+(1-self.weight)*pp;v=self.weight*vb+(1-self.weight)*vp
        C=np.vstack([m.C,m.Cv]);sigma=np.zeros((6,6))
        for i in range(3):
            c=C@(self.weight[i]**2*cov[0][i]+(1-self.weight[i])**2*cov[1][i])@C.T
            sigma[i,i]=max(0.,c[0,0]);sigma[i+3,i+3]=max(0.,c[1,1]);sigma[i,i+3]=sigma[i+3,i]=c[0,1]
        self.last_diagnostics=dict(position_W_m=p.tolist(),velocity_W_m_s=v.tolist(),weight_B=self.weight.tolist(),baseline_samples=self.n,
            bias_corner_hz=m.b/(2*np.pi),integration_corner_hz=m.w/(2*np.pi),activation_elapsed_s=t,
            covariance_p_v_conditional=sigma.tolist(),covariance_scope='sample/mean noise only; excludes bias drift and geometry/mount/gravity error',
            current_acceleration_valid=g['current_acceleration_valid'],missing_prediction_counts=g['missing_prediction_counts'],geometry_filtered_increment_W_m=hd.tolist(),
            initialization_assumption='declared stationary Base baseline; no online ZUPT',position_absolute_observable=False,constant_velocity_observable=False,
            unfiltered_B_a_W=g['a_B_W'],unfiltered_P_a_W=g['a_P_W'])
        return BaseReference(g['stamp_ns'],np.asarray(base['R_WB']),p,v,np.asarray(base['omega_B']),'band_limited')

