"""Bounded dual-inertial/FK disturbance, explicitly NOT absolute position.

Acceleration -> position: s/(s+w)^3; ideal position -> estimate:
H(s)=(s/(s+w))^3. All three corners are equal (0.08Hz default), rather
than E1's 0.08/0.15/0.15Hz. DC is unobservable: washout remains explicit.
A rejected unbounded-integrator candidate is in experimental_integrator.py.
"""
import numpy as np
from scipy.special import gammainc


def transitions(rate,t):
    x=rate*t;e=np.exp(-x)
    F=e*np.array([[1.,0,0],[-t,1,0],[-.5*t*t,t,1]])
    G=np.array([-np.expm1(-x),t*e,.5*t*t*e])
    # Integral of the constant-input gain, for exact causal first-order hold.
    I0=-np.expm1(-x)/rate;I1=gammainc(2,x)/rate**2;I2=2*gammainc(3,x)/rate**3
    J=np.array([t-I0,I1,.5*I2])
    return F,G,J


def geometry_transition(rate,t):
    x=rate*t;e=np.exp(-x);F=e*np.array([[1,0,0],[x,1,0],[.5*x*x,x,1]])
    G=np.array([gammainc(1,x),gammainc(2,x),gammainc(3,x)])
    I0=gammainc(1,x)/rate;I1=gammainc(2,x)/rate**2;I2=2*gammainc(3,x)/rate**3
    J=np.array([t-I0,t-I0-rate*I1,t-I0-rate*I1-.5*rate*rate*I2])
    return F,G,J


class IncrementFilter:
    def __init__(self,rate):
        self.rate=rate;self.x=np.zeros((3,3));self.clock=0.;self.cov=np.zeros((3,3,3));self.last_a=None
    def step(self,a,dt,variance):
        F,G,J=transitions(self.rate,dt);a=np.asarray(a);prev=a if self.last_a is None else self.last_a
        self.x=F@self.x+np.outer(G,prev)+np.outer(J,(a-prev)/dt)
        self.cov=np.array([F@p@F.T+max(float(v),1e-10)*np.outer(G,G) for p,v in zip(self.cov,variance)])
        self.clock+=dt;self.last_a=a.copy()


class DualTranslation:
    def __init__(self,corner_hz=.08):
        if not 0<corner_hz<=.15:raise ValueError('positive declared finite-band corner required')
        self.rate=2*np.pi*corner_hz;self.B=IncrementFilter(self.rate);self.P=IncrementFilter(self.rate)
        self.z=None;self.last=None;self.last_d=None;self.count=0;self.gaps=[];self.missing_counts=[0,0]
    def step(self,stamp,aB,aP,d,d_dot):
        d=np.asarray(d);d_dot=np.asarray(d_dot)
        aB=None if aB is None else np.asarray(aB);aP=None if aP is None else np.asarray(aP)
        if not all(np.isfinite(x).all() for x in [d,d_dot]+[a for a in [aB,aP] if a is not None]):raise ValueError('invalid dual mechanical input')
        if self.last is None:
            self.last=stamp;self.z=np.tile(d,(3,1));self.B.last_a=None if aB is None else aB.copy();self.P.last_a=None if aP is None else aP.copy()
        else:
            dt=(stamp-self.last)*1e-9
            if dt<=0:raise ValueError(f'invalid dual translation source interval dt={dt:.9f}s')
            if dt>.1:self.gaps.append(dict(start_ns=self.last,end_ns=stamp,duration_s=dt))
            F,G,_=transitions(self.rate,dt)
            for filt,a in [(self.B,aB),(self.P,aP)]:
                if dt<=.1 and a is not None:filt.step(a,dt,[3.6e-5]*3)
                else:
                    # Missing input is a process prediction, NOT a zero-valued
                    # accelerometer observation or a carried-forward message.
                    filt.x=F@filt.x;filt.clock+=dt;filt.last_a=None if a is None else a.copy()
                    filt.cov=np.array([F@P@F.T+.05**2*np.outer(G,G) for P in filt.cov])
            F,G,J=geometry_transition(self.rate,dt)
            self.z=F@self.z+np.outer(G,self.last_d)+(np.outer(J,(d-self.last_d)/dt) if dt<=.1 else 0.);self.last=stamp
        self.missing_counts=[n+int(a is None) for n,a in zip(self.missing_counts,[aB,aP])]
        self.last_d=d.copy();self.count+=1
        return dict(stamp_ns=stamp,rate_rad_s=self.rate,clock_s=self.B.clock,
            B_state=self.B.x.tolist(),P_state=self.P.x.tolist(),B_cov=self.B.cov.tolist(),P_cov=self.P.cov.tolist(),
            geometry_lp=self.z.tolist(),d_W=d.tolist(),d_dot_W=d_dot.tolist(),a_B_W=None if aB is None else aB.tolist(),a_P_W=None if aP is None else aP.tolist(),current_acceleration_valid=[aB is not None,aP is not None],
            sample_count=self.count,missing_prediction_counts=self.missing_counts.copy(),input_gaps=self.gaps.copy(),gap_count=len(self.gaps),absolute_world_position_observable=False,constant_common_velocity_observable=False,
            method='dual calibrated mechanical accelerations + matched finite-band FK relative constraint')


class TranslationOrigin:
    def __init__(self,base,reference_B,reference_P,variance_B,variance_P,count,allow_missing_propagation=True):
        g=base['stage_g_translation'];self.g0=g;self.rate=float(g['rate_rad_s']);self.clock0=g['clock_s']
        self.allow_missing_propagation=allow_missing_propagation
        self.refs=[np.asarray(reference_B),np.asarray(reference_P)]
        self.variance_B=np.asarray(variance_B);self.variance_P=np.asarray(variance_P);self.n=count
        self.weight_B=(self.variance_P+1e-10)/(self.variance_B+self.variance_P+2e-10)
        self.reference=np.asarray(reference_B);self.last_diagnostics=None
    def get(self,base):
        from control import BaseReference
        g=base['stage_g_translation'];t=g['clock_s']-self.clock0
        if t<0:raise ValueError('translation clock rollback')
        post_origin_gap=g.get('gap_count',0)>self.g0.get('gap_count',0)
        if post_origin_gap and not self.allow_missing_propagation:raise ValueError('mechanical feedback unavailable: dual inertial input gap after activation')
        F,G,_=transitions(self.rate,t);delta=[];cov=[]
        for j,key in enumerate(['B','P']):
            x0=np.array(self.g0[key+'_state']);ref=F@x0+np.outer(G,self.refs[j]);delta.append(np.array(g[key+'_state'])-ref)
            P=np.array(g[key+'_cov']);P0=np.array(self.g0[key+'_cov']);var=self.variance_B if j==0 else self.variance_P
            cov.append(np.array([p-F@p0@F.T+(v/max(1,self.n))*np.outer(G,G) for p,p0,v in zip(P,P0,var)]))
        C=np.array([[0,0,1],[0,1,-self.rate]])
        bp=C@delta[0];pp=C@delta[1]
        # Declared Base static origin only; preserve measured relative velocity.
        w=self.rate;x=w*t;e=np.exp(-x);v0=np.asarray(self.g0['d_dot_W'])
        pp[0]+=(t-.5*w*t*t)*e*v0;pp[1]+=(1-2*x+.5*x*x)*e*v0
        Fg,Gg,_=geometry_transition(w,t);d0=np.array(self.g0['d_W'])
        zref=Fg@np.array(self.g0['geometry_lp'])+np.outer(Gg,d0)
        dz=np.array(g['geometry_lp'])-zref;dd=np.array(g['d_W'])-d0
        hd=dd-3*dz[0]+3*dz[1]-dz[2]
        hd_dot=np.array(g['d_dot_W'])-3*w*(dd-dz[0])+3*w*(dz[0]-dz[1])-w*(dz[1]-dz[2])
        weight=self.weight_B;p=weight*bp[0]+(1-weight)*(pp[0]-hd);v=weight*bp[1]+(1-weight)*(pp[1]-hd_dot)
        Sigma=np.zeros((6,6))
        for i in range(3):
            c=C@(weight[i]**2*cov[0][i]+(1-weight[i])**2*cov[1][i])@C.T
            Sigma[i,i]=max(c[0,0],0);Sigma[i+3,i+3]=max(c[1,1],0);Sigma[i,i+3]=Sigma[i+3,i]=c[0,1]
        self.last_diagnostics=dict(position_W_m=p.tolist(),velocity_W_m_s=v.tolist(),weight_B=weight.tolist(),baseline_samples=self.n,
            activation_elapsed_s=t,post_origin_missing_propagation=post_origin_gap,current_acceleration_valid=g.get('current_acceleration_valid'),missing_prediction_counts=g.get('missing_prediction_counts'),input_gaps=g.get('input_gaps',[]),covariance_p_v_conditional=Sigma.tolist(),geometry_filtered_increment_W_m=hd.tolist(),
            covariance_scope='conditional sensor sample noise + static mean uncertainty; excludes unobservable common bias drift and FK/model error',
            initialization_assumption='operator stationary baseline; no online ZUPT',position_absolute_observable=False,
            constant_velocity_observable=False,position_leak=True,acceleration_washout=True,corner_hz=w/(2*np.pi),
            unfiltered_B_a_W=g['a_B_W'],unfiltered_P_a_W=g['a_P_W'])
        return BaseReference(g['stamp_ns'],np.array(base['R_WB']),p,v,np.array(base['omega_B']),'band_limited')
