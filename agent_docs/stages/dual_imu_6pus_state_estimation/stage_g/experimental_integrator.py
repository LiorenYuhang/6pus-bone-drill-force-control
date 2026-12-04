"""REJECTED experimental candidate; never used by the Stage G runtime.

Dual inertial increment + FK consistency, without an absolute-position claim.

v_dot = a - lambda*v; p_dot = v. There is NO position leak and NO extra
acceleration washout. Ideal P_hat/P = s/(s+lambda): it cannot reverse the
steady sinusoidal in-phase sign as the old third-order high-pass can.
Common constant velocity/position and common accelerometer drift remain
unobservable. Initial velocity is assumed zero ONLY in the declared static
baseline; no runtime zero-velocity detector or imposed zero samples.
"""
import numpy as np


def coefficients(rate,dt):
    if rate==0:return 1.,dt,.5*dt*dt
    e=np.exp(-rate*dt);k=-np.expm1(-rate*dt)/rate
    h=(dt-k)/rate if rate*dt>1e-5 else dt*dt*(.5-rate*dt/6+(rate*dt)**2/24)
    return e,k,h


class IncrementFilter:
    def __init__(self,rate):
        self.rate=rate;self.x=np.zeros((2,3));self.clock=0.;self.cov=np.zeros((3,2,2));self.last_a=None
    def step(self,a,dt,variance):
        e,k,h=coefficients(self.rate,dt);old=self.x[0].copy();a=np.asarray(a)
        previous=a if self.last_a is None else self.last_a;slope=(a-previous)/dt
        j=dt**3/6-self.rate*dt**4/24+self.rate**2*dt**5/120 if self.rate*dt<1e-3 else (.5*dt*dt-h)/self.rate
        self.x[0]=e*old+k*previous+h*slope;self.x[1]+=k*old+h*previous+j*slope;self.clock+=dt;self.last_a=a.copy()
        F=np.array([[e,0],[k,1]]);G=np.array([k,h])
        self.cov=np.array([F@p@F.T+max(float(v),1e-10)*np.outer(G,G) for p,v in zip(self.cov,variance)])


class DualTranslation:
    def __init__(self,velocity_damping_hz=.01):
        if not 0<=velocity_damping_hz<=.05:raise ValueError('declared research damping range 0..0.05Hz')
        self.rate=2*np.pi*velocity_damping_hz;self.B=IncrementFilter(self.rate);self.P=IncrementFilter(self.rate)
        self.z=None;self.last=None;self.count=0
    def step(self,stamp,aB,aP,d,d_dot):
        aB=np.asarray(aB);aP=np.asarray(aP);d=np.asarray(d);d_dot=np.asarray(d_dot)
        if not np.isfinite(np.r_[aB,aP,d,d_dot]).all():raise ValueError('invalid dual mechanical input')
        if self.last is None:self.last=stamp;self.z=d.copy();self.B.last_a=aB.copy();self.P.last_a=aP.copy()
        else:
            dt=(stamp-self.last)*1e-9
            if not 0<dt<=.1:raise ValueError('invalid dual translation source interval')
            self.B.step(aB,dt,[3.6e-5]*3);self.P.step(aP,dt,[3.6e-5]*3)
            self.z+=(-np.expm1(-self.rate*dt))*(d-self.z);self.last=stamp
        self.count+=1
        return dict(stamp_ns=stamp,rate_rad_s=self.rate,clock_s=self.B.clock,
            B_state=self.B.x.tolist(),P_state=self.P.x.tolist(),B_cov=self.B.cov.tolist(),P_cov=self.P.cov.tolist(),
            geometry_lp=self.z.tolist(),d_W=d.tolist(),d_dot_W=d_dot.tolist(),a_B_W=aB.tolist(),a_P_W=aP.tolist(),
            sample_count=self.count,absolute_world_position_observable=False,constant_common_velocity_observable=False,
            method='dual calibrated mechanical accelerations + matched-filter FK relative constraint')


class TranslationOrigin:
    def __init__(self,base,reference_B,reference_P,variance_B,variance_P,count):
        g=base['stage_g_translation'];self.g0=g;self.rate=float(g['rate_rad_s']);self.clock0=g['clock_s']
        self.refs=[np.asarray(reference_B),np.asarray(reference_P)]
        self.variance_B=np.asarray(variance_B);self.variance_P=np.asarray(variance_P);self.n=count
        # Conditional independent sample variances; geometry consistency is
        # applied BEFORE combining, never a simple raw-IMU average.
        self.weight_B=(self.variance_P+1e-10)/(self.variance_B+self.variance_P+2e-10)
        self.reference=np.asarray(reference_B);self.last_diagnostics=None
    def get(self,base):
        from control import BaseReference
        g=base['stage_g_translation'];t=g['clock_s']-self.clock0
        if t<0:raise ValueError('translation clock rollback')
        e,k,h=coefficients(self.rate,t);delta=[];cov=[]
        F=np.array([[e,0],[k,1]]);G=np.array([k,h])
        for j,key in enumerate(['B','P']):
            x0=np.array(self.g0[key+'_state']);ref=np.vstack([e*x0[0]+k*self.refs[j],x0[1]+k*x0[0]+h*self.refs[j]])
            delta.append(np.array(g[key+'_state'])-ref)
            P=np.array(g[key+'_cov']);P0=np.array(self.g0[key+'_cov']);var=self.variance_B if j==0 else self.variance_P
            cov.append(np.array([p-F@p0@F.T+(v/max(1,self.n))*np.outer(G,G) for p,p0,v in zip(P,P0,var)]))
        # Only Base is assumed stationary at the declared activation baseline.
        # Preserve any measured Platform-relative initial velocity rather than
        # imposing two inconsistent zero inertial velocities.
        initial_d_dot=np.asarray(self.g0['d_dot_W'])
        delta[1][0]+=e*initial_d_dot;delta[1][1]+=k*initial_d_dot
        d0=np.array(self.g0['d_W']);z0=np.array(self.g0['geometry_lp']);zref=d0+(z0-d0)*e
        hd=(np.array(g['d_W'])-d0)-(np.array(g['geometry_lp'])-zref)
        hd_dot=np.array(g['d_dot_W'])-self.rate*hd
        w=self.weight_B
        p=w*delta[0][1]+(1-w)*(delta[1][1]-hd)
        v=w*delta[0][0]+(1-w)*(delta[1][0]-hd_dot)
        C=np.zeros((6,6))
        for i in range(3):
            c=w[i]**2*cov[0][i]+(1-w[i])**2*cov[1][i]
            C[i,i]=max(c[1,1],0);C[i+3,i+3]=max(c[0,0],0);C[i,i+3]=C[i+3,i]=c[1,0]
        self.last_diagnostics=dict(position_W_m=p.tolist(),velocity_W_m_s=v.tolist(),weight_B=w.tolist(),baseline_samples=self.n,
            activation_elapsed_s=t,covariance_p_v_conditional=C.tolist(),geometry_filtered_increment_W_m=hd.tolist(),
            covariance_scope='conditional sensor sample noise + static mean uncertainty; excludes unobservable common bias drift and FK/model error',
            initialization_assumption='operator stationary baseline, zero initial velocity only at activation; no online ZUPT',
            position_absolute_observable=False,constant_velocity_observable=False,position_leak=False,acceleration_washout=False)
        return BaseReference(g['stamp_ns'],np.array(base['R_WB']),p,v,np.array(base['omega_B']),'band_limited')
