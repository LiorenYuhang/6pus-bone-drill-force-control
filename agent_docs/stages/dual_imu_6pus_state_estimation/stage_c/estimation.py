"""Causal per-axis geometry and continuous mechanical-coordinate observer.

No instantaneous pose injection, no zero-velocity detector, no future interpolation.
The complementary observer is not claimed to be an independent Kalman sensor.
"""
from collections import deque
import numpy as np
from reuse_c import *

class CausalLine:
    def __init__(self,window=.10,floor=25e-6/np.sqrt(12)):self.samples=deque();self.window=window;self.floor=floor
    def push(self,t,y):
        if self.samples and t<=self.samples[-1][0]:return False
        self.samples.append((t,np.asarray(y,float)))
        while len(self.samples)>3 and self.samples[0][0]<t-self.window:self.samples.popleft()
        return True
    def at(self,t):
        if len(self.samples)<3 or t<self.samples[-1][0]-1e-12 or t-self.samples[-1][0]>.15:return None
        times=np.array([r[0] for r in self.samples])
        if np.any(np.diff(times)>.15):return None
        y=np.array([r[1] for r in self.samples]);dt=times-t
        X=np.column_stack([np.ones(len(dt)),dt]);w=np.ones(len(dt))
        coef=np.linalg.lstsq(X,y,rcond=None)[0]
        # Quantization is retained. Huber weights bound isolated glitches; no deletion.
        for _ in range(2):
            residual=y-X@coef;scale=np.maximum(np.median(np.abs(residual),axis=0)*1.4826,self.floor)
            score=np.max(np.abs(residual/scale),axis=-1) if residual.ndim>1 else np.abs(residual/scale)
            w=np.minimum(1.,2.5/np.maximum(score,1e-12));coef=np.linalg.lstsq(X*np.sqrt(w[:,None]),y*np.sqrt(w)[:,None] if y.ndim>1 else y*np.sqrt(w),rcond=None)[0]
        inv=np.linalg.pinv(X.T@(w[:,None]*X));residual=y-X@coef
        variance=np.maximum(np.mean(residual**2,axis=0),25e-6**2/12)
        return coef[0],coef[1],inv,variance,float(times[-1]),float(times[-1]-times[0])

class GeometryStream:
    def __init__(self,geometry,window=.10):
        self.a=geometry['actuator'];self.axes=[CausalLine(window) for _ in range(6)]
        self.baseline=Analytical6PusKinematicsBaseline();self.guess=None;self.latest=None;self.rejections=[]
    def ingest(self,row,origin):
        # An explicitly failed current observation must not retain a valid flag
        # from the preceding frame. No-arrival propagation is handled by at().
        self.latest=None;raw=row['raw']
        try:rx=np.asarray(raw.get('per_axis_rx_done_monotonic_ns',[]),np.int64);steps=np.asarray(raw.get('raw_steps',[]),float)
        except (TypeError,ValueError,OverflowError):
            self.rejections.append(dict(stamp=row['monotonic_ns'],reason='malformed_axis_fields'));return None
        if len(rx)!=6 or len(steps)!=6 or not np.isfinite(steps).all() or np.any(rx>row['monotonic_ns']) or np.any(rx<=0):
            self.rejections.append(dict(stamp=row['monotonic_ns'],reason='invalid_axis_fields_or_future_rx'));self.latest=None;return None
        if any(raw.get('fault_codes',[0]*6)):
            self.rejections.append(dict(stamp=row['monotonic_ns'],reason='motor_fault'));self.latest=None;return None
        t=(row['monotonic_ns']-origin)*1e-9
        for i in range(6):
            q=self.a['operating_home_stroke_m'][i]+(steps[i]-self.a['operating_home_raw_steps'][i])*self.a['meters_per_step']
            self.axes[i].push((int(rx[i])-origin)*1e-9,q)
        fits=[a.at(t) for a in self.axes]
        if any(f is None for f in fits):return None
        q=np.array([f[0] for f in fits]);qd=np.array([f[1] for f in fits])
        from pus6_kinematics.kinematics_interface import KinematicsError
        try:f=self.baseline.kin.forward_kinematics_with_metrics(q,initial_guess=self.guess)
        except (ValueError,KinematicsError,np.linalg.LinAlgError) as exc:
            self.rejections.append(dict(stamp=row['monotonic_ns'],reason='fk_exception: '+str(exc)));return None
        if not f.converged:self.rejections.append(dict(stamp=row['monotonic_ns'],reason='fk_failed'));return None
        self.guess=f.pose;J,Jn=self.baseline.compute_constraint_jacobian(q,f.pose);S=np.linalg.solve(J,np.eye(6));twist=S@qd
        Cq=np.diag([float(f[2][0,0]*f[3]) for f in fits]);Cv=np.diag([float(f[2][1,1]*f[3]) for f in fits]);Ccross=np.diag([float(f[2][0,1]*f[3]) for f in fits])
        C=np.block([[S@Cq@S.T,S@Ccross@S.T],[S@Ccross.T@S.T,S@Cv@S.T]])
        C+=np.diag([1e-8]*3+[np.deg2rad(.1)**2]*3+[1e-8]*3+[1e-5]*3)
        self.latest=dict(t=t,stamp=row['monotonic_ns'],p=np.asarray(f.position_m),R=np.asarray(f.rotation_matrix),v=twist[:3],omega=twist[3:],
            q=q,qd=qd,covariance=(C+C.T)/2,axis_rx_ns=rx,axis_age_ms=(row['monotonic_ns']-rx)*1e-6,
            source_available_ns=row['monotonic_ns'],scan_span_ms=(max(rx)-min(rx))*1e-6,condition=np.linalg.cond(Jn),
            fit_span_s=[f[5] for f in fits],extrapolated=True,noncausal=False)
        return self.latest
    def at(self,t):
        g=self.latest
        if g is None or t<g['t']-1e-12 or t-g['t']>.15:return None
        dt=max(0.,t-g['t']);return dict(g,p=g['p']+g['v']*dt,R=exp(g['omega']*dt)@g['R'])

class MechanicalObserver:
    def __init__(self,b,accel_gain=1.,frequency_hz=5.,bias_tau=1.,gyro_aiding=True):
        self.e=extrinsics(b);self.bias=b['biases'];self.accel_gain=accel_gain;self.wn=2*np.pi*frequency_hz;self.bias_tau=bias_tau;self.gyro_aiding=gyro_aiding
        self.p=self.v=self.R=None;self.epoch=None;self.abias=np.zeros(3);self.omega=np.zeros(3);self.last_accel=np.zeros(3)
        self.gyros=[CausalLine(.06,.004),CausalLine(.06,.004)];self.last_sources=[None,None];self.a_raw=None;self.accel_lp=np.zeros(3);self.accel_components=np.zeros((4,3))
    def inertial(self,raw,sources,t):
        g=[];alphas=[]
        for i,(key,C) in enumerate([('B',self.e.C_B_IB),('P',self.e.C_P_IP)]):
            if raw['g'+key] is None:return None
            w=C@(raw['g'+key]-np.asarray(self.bias['gyro_bias_'+key]));g.append(w)
            if sources['g'+key]!=self.last_sources[i]:
                self.gyros[i].push(float(sources['g'+key]),w);self.last_sources[i]=sources['g'+key]
            fit=self.gyros[i].at(t);alphas.append(None if fit is None else fit[1])
        return g,alphas
    def advance(self,t,raw,sources,geometry):
        rates=self.inertial(raw,sources,t)
        if self.p is None:
            if geometry is None:return False
            self.p=geometry['p'].copy();self.v=geometry['v'].copy();self.R=geometry['R'].copy();self.epoch=t
            return True
        remaining=t-self.epoch
        if remaining<0:raise ValueError('nonmonotonic observer time')
        while remaining>1e-10:
            dt=min(.005,remaining);g=geometry
            ap=np.zeros(3);a_valid=False
            if rates is not None:
                (wB,wP),alpha=rates
                self.omega=self.R@wP-wB
                if self.accel_gain and all(x is not None for x in alpha) and raw['aB'] is not None and raw['aP'] is not None:
                    fB=self.e.C_B_IB@(raw['aB']-np.asarray(self.bias['accel_bias_B']));fP=self.e.C_P_IP@(raw['aP']-np.asarray(self.bias['accel_bias_P']))
                    aB,aP=alpha
                    ap=self.R@fP-fB-np.cross(aB,self.p)-np.cross(wB,np.cross(wB,self.p))-2*np.cross(wB,self.v)
                    ap-=self.R@(np.cross(aP,self.e.l_P_m)+np.cross(wP,np.cross(wP,self.e.l_P_m)))
                    ap+=np.cross(aB,self.e.l_B_m)+np.cross(wB,np.cross(wB,self.e.l_B_m))
                    self.accel_components=np.array([self.R@fP-fB,-np.cross(aB,self.p)-np.cross(wB,np.cross(wB,self.p))-2*np.cross(wB,self.v),-self.R@(np.cross(aP,self.e.l_P_m)+np.cross(wP,np.cross(wP,self.e.l_P_m)))+np.cross(aB,self.e.l_B_m)+np.cross(wB,np.cross(wB,self.e.l_B_m)),ap])
                    self.a_raw=ap.copy();self.abias+=(-np.expm1(-dt/self.bias_tau))*(ap-self.abias)
                    self.accel_lp+=(-np.expm1(-dt/.03))*((ap-self.abias)-self.accel_lp)
                    ap=self.accel_lp*self.accel_gain;a_valid=True
            elif g is not None:self.omega=g['omega'].copy()
            if not self.gyro_aiding and g is not None:self.omega=g['omega'].copy()
            if g is not None:
                acceleration=ap+self.wn**2*(g['p']-self.p)+2*self.wn*(g['v']-self.v)
                angular=self.omega+12.*log(g['R']@self.R.T)
            else:acceleration=ap;angular=self.omega
            # Position and velocity come from the SAME continuous dynamics.
            self.p+=self.v*dt+.5*acceleration*dt*dt;self.v+=acceleration*dt
            self.R=exp(angular*dt)@self.R;self.omega=angular;self.last_accel=acceleration
            self.epoch+=dt;remaining=t-self.epoch
        return True
    def unified(self,stamp,g,age,valid):
        quality='normal' if g is not None and valid else 'degraded' if g is not None else 'missing_propagation'
        C=None
        if g is not None:
            delta=np.r_[g['p']-self.p,log(g['R']@self.R.T),g['v']-self.v,g['omega']-self.omega]
            C=g['covariance']+np.diag(delta*delta)
        return UnifiedState(state_stamp=int(stamp),publish_stamp=__import__('time').monotonic_ns(),r_BP_m=self.p.copy(),R_BP=self.R.copy(),rdot_BP_m_s=self.v.copy(),
            omega_rel_B_rad_s=self.omega.copy(),covariance=C,quality=quality,data_age=age,
            measurement_validity=dict(kinematic=g is not None,inertial=valid,world_translation=False),source='Stage_C_causal_mechanical_complementary_observer')
