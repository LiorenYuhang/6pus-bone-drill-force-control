"""Independent trigonometric rigid-body world data, with known nonzero transforms."""
import numpy as np
from scipy.spatial.transform import Rotation
from common import hat,exp,log


class TruthMotion:
    def __init__(self,seconds=42.,degenerate=False):self.start=0.;self.end=seconds;self.degenerate=degenerate
    def R(self,t):
        t=np.asarray(t);f=np.array([.31,.43,.57]);a=np.array([.18,.22,.25]);ph=np.array([.3,1.2,2.2])
        if self.degenerate:return np.broadcast_to(np.eye(3),t.shape+(3,3)).copy()
        return Rotation.from_euler('xyz',a*np.sin(2*np.pi*t[...,None]*f+ph)).as_matrix()
    def __call__(self,t):
        t=np.atleast_1d(t);f=np.array([.19,.23,.29]);a=np.array([.004,.005,.003]);ph=np.array([.1,.8,1.4]);w=2*np.pi*f
        p=np.array([0.,0.,.133])+a*np.sin(t[:,None]*w+ph);v=a*w*np.cos(t[:,None]*w+ph);acc=-a*w*w*np.sin(t[:,None]*w+ph)
        if self.degenerate:p=np.broadcast_to([0.,0.,.133],p.shape).copy();v*=0;acc*=0
        R=self.R(t);h=1e-4
        # Rotation differencing of independent analytic truth, not noisy 50Hz FK.
        def omega(s):
            left=self.R(s-h);right=self.R(s+h)
            return Rotation.from_matrix(np.swapaxes(left,-1,-2)@right).as_rotvec()/(2*h)
        wb=omega(t);alpha=(omega(t+h)-omega(t-h))/(2*h)
        return dict(p=p,v=v,a=acc,R=R,omega=wb,alpha=alpha)


def stage_a_data(seed=4,noise=.002,degenerate=False):
    rng=np.random.default_rng(seed);motion=TruthMotion(degenerate=degenerate)
    tg=np.arange(.12,motion.end-.12,.005);ta=tg+.001
    x=np.r_[[.28,-.19,.34],[.021,-.017,.031],[.0012,-.002,.0007],[.035,-.021,.046],[.13,-.22,-9.80332],.017]
    x[12:15]*=9.80665/np.linalg.norm(x[12:15]);C=exp(x[:3]);r=x[3:6]
    g=motion(tg+x[-1]);a=motion(ta+x[-1]);gyro=g['omega']@C+x[6:9]
    specific=[]
    for R,acc,w,alpha in zip(a['R'],a['a'],a['omega'],a['alpha']):
        specific.append(R.T@(acc-x[12:15])+np.cross(alpha,r)+np.cross(w,np.cross(w,r)))
    accel=np.asarray(specific)@C+x[9:12]
    return motion,(tg,gyro+rng.normal(0,noise*.12,gyro.shape)),(ta,accel+rng.normal(0,noise,accel.shape)),x


def stage_b_data(seed=5,noise=.002):
    rng=np.random.default_rng(seed);motion=TruthMotion(seconds=35.)
    tb=np.arange(.15,34.8,.005);tp=tb+.001;ta=tb+.0006;tpa=tb+.0015
    C=exp([-.34,.24,.18]);r=np.array([.04,-.03,.15]);bgB=np.array([-.001,.002,.0012]);baB=np.array([-.02,.03,.04])
    bgP=np.array([.0012,-.002,.0007]);baP=np.array([.035,-.021,.046]);delta=-.013
    def f(t):
        q=motion(t);return np.einsum('nji,nj->ni',q['R'],q['a']-np.array([0.,0.,-9.80665]))
    gb=motion(tb)['omega']+bgB;gp=motion(tp+delta)['omega']@C+bgP;ab=f(ta)+baB
    q=motion(tpa+delta);lever=np.asarray([np.cross(a,r)+np.cross(w,np.cross(w,r)) for w,a in zip(q['omega'],q['alpha'])]);ap=(f(tpa+delta)+lever)@C+baP
    channels=[]
    for t,y,s in [(tb,gb,noise*.12),(tp,gp,noise*.12),(ta,ab,noise),(tpa,ap,noise)]:channels.append((t,y+rng.normal(0,s,y.shape)))
    truth=dict(C=C,r=r,bgB=bgB,baB=baB,bgP=bgP,baP=baP,offset=delta)
    return channels,truth
