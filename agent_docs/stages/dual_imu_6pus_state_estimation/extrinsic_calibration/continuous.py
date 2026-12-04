"""Offline continuous FK trajectory with derivatives on SO(3), no raw differencing."""
import numpy as np
from scipy.interpolate import LSQUnivariateSpline,UnivariateSpline
from scipy.spatial.transform import Rotation
from common import hat,exp,log


def jr_and_derivative(r,rd):
    """Right exponential Jacobian and its time derivative."""
    t=np.linalg.norm(r);K=hat(r);Kd=hat(rd);dot=float(r@rd)
    if t<1e-4:
        a=.5-t*t/24+t**4/720;b=1/6-t*t/120+t**4/5040
        ad=(-1/12+t*t/180)*dot;bd=(-1/60+t*t/1260)*dot
    else:
        a=(1-np.cos(t))/t**2;b=(t-np.sin(t))/t**3
        td=dot/t
        ad=(t*np.sin(t)-2*(1-np.cos(t)))/t**3*td
        bd=(t*(1-np.cos(t))-3*(t-np.sin(t)))/t**4*td
    return np.eye(3)-a*K+b*K@K,-ad*K-a*Kd+bd*K@K+b*(Kd@K+K@Kd)


class VectorSpline:
    def __init__(self,t,y,knot_s=.15):
        t=np.asarray(t);y=np.asarray(y)
        if len(t)<20 or np.any(np.diff(t)<=0) or not np.isfinite(y).all():raise ValueError('20+ increasing finite samples required')
        knots=np.arange(t[0]+knot_s,t[-1]-knot_s*.5,knot_s)
        # Common boundaries and quintic segments allow continuous derivatives.
        self.parts=[LSQUnivariateSpline(t,y[:,i],knots,k=5) if len(t)>len(knots)+6 else UnivariateSpline(t,y[:,i],k=5,s=0) for i in range(3)]
        self.start=float(t[0]);self.end=float(t[-1]);self.knot_s=knot_s
    def __call__(self,t,nu=0):
        t=np.asarray(t)
        if np.any(t<self.start-1e-10) or np.any(t>self.end+1e-10):raise ValueError('no spline extrapolation')
        return np.stack([p(t,nu=nu) for p in self.parts],axis=-1)


class PoseSpline:
    def __init__(self,t,p,R,knot_s=.15):
        R=np.asarray(R);self.R0=R[0];r=Rotation.from_matrix(self.R0.T@R).as_rotvec()
        # V1 uses one local chart, adequate for bounded platform calibration.
        if np.max(np.linalg.norm(r,axis=1))>2.5:raise ValueError('rotation exceeds local chart; split the motion')
        self.p=VectorSpline(t,p,knot_s);self.r=VectorSpline(t,r,knot_s)
        self.start=self.p.start;self.end=self.p.end;self.knot_s=knot_s
    def __call__(self,t):
        t=np.atleast_1d(t);r=self.r(t);rd=self.r(t,1);rdd=self.r(t,2)
        R=self.R0@Rotation.from_rotvec(r).as_matrix();theta=np.linalg.norm(r,axis=1);dot=np.sum(r*rd,axis=1)
        small=theta<1e-4;u=np.maximum(theta,1e-4)
        a=np.where(small,.5-theta**2/24+theta**4/720,(1-np.cos(u))/u**2)
        b=np.where(small,1/6-theta**2/120+theta**4/5040,(u-np.sin(u))/u**3)
        ad=np.where(small,(-1/12+theta**2/180)*dot,(u*np.sin(u)-2*(1-np.cos(u)))/u**4*dot)
        bd=np.where(small,(-1/60+theta**2/1260)*dot,(u*(1-np.cos(u))-3*(u-np.sin(u)))/u**5*dot)
        cross=np.cross(r,rd);cross2=np.cross(r,cross)
        omega=rd-a[:,None]*cross+b[:,None]*cross2
        alpha=rdd-ad[:,None]*cross-a[:,None]*np.cross(r,rdd)+bd[:,None]*cross2+b[:,None]*(np.cross(rd,cross)+np.cross(r,np.cross(r,rdd)))
        return dict(p=self.p(t),v=self.p(t,1),a=self.p(t,2),R=R,omega=omega,alpha=alpha)


def lever_matrix(omega,alpha):
    alpha=np.asarray(alpha);omega=np.asarray(omega);K=np.zeros((len(alpha),3,3))
    K[:,0,1]=-alpha[:,2];K[:,0,2]=alpha[:,1];K[:,1,0]=alpha[:,2]
    K[:,1,2]=-alpha[:,0];K[:,2,0]=-alpha[:,1];K[:,2,1]=alpha[:,0]
    return K+omega[:,:,None]*omega[:,None,:]-np.sum(omega*omega,axis=1)[:,None,None]*np.eye(3)
