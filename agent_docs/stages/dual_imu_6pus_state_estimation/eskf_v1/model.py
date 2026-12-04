"""21D left-error endpoint ESKF, with measured extrinsics required.

Order: d_B, w_B, theta_B, bg_IB, bg_IP, ba_IB, ba_IP (each 3).
d is IMU-center separation, w is transport velocity, NOT mechanical p/pdot.
"""
from dataclasses import dataclass, field
import numpy as np
from reuse import hat, exp, log, left_jacobian

D=slice(0,3); W=slice(3,6); T=slice(6,9)
GB=slice(9,12); GP=slice(12,15); AB=slice(15,18); AP=slice(18,21)


@dataclass
class Extrinsics:
    C_B_IB: np.ndarray
    C_P_IP: np.ndarray
    l_B_m: np.ndarray
    l_P_m: np.ndarray
    status: str = 'unavailable'

    def __post_init__(self):
        from interfaces import rotation
        for name in ['C_B_IB','C_P_IP']:
            if getattr(self,name) is None: raise ValueError('missing installation rotation')
            setattr(self,name,rotation(getattr(self,name)))
        for name in ['l_B_m','l_P_m']:
            a=np.asarray(getattr(self,name),float)
            if a.shape!=(3,) or not np.isfinite(a).all():raise ValueError('measured lever arm required')
            setattr(self,name,a)
        if self.status not in ('measured','synthetic_known'):
            raise ValueError('unvalidated candidates cannot enable calibrated endpoint propagation')


@dataclass
class Noise:
    # Effective continuous PSDs, conditional sample_cov*dt plus declared model floors.
    gyro_B: np.ndarray = field(default_factory=lambda: np.eye(3)*1e-8)
    gyro_P: np.ndarray = field(default_factory=lambda: np.eye(3)*1e-8)
    accel_B: np.ndarray = field(default_factory=lambda: np.eye(3)*1e-5)
    accel_P: np.ndarray = field(default_factory=lambda: np.eye(3)*1e-5)
    gyro_bias_rw: float = 2e-5
    accel_bias_rw: float = 2e-4

    def matrix(self):
        Q=np.zeros((24,24))
        for k,c in enumerate([self.gyro_B,self.gyro_P,self.accel_B,self.accel_P]):Q[3*k:3*k+3,3*k:3*k+3]=c
        for k,s in enumerate([self.gyro_bias_rw]*2+[self.accel_bias_rw]*2):Q[12+3*k:15+3*k,12+3*k:15+3*k]=np.eye(3)*s*s
        return Q


@dataclass
class State:
    d: np.ndarray
    w: np.ndarray
    R: np.ndarray
    bgB: np.ndarray = field(default_factory=lambda:np.zeros(3))
    bgP: np.ndarray = field(default_factory=lambda:np.zeros(3))
    baB: np.ndarray = field(default_factory=lambda:np.zeros(3))
    baP: np.ndarray = field(default_factory=lambda:np.zeros(3))

    def copy(self):return State(*[getattr(self,n).copy() for n in ['d','w','R','bgB','bgP','baB','baP']])


def inject(s, dx):
    s.d+=dx[D];s.w+=dx[W];s.R=exp(dx[T])@s.R
    for key,sl in [('bgB',GB),('bgP',GP),('baB',AB),('baP',AP)]:setattr(s,key,getattr(s,key)+dx[sl])


def inputs(s, e, raw):
    return (e.C_B_IB@(raw['gB']-s.bgB),e.C_P_IP@(raw['gP']-s.bgP),
            e.C_B_IB@(raw['aB']-s.baB),e.C_P_IP@(raw['aP']-s.baP))


def linearize(s,e,raw):
    b,p,fb,fp=inputs(s,e,raw);C=e.C_B_IB;RC=s.R@e.C_P_IP
    F=np.zeros((21,21));G=np.zeros((21,24))
    F[D,D]=-hat(b);F[D,W]=np.eye(3);F[D,GB]=-hat(s.d)@C
    F[W,W]=-hat(b);F[W,T]=-hat(s.R@fp);F[W,GB]=-hat(s.w)@C
    F[W,AB]=C;F[W,AP]=-RC
    F[T,T]=-hat(b);F[T,GB]=C;F[T,GP]=-RC
    G[D,0:3]=-hat(s.d)@C;G[W,0:3]=-hat(s.w)@C;G[T,0:3]=C
    G[T,3:6]=-RC;G[W,6:9]=C;G[W,9:12]=-RC
    G[9:21,12:24]=np.eye(12)
    return F,G


def discretize(F,L,dt):
    """2nd-order Phi; PSD quadrature Qd matches integral through O(dt^3)."""
    A=F*dt;Phi=np.eye(len(F))+A+.5*A@A;M=np.eye(len(F))+.5*A
    Q=M@L@M.T*dt+(F@L@F.T)*(dt**3/12)
    return Phi,(Q+Q.T)/2


def nominal_step(s,e,raw,dt):
    b,p,fb,fp=inputs(s,e,raw)
    dm=s.d+.5*dt*(s.w-np.cross(b,s.d))
    wm=s.w+.5*dt*(s.R@fp-fb-np.cross(b,s.w))
    Rm=exp(-b*dt/2)@s.R@exp(p*dt/2)
    s.d+=dt*(wm-np.cross(b,dm));s.w+=dt*(Rm@fp-fb-np.cross(b,wm))
    s.R=exp(-b*dt)@s.R@exp(p*dt)


def pose(s,e):return s.d-s.R@e.l_P_m+e.l_B_m,s.R


def pose_H(s,e):
    H=np.zeros((6,21));H[:3,D]=np.eye(3);H[:3,T]=hat(s.R@e.l_P_m);H[3:,T]=np.eye(3)
    return H


def mechanical(s,e,raw):
    b=e.C_B_IB@(raw['gB']-s.bgB);p=e.C_P_IP@(raw['gP']-s.bgP)
    pout,R=pose(s,e);B=R@e.l_P_m;A=R@np.cross(p,e.l_P_m)
    v=s.w-np.cross(b,s.d)-A+np.cross(b,B);omega=R@p-b
    J=np.zeros((12,21));J[:3,D]=np.eye(3);J[:3,T]=hat(B);J[3:6,T]=np.eye(3)
    J[6:9,W]=np.eye(3);J[6:9,D]=-hat(b);J[6:9,T]=hat(A)-hat(b)@hat(B)
    J[6:9,GB]=-hat(s.d-B)@e.C_B_IB;J[6:9,GP]=-R@hat(e.l_P_m)@e.C_P_IP
    J[9:12,T]=-hat(R@p);J[9:12,GB]=e.C_B_IB;J[9:12,GP]=-R@e.C_P_IP
    return pout,R,v,omega,J


def kalman(P,H,res,Rm,gate=22.4577444848):
    S=H@P@H.T+Rm
    try:
        solved=np.linalg.solve(S,res);nis=float(res@solved)
        if not np.isfinite(nis) or (gate is not None and nis>gate):return None,P,nis
        K=np.linalg.solve(S,H@P).T;dx=K@res;I=np.eye(len(P))-K@H
        new=I@P@I.T+K@Rm@K.T
        return dx,(new+new.T)/2,nis
    except np.linalg.LinAlgError:return None,P,float('inf')


class EndpointESKF:
    def __init__(self,state,extrinsics,noise,P=None,gate=22.4577444848,fixed_base=False,gyro_sample_cov=None,robust_pose=False):
        self.state=state;self.e=extrinsics;self.noise=noise;self.Qc=noise.matrix();self.gate=gate
        self.fixed_base=fixed_base;self.robust_pose=robust_pose
        self.gyro_sample_cov=gyro_sample_cov or (noise.gyro_B/.005,noise.gyro_P/.005)
        self.P=np.diag(np.r_[np.full(3,.002**2),np.full(3,.03**2),np.full(3,.02**2),
            np.full(6,.003**2),np.full(6,.1**2)]) if P is None else P.copy()

    def predict(self,raw,dt):
        if not 0<dt<=.025:raise ValueError('propagation step outside supported interval')
        if any(raw.get(k) is None for k in ['gB','gP','aB','aP']):raise ValueError('complete calibrated inertial pair required')
        raw=self.effective_input(raw)
        F,G=linearize(self.state,self.e,raw)
        if self.fixed_base:
            F[:,GB]=0;F[:,AB]=0;G[:,0:3]=0;G[:,6:9]=0
        Phi,Q=discretize(F,G@self.Qc@G.T,dt)
        nominal_step(self.state,self.e,raw,dt);self.P=Phi@self.P@Phi.T+Q;self.P=(self.P+self.P.T)/2
        return Phi

    def predict_missing(self,dt):
        # Missing input is not a zero-valued IMU observation. This is an explicit
        # zero-mean unknown-input prior with inflated covariance, not inertial aiding.
        F=np.zeros((21,21));F[D,W]=np.eye(3);L=np.zeros((21,21))
        L[W,W]=np.eye(3)*.2**2;L[T,T]=np.eye(3)*.2**2
        Phi,Q=discretize(F,L,dt);self.state.d+=self.state.w*dt;self.P=Phi@self.P@Phi.T+Q
        self.P=(self.P+self.P.T)/2

    def predict_gyro_only(self,raw,dt):
        # Zero *differential acceleration prior*, NOT measured zero specific force.
        # Retain valid orientation/transport information from both gyros.
        u=dict(raw,aB=self.state.baB.copy(),aP=self.state.baP.copy())
        if self.fixed_base:u['gB']=self.state.bgB.copy()
        F,G=linearize(self.state,self.e,u)
        F[W,T]=0;F[W,AB]=0;F[W,AP]=0;G[W,6:12]=0
        if self.fixed_base:F[:,GB]=0;G[:,0:3]=0
        L=G@self.Qc@G.T;L[W,W]+=np.eye(3)*.2**2
        Phi,Q=discretize(F,L,dt);nominal_step(self.state,self.e,u,dt)
        self.P=Phi@self.P@Phi.T+Q;self.P=(self.P+self.P.T)/2

    def update(self,p,R,Rm):
        ph,Rh=pose(self.state,self.e);res=np.r_[p-ph,log(R@Rh.T)];H=pose_H(self.state,self.e)
        weight=1.;raw_nis=None
        if self.robust_pose:
            S=H@self.P@H.T+Rm
            raw_nis=float(res@np.linalg.solve(S,res))
            weight=min(1.,11./(5.+raw_nis))  # existing Student-t nu=5, six-dimensional pose
        dx,P,nis=kalman(self.P,H,res,Rm/max(weight,1e-12),None if self.robust_pose else self.gate)
        if dx is not None:
            inject(self.state,dx);J=np.eye(21);J[T,T]=left_jacobian(dx[T]);self.P=J@P@J.T;self.P=(self.P+self.P.T)/2
        result=dict(innovation=res,nis=nis,accepted=dx is not None)
        if self.robust_pose:result.update(nis=raw_nis,effective_nis=nis,robust_weight=weight,robust_policy='Student_t_nu5_one_step_IRLS')
        return result

    def output(self,raw):
        raw=self.effective_input(raw)
        p,R,v,w,J=mechanical(self.state,self.e,raw)
        B=R@self.e.l_P_m
        A=np.zeros((12,6));A[6:9,:3]=-hat(self.state.d-B)@self.e.C_B_IB
        A[6:9,3:]=-R@hat(self.e.l_P_m)@self.e.C_P_IP
        A[9:,:3]=self.e.C_B_IB;A[9:,3:]=-R@self.e.C_P_IP
        if self.fixed_base:A[:,:3]=0;J[:,GB]=0;J[:,AB]=0
        Cg=np.zeros((6,6));Cg[:3,:3]=self.gyro_sample_cov[0];Cg[3:,3:]=self.gyro_sample_cov[1]
        Cout=J@self.P@J.T+A@Cg@A.T
        return p,R,v,w,(Cout+Cout.T)/2

    def effective_input(self,raw):
        if not self.fixed_base:return raw
        return dict(raw,gB=self.state.bgB.copy(),aB=self.state.baB+self.e.C_B_IB.T@np.array([0.,0.,9.80665]))
