"""V5.1 relative error state with exact held-input Jacobians and a fixed FK nuisance."""
from dataclasses import dataclass

import numpy as np
from scipy.spatial.transform import Rotation

from feedback import DualGyro
from v5_filter import DualGyroV5, cross_matrix as cross, IMU_AGE_NS

I = np.eye(3)
POS, VEL, ROT, BA = (slice(i,i+3) for i in (0,3,6,9))
MEAS = [0,1,2,6,7,8]


@dataclass(frozen=True)
class Settings51:
    accel_weight: float = .35
    fixed_fk_steps: float = 1.
    accel_bias: bool = True
    exact_jacobians: bool = True
    lever_arms: bool = True


def jl(x):
    """Left differential of exp, including its continuous limit at zero."""
    a2 = float(x@x)
    X = cross(x)
    if a2 < 1e-8:
        a, b = .5-a2/24., 1./6-a2/120.
    else:
        theta = np.sqrt(a2)
        a, b = (1-np.cos(theta))/a2, (theta-np.sin(theta))/(a2*theta)
    return I + a*X + b*(X@X)


def centripetal_jacobian(w, arm):
    W = cross(w)
    return -cross(W@arm)-W@cross(arm)


def inertial(pos, vel, R, u, lever, gamma, bias):
    b,p,fb,fp,ab,ap = u
    lb,lp = lever
    B,P = cross(b),cross(p)
    ab_mat = cross(ab)+B@B
    b_arm = lb-pos
    fp_corrected = fp-(cross(ap)+P@P)@lp
    force = R@fp_corrected
    accel = gamma*(force-fb+ab_mat@b_arm-2*B@vel)-bias
    means = (-gamma*ab_mat, -2*gamma*B, -gamma*cross(force))
    input_derivatives = gamma*np.column_stack((centripetal_jacobian(b,b_arm)+2*cross(vel),
        -R@centripetal_jacobian(p,lp), -I, R, -cross(b_arm), R@cross(lp)))
    return accel, means, input_derivatives


def propagate(pos, vel, R, bias, u, lever, gamma, dt, accel_bias, jacobians=True):
    """Held-input map, left attitude error, and additive input Jacobian G."""
    left = Rotation.from_rotvec(-u[0]*dt).as_matrix()
    right = Rotation.from_rotvec(u[1]*dt).as_matrix()
    if gamma:
        a, (Ap,Av,Ar), Au = inertial(pos,vel,R,u,lever,gamma,bias)
    else:
        a = np.zeros(3)
        Ap = Av = Ar = np.zeros((3,3))
        Au = np.zeros((3,18))
    nominal = (pos+vel*dt+.5*a*dt**2, vel+a*dt, left@R@right, bias)
    if not jacobians:
        return nominal
    F = np.eye(12)
    F[POS,VEL] = I*dt
    A = np.column_stack((Ap,Av,Ar,-I if gamma and accel_bias else np.zeros((3,3))))
    F[POS,:] += .5*dt**2*A
    F[VEL,:] += dt*A
    F[ROT,ROT] = left
    G = np.vstack((.5*dt**2*Au,dt*Au,np.zeros((6,18))))
    G[ROT,:3] = -dt*jl(-dt*u[0])
    G[ROT,3:6] = dt*left@R@jl(dt*u[1])
    return nominal,F,G


def residual(predicted_r, observed_r):
    e = Rotation.from_matrix(observed_r@predicted_r.T).as_rotvec()
    return e, np.linalg.solve(jl(-e),I)


class DualGyro51(DualGyroV5):
    """Use FK pose with a correlated fixed encoder-space uncertainty, never learn offsets from that FK."""

    def __init__(self, calibration, geometry, settings=Settings51()):
        super().__init__(calibration,geometry,settings)
        if not settings.lever_arms:
            self.levers = {side:np.zeros(3) for side in ('B','P')}

    def initialize_error_state(self):
        self.p = self.v = None
        self.bg, self.ba = np.zeros(3), np.zeros(3)
        std = np.repeat([.0004,.008,np.deg2rad(.15),.055],3)
        offsets = np.full(6, self.settings.fixed_fk_steps*self.geometry.a['meters_per_step'])
        self.P = np.diag(np.r_[std, offsets]**2) if self.settings.fixed_fk_steps else np.diag(std**2)

    def inputs(self, now):
        gyro = [self.gyros[s][1] for s in ('B','P')]
        fresh = len(self.accel)==2 and all(0<=now-s[0]<=IMU_AGE_NS for s in self.accel.values())
        acceleration = [self.accel[s][1] for s in ('B','P')] if fresh else [np.zeros(3)]*2
        u = np.asarray(gyro+acceleration+[self.alpha[s] for s in ('B','P')])
        levers = tuple(self.levers[s] for s in ('B','P'))
        return u,levers,self.settings.accel_weight if fresh else 0.

    def _propagate(self, now):
        if self.rotation is None:
            return
        if not self._gyro_ready(now):
            self.invalidate('gyro_stale_or_missing')
            return
        dt = (now-self.state_ns)*1e-9
        if dt<=0.:
            return
        u,lever,gamma = self.inputs(now)
        nominal,F,G = propagate(self.p,self.v,self.rotation,self.ba,u,lever,gamma,dt,self.settings.accel_bias)
        M = np.eye(len(self.P))
        Q = np.zeros_like(self.P)
        if self.settings.exact_jacobians:
            levels = np.repeat([np.deg2rad(.14)]*2+[.03]*2+[.08]*2,3)
            N = G*levels
            Q[:12,:12] = (N@N.T)/dt
            continuous = np.repeat([.00005,.020,0.,.014 if self.settings.accel_bias else 0.],3)
            Q[:12,:12] += np.diag(dt*continuous**2)
        else:
            # V5-style covariance: identical nominal trajectory; incomplete F and diagonal Q.
            F = np.eye(12)
            F[POS,VEL] = I*dt
            F[ROT,ROT] -= cross(u[0])*dt
            if gamma:
                F[VEL,POS] = -gamma*(cross(u[4])+cross(u[0])@cross(u[0]))*dt
                F[VEL,VEL] -= 2*gamma*cross(u[0])*dt
                if self.settings.accel_bias:
                    F[VEL,BA] = -I*dt
            q = np.repeat([.00005,.026,np.deg2rad(.20),.014 if self.settings.accel_bias else 0.],3)
            Q[:12,:12] = np.diag(q**2*dt)
        M[:12,:12] = F
        self.P = M@self.P@M.T+Q
        self.p,self.v,self.rotation,self.ba = nominal
        self.state_ns = now

    def joint(self, now, cycle, steps, rx, faults):
        self._propagate(now)
        predicted = self.rotation
        DualGyro.joint(self,now,cycle,steps,rx,faults)
        if self.rotation is None:
            self.anchor_info = None
            return
        anchor = self.anchor
        raw = self.rotation
        fixed = self.settings.fixed_fk_steps
        if fixed:
            J,_ = self.geometry.baseline.compute_constraint_jacobian(anchor['q'],self.geometry.guess)
            D = np.linalg.solve(J,np.eye(6))
        if predicted is None:
            self.initialize_error_state()
            self.p,self.v = anchor['p'].copy(),anchor['v'].copy()
            if fixed:
                cov = self.P[12:,12:].copy()
                self.P[np.ix_(MEAS,MEAS)] += D@cov@D.T
                self.P[MEAS,12:] = -D@cov
                self.P[12:,MEAS] = self.P[MEAS,12:].T
            self.anchor_info = dict(jump=None)
            return
        e,T = residual(predicted,raw)
        d = np.r_[anchor['p']-self.p,e]
        H = np.eye(len(self.P))[MEAS]
        H[3:,ROT] = T
        translate = np.eye(6)
        # Noise acts on the observed pose (left multiplication on R_fk).
        translate[3:,3:] = np.linalg.solve(jl(e),I)
        if fixed:
            H[:,12:] = translate@D
        floor = np.r_[np.full(3,.00017),np.deg2rad([.12,.12,.60])]
        motion = np.r_[anchor['v'],anchor['omega']] * (anchor['scan_span_ms']*.001)
        V = translate@(anchor['covariance'][:6,:6]+np.diag(floor**2+motion**2))@translate.T
        PH = self.P@H.T
        K = np.linalg.solve(H@PH+V,PH.T).T
        if fixed:
            K[12:] = 0.  # Schmidt: unknown fixed error is considered, not fitted.
        if not self.settings.accel_bias:
            K[BA] = 0.
        correction = K@d
        A = np.eye(len(self.P))-K@H
        self.P = A@self.P@A.T+K@V@K.T
        self.p += correction[POS]
        self.v += correction[VEL]
        self.rotation = Rotation.from_rotvec(correction[ROT]).as_matrix()@predicted
        self.ba += correction[BA]
        reset = np.eye(len(self.P))
        reset[ROT,ROT] = jl(correction[ROT])
        self.P = reset@self.P@reset.T
        self.P = .5*(self.P+self.P.T)
        self.anchor_info = dict(jump=correction[ROT], innovation=d)

    def estimate(self, now, base_reference_q):
        out = DualGyro.estimate(self,now,base_reference_q)
        if out['valid']:
            u,lever,gamma = self.inputs(now)
            p,v,_,_ = propagate(self.p,self.v,self.rotation,self.ba,u,lever,gamma,
                                (now-self.state_ns)*1e-9,self.settings.accel_bias,jacobians=False)
            out.update(p_bp_m=p,v_bp_m_s=v)
        return out
