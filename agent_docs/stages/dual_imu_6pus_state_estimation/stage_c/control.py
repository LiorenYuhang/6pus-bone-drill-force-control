"""Pure task-space PD/reference governor. No actuator transport or ROS API."""
from dataclasses import dataclass
from reuse_c import *
from pus6_kinematics.kinematics_interface import KinematicsError

@dataclass
class BaseReference:
    stamp_ns:int
    R_WB:np.ndarray
    p_WB:object=None
    v_WB:object=None
    omega_B:object=None
    translation_status:str='unavailable'


def compose_world(relative,base):
    R=base.R_WB@relative.R_BP
    omega=None if base.omega_B is None or relative.omega_rel_B_rad_s is None else base.R_WB@(base.omega_B+relative.omega_rel_B_rad_s)
    if base.p_WB is None or base.v_WB is None or base.omega_B is None:
        return dict(R_WP=R,p_WP=None,v_WP=None,omega_WP_W_rad_s=omega,translation_valid=False)
    p=base.p_WB+base.R_WB@relative.r_BP_m
    v=base.v_WB+base.R_WB@(relative.rdot_BP_m_s+np.cross(base.omega_B,relative.r_BP_m))
    return dict(R_WP=R,p_WP=p,v_WP=v,omega_WP_W_rad_s=omega,translation_valid=base.translation_status=='external_reference',
        finite_band_only=base.translation_status=='band_limited')


def desired_relative(p_WP,R_WP,base):
    if base.p_WB is None or base.v_WB is None or base.omega_B is None:raise ValueError('world translation unavailable; no invented zero disturbance')
    if base.translation_status not in ('external_reference','band_limited'):raise ValueError('explicit world/band reference required')
    p=base.R_WB.T@(p_WP-base.p_WB);R=base.R_WB.T@R_WP
    return p,R,-base.R_WB.T@base.v_WB-np.cross(base.omega_B,p),-base.omega_B

class TaskPD:
    """Outer POSITION reference correction; inner native force PID stays separate.

    Kp dimensionless; Kd seconds. Optional residual policy is bounded task-space
    reference input for future LADRC/RL, disabled by default, never motor force.
    """
    def __init__(self,kp=.25,kd=.025):self.kp=kp;self.kd=kd
    def reference(self,p_WP,R_WP,base,state,residual=None):
        if state.quality in (StateQuality.FAILED,StateQuality.MISSING_PROPAGATION):raise ValueError('missing relative feedback')
        p,R,v,w=desired_relative(p_WP,R_WP,base)
        if residual is None:residual=np.zeros(6)
        residual=np.asarray(residual,float)
        if residual.shape!=(6,) or not np.isfinite(residual).all() or np.linalg.norm(residual[:3])>.001 or np.linalg.norm(residual[3:])>np.deg2rad(1.):raise ValueError('research residual outside declared task-space bound')
        target_p=p+self.kp*(p-state.r_BP_m)+self.kd*(v-state.rdot_BP_m_s)+residual[:3]
        target_R=exp(self.kp*log(R@state.R_BP.T)+self.kd*(w-state.omega_rel_B_rad_s)+residual[3:])@R
        return target_p,target_R

class ReferenceGovernor:
    def __init__(self,initial_q,kin=None,vmax=.006283,amax=.019928):
        self.kin=kin or Analytical6PusKinematicsBaseline().kin;self.g=self.kin.geometry_config
        self.q=np.asarray(initial_q,float).copy();self.v=np.zeros(6);self.vmax=vmax;self.amax=amax
        self.low=np.array(self.g.operating_home_stroke_m)+(200-np.array(self.g.operating_home_raw_steps))*self.g.meters_per_step
        self.high=np.array(self.g.operating_home_stroke_m)+(1800-np.array(self.g.operating_home_raw_steps))*self.g.meters_per_step
    def update(self,p,R,dt):
        pose=np.r_[p,Rotation.from_matrix(R).as_euler('xyz')]
        try:target=np.asarray(self.kin.inverse_kinematics(pose))
        except KinematicsError as exc:raise ValueError(str(exc)) from exc
        if not np.isfinite(target).all() or np.any(target<self.low) or np.any(target>self.high):raise ValueError('IK target exceeds existing 200..1800-step working range')
        want=(target-self.q)/dt;velocity=np.clip(want,-self.vmax,self.vmax)
        velocity=np.clip(velocity,self.v-self.amax*dt,self.v+self.amax*dt)
        proposed=self.q+velocity*dt
        if np.any(proposed<self.low) or np.any(proposed>self.high):raise ValueError('governed reference outside workspace')
        saturated=not np.allclose(proposed,target,atol=1e-10)
        self.q=proposed;self.v=velocity
        return dict(q=self.q.copy(),qd=self.v.copy(),saturated=saturated,requested_q=target)

class BandLimitedTranslation:
    """Washout acceleration followed by two leaky integrators, NOT world position.

    P(s)/A(s) = s/((s+wh)*(s+wl)^2). All three axes share fixed poles.
    """
    def __init__(self,low_hz=.15,washout_hz=.08):
        self.wl=2*np.pi*low_hz;self.wh=2*np.pi*washout_hz;self.bias=np.zeros(3);self.z1=np.zeros(3);self.p=np.zeros(3)
    def update(self,a_W,dt):
        # RK4 on the declared stable linear dynamics.
        x=np.r_[self.bias,self.z1,self.p];a=np.asarray(a_W,float)
        def f(y):return np.r_[self.wh*(a-y[:3]),a-y[:3]-self.wl*y[3:6],y[3:6]-self.wl*y[6:]]
        k1=f(x);k2=f(x+dt*k1/2);k3=f(x+dt*k2/2);k4=f(x+dt*k3);x+=dt*(k1+2*k2+2*k3+k4)/6
        self.bias=x[:3];self.z1=x[3:6];self.p=x[6:];return self.p.copy(),self.z1-self.wl*self.p
