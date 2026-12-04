"""Coordinated task-space governor. No post-IK independent leg shaping."""
import sys,time
from pathlib import Path
import numpy as np
from scipy.optimize import minimize
from scipy.spatial.transform import Rotation
D=Path(__file__).resolve().parent.parent/'stage_d';sys.path.insert(0,str(D))
from live_core import *
from control_adapter import BrakingReferenceGovernor

def rotation_left_jacobian(phi):
    theta=float(np.linalg.norm(phi));A=hat(phi)
    if theta<1e-5:return np.eye(3)+.5*A+A@A/6.
    return np.eye(3)+(1-np.cos(theta))/theta**2*A+(theta-np.sin(theta))/theta**3*(A@A)

def rotation_right_jacobian_inverse(phi):
    theta=float(np.linalg.norm(phi));A=hat(phi)
    if theta<1e-5:return np.eye(3)+.5*A+A@A/12.
    return np.eye(3)+.5*A+(1./theta**2-(1+np.cos(theta))/(2*theta*np.sin(theta)))*(A@A)

class CoordinatedReference(BrakingReferenceGovernor):
    """Common progress variables BEFORE IK, lexicographic R then XYZ.

    Ballistic pose is the FK of the previous reference velocity continued one
    tick. Beta_R and beta_p move that ONE task pose towards the braking-aware
    desired step. Six coupled nonlinear inequalities enforce joint v/a.
    A third common coast scale permits braking at reversals. The accepted pose
    goes through IK exactly; no joint is subsequently clipped.
    """
    def __init__(self,initial_q,kin=None,vmax=.006283,amax=.019928):
        super().__init__(initial_q,kin,vmax,amax)
        f=self.kin.forward_kinematics_with_metrics(self.q)
        if not f.converged:raise ValueError('initial reference FK failed')
        self.p=np.asarray(f.pose[:3]);self.R=Rotation.from_euler('xyz',f.pose[3:]).as_matrix()
        self.anchors=np.asarray(self.kin.platform_anchors_body);self.base_anchors=np.asarray(self.kin.base_anchors)
        self.actual=None;self.last_result=None
    def observe(self,actual):
        self.actual=actual
    def optimize(self,*args,**kwargs):return minimize(*args,**kwargs)
    def ik(self,p,R):return np.asarray(self.kin.inverse_kinematics(np.r_[p,Rotation.from_matrix(R).as_euler('xyz')]))
    def _bounds(self,dt):
        # Proactively anticipate remaining stroke and braking ability without relaxing constraints.
        predicted=self.q.copy()
        if self.actual is not None:
            a=self.actual
            age=np.maximum(0.,(time.monotonic_ns()-np.asarray(a['axis_rx_ns'],np.int64))*1e-9) if a.get('live_clock',False) else np.asarray(a.get('age_s',[0]*6))
            tau=np.minimum(age,.05)+dt
            qdd=np.clip(np.asarray(a.get('qdd_m_s2',[0]*6)),-self.amax,self.amax)
            predicted=np.asarray(a.get('q_m',self.q))+np.asarray(a.get('qd_m_s',[0]*6))*tau+.5*qdd*tau*tau
            q_actual=np.asarray(a.get('q_m',self.q))
            lower_distance=np.maximum(0.,np.minimum(self.q,q_actual)-self.low)
            upper_distance=np.maximum(0.,self.high-np.maximum(self.q,q_actual))
        else:
            tau=dt
            lower_distance=np.maximum(0.,self.q-self.low)
            upper_distance=np.maximum(0.,self.high-self.q)
        a_plan=.75*self.amax
        def stopping_speed(d,tau):return 2*a_plan*d/(np.sqrt((a_plan*tau)**2+2*a_plan*d)+a_plan*tau)
        v_stop_upper=stopping_speed(upper_distance,tau)
        v_stop_lower=stopping_speed(lower_distance,tau)
        lo=np.maximum.reduce([-np.full(6,self.vmax),self.v-self.amax*dt,-v_stop_lower])
        hi=np.minimum.reduce([np.full(6,self.vmax),self.v+self.amax*dt,v_stop_upper])
        hi=np.maximum(lo,hi)
        lo=np.minimum(lo,hi)
        return lo,hi,predicted
    def update(self,p,R,dt):
        if not np.isfinite(dt) or not 0<dt<.1:raise ValueError('invalid reference interval (existing 100ms freshness scale)')
        p=np.asarray(p);R=np.asarray(R);goal=self.ik(p,R)
        if not np.isfinite(goal).all():raise ValueError('nonfinite task target IK')
        lo,hi,predicted=self._bounds(dt)
        rotation_error=log(R@self.R.T)
        # An exact feasible full task target is already the optimum for BOTH
        # priorities. Avoid invoking an optimizer for stationary/tiny demands.
        # This is a feasibility certificate, not a zero-output or deadband rule.
        goal_v=(goal-self.q)/dt
        if np.all(goal_v>=lo-1e-12) and np.all(goal_v<=hi+1e-12) and np.all(goal>=self.low) and np.all(goal<=self.high):
            return self._accept(p,R,goal,goal,goal_v,dt,p,R,predicted,[1.,1.,0.],0,1,False,True)
        ballistic=self.kin.forward_kinematics_with_metrics(self.q+self.v*dt,initial_guess=np.r_[self.p,Rotation.from_matrix(self.R).as_euler('xyz')])
        if not ballistic.converged:raise ValueError('ballistic task FK failed')
        pb=np.asarray(ballistic.pose[:3]);Rb=Rotation.from_euler('xyz',ballistic.pose[3:]).as_matrix()
        # Independent desired TASK motions; actuator inequalities coordinate them.
        # Time constants follow the old stroke-rate and acceleration budget.
        dr=float(np.max(abs(self.ik(self.p,R)-self.q)));dp=float(np.max(abs(self.ik(p,self.R)-self.q)))
        tr=max(dt,dr/self.vmax,np.sqrt(2*dr/self.amax));tp=max(dt,dp/self.vmax,np.sqrt(2*dp/self.amax))
        pd=self.p+(p-self.p)*dt/tp;Rd=exp(rotation_error*dt/tr)@self.R
        ballistic_rotation=log(Rb@self.R.T);cache={};derivatives={}
        def candidate(beta):
            key=tuple(beta)
            if key not in cache:
                # Common coast scale is necessary when both requested task
                # components would accelerate an already rate-limited leg.
                # It decelerates the WHOLE incoming task motion, never one leg.
                coast_p=self.p+beta[2]*(pb-self.p);coast_R=exp(beta[2]*ballistic_rotation)@self.R
                # These matrices are constructed on SO(3) above. Use the same
                # logarithm through Rotation without repeatedly revalidating
                # all 9 entries inside a numerical differentiation loop.
                phi=Rotation.from_matrix(Rd@coast_R.T).as_rotvec()
                E=Rotation.from_rotvec(beta[0]*phi).as_matrix()
                pc=coast_p+beta[1]*(pd-coast_p);Rc=E@coast_R
                qc=self.ik(pc,Rc);velocity=(qc-self.q)/dt
                cache[key]=(pc,Rc,qc,velocity,phi,E,coast_p)
            return cache[key][:4]
        def constraint_jacobian(beta):
            key=tuple(beta)
            if key not in derivatives:
                candidate(beta);pc,Rc,qc,_,phi,E,coast_p=cache[key]
                s=self.anchors@Rc.T;ell=pc+s-self.base_anchors;ell[:,2]-=qc
                g=ell/ell[:,2,None]
                # dq = [g, s cross g] [dp, spatial dtheta]. The derivative
                # below is of the SAME geodesic candidate used by exact IK.
                dp=np.column_stack([np.zeros(3),pd-coast_p,(1-beta[1])*(pb-self.p)])
                dw=np.column_stack([phi,np.zeros(3),
                    (E-beta[0]*rotation_left_jacobian(beta[0]*phi)@rotation_right_jacobian_inverse(phi))@ballistic_rotation])
                dq=g@dp+np.cross(s,g)@dw
                D=dq/(dt*self.vmax);derivatives[key]=np.vstack([D,-D,D,-D])
            return derivatives[key]
        def constraints(beta):
            pc,Rc,qc,v=candidate(beta)
            return np.r_[(v-lo)/self.vmax,(hi-v)/self.vmax,(qc-self.low)/self.vmax/dt,(self.high-qc)/self.vmax/dt]
        con={'type':'ineq','fun':constraints,'jac':constraint_jacobian};options=dict(ftol=1e-10,maxiter=12)
        # Orientation first. Translation is free to brake/continue within the
        # same two-variable pose trajectory while rotation progress is selected.
        coast=max(0.,1.-.5*self.amax*dt/max(max(abs(self.v)),1e-12))
        r=self.optimize(lambda b:-b[0],np.array([0.,0.,coast]),jac=lambda b:np.array([-1.,0.,0.]),bounds=[(0.,1.)]*3,constraints=con,method='SLSQP',options=options)
        fallback=False
        if np.min(constraints(r.x)) < -1e-7:
            # A bounded optimizer failure never permits a limit violation. Use
            # an already evaluated feasible WHOLE TASK pose, or stop normally.
            feasible=[np.array(b) for b in list(cache) if np.min(constraints(np.array(b)))>=-1e-7 and all(0<=z<=1 for z in b)]
            if not feasible:
                for test_c in np.linspace(1.,max(0.,1.-self.amax*dt/max(max(abs(self.v)),1e-12)),9):candidate(np.array([0.,0.,test_c]))
                feasible=[np.array(b) for b in list(cache) if np.min(constraints(np.array(b)))>=-1e-7 and all(0<=z<=1 for z in b)]
            if not feasible:raise ValueError('coordinated attitude step infeasible: '+r.message)
            first=max(feasible,key=lambda b:(b[0],b[1]));fallback=True
        else:first=r.x
        br=float(np.clip(first[0],0,1))
        fixed=lambda x:np.r_[br,x]
        s=self.optimize(lambda x:-x[0]+1e-7*(1-x[1])**2,first[1:],jac=lambda x:np.array([-1.,2e-7*(x[1]-1)]),
            bounds=[(0.,1.)]*2,constraints={'type':'ineq','fun':lambda x:constraints(fixed(x)),
                'jac':lambda x:constraint_jacobian(fixed(x))[:,1:]},method='SLSQP',options=options)
        beta=fixed(s.x) if np.min(constraints(fixed(s.x)))>=-1e-7 else first
        pc,Rc,qc,v=candidate(beta)
        return self._accept(pc,Rc,qc,goal,v,dt,p,R,predicted,beta,int(r.nit+s.nit),len(cache),fallback,False)
    def _accept(self,pc,Rc,qc,goal,v,dt,p,R,predicted,beta,iterations,evaluations,fallback,fast):
        acc=(v-self.v)/dt
        if np.any(qc<self.low-1e-10) or np.any(qc>self.high+1e-10) or max(abs(v))>self.vmax+1e-9 or max(abs(acc))>self.amax+1e-7:
            raise ValueError('nonlinear coordinated IK violates original reference constraints')
        previous_p=self.p.copy();self.p=pc;self.R=Rc;self.q=qc;self.v=v
        self.last_result=dict(q=qc.copy(),qd=v.copy(),qdd=acc,requested_q=goal,saturated=not np.allclose(qc,goal,atol=1e-10),
            policy='task_space_lexicographic_attitude_then_common_XYZ',rotation_progress=float(beta[0]),translation_progress=float(beta[1]),coast_scale=float(beta[2]),
            common_xyz_progress=float((pc-previous_p)@(p-previous_p)/max((p-previous_p)@(p-previous_p),1e-24)),
            coordinated_pose=np.r_[pc,Rotation.from_matrix(Rc).as_euler('xyz')],actual_workspace_prediction_m=predicted,
            requested_rotation_error_rad=log(Rc@R.T),solver_iterations=iterations,solver_feasible_fallback=fallback,
            solver_candidate_evaluations=evaluations,solver_derivative='analytic SO(3) and existing IK geometry',exact_feasible_full_target=fast)
        return self.last_result

class TaskSpaceStop:
    """Lock a reachable stop endpoint from incoming task velocity, no HOME.

    A single scalar rho=1-3u²+2u³ scales the entire incoming task twist. This
    preserves its coordinated path and gives C2 position at both endpoints.
    An exact IK check selects duration under the ORIGINAL v/a/stroke limits.
    """
    def __init__(self,governor):
        self.g=governor;self.p0=governor.p.copy();self.R0=governor.R.copy();self.q0=governor.q.copy();self.v0=governor.v.copy()
        baseline=Analytical6PusKinematicsBaseline();J,_=baseline.compute_constraint_jacobian(self.q0,np.r_[self.p0,Rotation.from_matrix(self.R0).as_euler('xyz')])
        twist=np.linalg.solve(J,self.v0);self.linear=twist[:3];self.angular=twist[3:]
        self.duration=max(.12,1.8*max(abs(self.v0))/governor.amax)
        for _ in range(12):
            times=np.r_[0.,np.arange(.005,self.duration,.005),self.duration,self.duration+.02]
            qs=np.array([self.q_at(t) for t in times]);vs=np.diff(qs,axis=0)/np.diff(times)[:,None]
            acc=np.diff(np.vstack([self.v0,vs]),axis=0)/np.diff(times)[:,None]
            if np.all(qs>=governor.low) and np.all(qs<=governor.high) and np.max(abs(vs))<=governor.vmax+1e-9 and np.max(abs(acc))<=governor.amax*.98:break
            self.duration*=1.25
        else:raise ValueError('no smooth task stop within original limits')
        if self.duration>5.:raise ValueError('task stop trajectory longer than 5s; no unbounded runout')
        self.endpoint=self.pose_at(self.duration)
    def pose_at(self,t):
        u=np.clip(t/self.duration,0,1);s=self.duration*(u-u**3+.5*u**4)
        return self.p0+self.linear*s,exp(self.angular*s)@self.R0
    def q_at(self,t):return self.g.ik(*self.pose_at(t))
    def update(self,t,dt):
        p,R=self.pose_at(t);q=self.g.ik(p,R);v=(q-self.g.q)/dt;a=(v-self.g.v)/dt
        if max(abs(v))>self.g.vmax+1e-9 or max(abs(a))>self.g.amax+1e-7:raise ValueError('runout reference exceeds unchanged v/a constraints')
        self.g.p=p;self.g.R=R;self.g.q=q;self.g.v=v
        return dict(q=q.copy(),qd=v.copy(),qdd=a,requested_q=q.copy(),saturated=False,policy='common_task_twist_smooth_stop',
            coordinated_pose=np.r_[p,Rotation.from_matrix(R).as_euler('xyz')])
