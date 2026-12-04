"""Native constraints, stopping-aware orientation priority BEFORE exact IK.

Retains E1's analytic constrained task-pose solver and bounded work. Replaces
its conservative error time constant with a one-sample stopping-speed guide;
maximal instantaneous progress alone would overshoot a stationary target.
Runout uses the SAME per-update v/a constraints, not a fixed-time polynomial
whose average-velocity difference breaks at unequal sample intervals.
"""
from bootstrap import *
from optimizations import TimedCoordinatedReference
from reference import rotation_left_jacobian,rotation_right_jacobian_inverse
from reuse_c import *
import time
from g_stop_intervals import TaskPathEnclosure,first_feasible_progress


class AttitudePriorityReference(TimedCoordinatedReference):
    def update(self,p,R,dt):
        self.solve_start=time.perf_counter_ns();self.deadline=self.solve_start+self.budget_ns;self.budget_exits=0
        d=self.advance(p,R,dt);d.update(solver_budget_exits=self.budget_exits,solver_work_ns=time.perf_counter_ns()-self.solve_start)
        d['policy']='stopping_aware_attitude_priority_common_XYZ_exact_IK';return d
    def advance(self,p,R,dt):
        if not np.isfinite(dt) or not 0<dt<.1:raise ValueError('invalid reference interval, original 100ms bound')
        p=np.asarray(p);R=np.asarray(R);goal=self.ik(p,R);lo,hi,predicted=self._bounds(dt)
        if not np.isfinite(goal).all():raise ValueError('nonfinite task IK')
        v=(goal-self.q)/dt
        if np.all(v>=lo-1e-12) and np.all(v<=hi+1e-12) and np.all(goal>=self.low) and np.all(goal<=self.high):
            return self._accept(p,R,goal,goal,v,dt,p,R,predicted,[1.,1.,0.],0,1,False,True)
        f=self.kin.forward_kinematics_with_metrics(self.q+self.v*dt,initial_guess=np.r_[self.p,Rotation.from_matrix(self.R).as_euler('xyz')])
        if not f.converged:raise ValueError('ballistic task FK failed')
        pb = self.p if getattr(self, 'fixed_shadow_translation', False) else np.asarray(f.pose[:3])
        Rb=Rotation.from_euler('xyz',f.pose[3:]).as_matrix()
        # Use the original stopping-distance identity d=v*dt+v²/(2*a).
        # It gives ~sqrt(2*a*d), rather than the old sqrt(a*d/2) guide.
        # These are task-space directions; no final leg target is clipped.
        dr=float(max(abs(self.ik(self.p,R)-self.q)));dp=float(max(abs(self.ik(p,self.R)-self.q)))
        def progress(distance):
            if distance<1e-14:return 1.
            speed=min(self.vmax,2*self.amax*distance/(np.sqrt((self.amax*dt)**2+2*self.amax*distance)+self.amax*dt))
            return min(1.,speed*dt/distance)
        pd=self.p+progress(dp)*(p-self.p);Rd=exp(progress(dr)*log(R@self.R.T))@self.R
        ballistic_rotation=log(Rb@self.R.T);cache={};derivatives={}
        def candidate(beta):
            key=tuple(beta)
            if key not in cache:
                coast_p=self.p+beta[2]*(pb-self.p);coast_R=exp(beta[2]*ballistic_rotation)@self.R
                phi=Rotation.from_matrix(Rd@coast_R.T).as_rotvec();E=Rotation.from_rotvec(beta[0]*phi).as_matrix()
                pc=coast_p+beta[1]*(pd-coast_p);Rc=E@coast_R;qc=self.ik(pc,Rc)
                cache[key]=(pc,Rc,qc,(qc-self.q)/dt,phi,E,coast_p)
            return cache[key][:4]
        def jac(beta):
            key=tuple(beta)
            if key not in derivatives:
                candidate(beta);pc,Rc,qc,_,phi,E,coast_p=cache[key]
                s=self.anchors@Rc.T;ell=pc+s-self.base_anchors;ell[:,2]-=qc;g=ell/ell[:,2,None]
                dp=np.column_stack([np.zeros(3),pd-coast_p,(1-beta[1])*(pb-self.p)])
                dw=np.column_stack([phi,np.zeros(3),(E-beta[0]*rotation_left_jacobian(beta[0]*phi)@rotation_right_jacobian_inverse(phi))@ballistic_rotation])
                D=(g@dp+np.cross(s,g)@dw)/(dt*self.vmax);derivatives[key]=np.vstack([D,-D,D,-D])
            return derivatives[key]
        def con(beta):
            _,_,q,v=candidate(beta)
            return np.r_[(v-lo)/self.vmax,(hi-v)/self.vmax,(q-self.low)/(dt*self.vmax),(self.high-q)/(dt*self.vmax)]
        coast=max(0.,1.-.5*self.amax*dt/max(max(abs(self.v)),1e-12));options=dict(ftol=1e-10,maxiter=12)
        r=self.optimize(lambda b:-b[0],np.array([0.,0.,coast]),jac=lambda b:np.array([-1.,0.,0.]),bounds=[(0.,1.)]*3,
            constraints={'type':'ineq','fun':con,'jac':jac},method='SLSQP',options=options)
        fallback=False
        if min(con(r.x))<-1e-7:
            feasible=[np.array(b) for b in list(cache) if min(con(np.array(b)))>=-1e-7 and all(0<=x<=1 for x in b)]
            if not feasible:raise ValueError('no current coordinated task pose: '+r.message)
            first=max(feasible,key=lambda b:(b[0],b[1]));fallback=True
        else:first=r.x
        br=float(np.clip(first[0],0,1));fixed=lambda x:np.r_[br,x]
        s=self.optimize(lambda x:-x[0]+1e-7*(1-x[1])**2,first[1:],jac=lambda x:np.array([-1.,2e-7*(x[1]-1)]),bounds=[(0.,1.)]*2,
            constraints={'type':'ineq','fun':lambda x:con(fixed(x)),'jac':lambda x:jac(fixed(x))[:,1:]},method='SLSQP',options=options)
        beta=fixed(s.x) if min(con(fixed(s.x)))>=-1e-7 else first;pc,Rc,qc,v=candidate(beta)
        return self._accept(pc,Rc,qc,goal,v,dt,p,R,predicted,beta,int(r.nit+s.nit),len(cache),fallback,False)


class CommonPathStop:
    """Feasible common braking along incoming task twist, exact IK each step.

The final endpoint is the causally reached stop on this ONE path, not a fixed
wall-clock polynomial. Reference v/a inequalities are evaluated with the
actual current dt. No independent per-leg position shaping is performed.
"""
    def __init__(self,g):
        self.g=g;self.p0=g.p.copy();self.R0=g.R.copy();self.s=0.
        J,_=Analytical6PusKinematicsBaseline().compute_constraint_jacobian(g.q,np.r_[g.p,Rotation.from_matrix(g.R).as_euler('xyz')])
        twist=np.linalg.solve(J,g.v)
        self.linear = np.zeros(3) if getattr(g, 'fixed_shadow_translation', False) else twist[:3]
        self.angular=twist[3:]
        self.enclosure=TaskPathEnclosure(self.p0,self.R0,self.linear,self.angular,g.kin)
    def at(self,s):
        p=self.p0+self.linear*s;R=exp(self.angular*s)@self.R0
        return p,R,self.g.ik(p,R)
    def update(self,dt):
        if not np.isfinite(dt) or not 0<dt<.1:raise ValueError('invalid reference interval, original 100ms bound')
        g=self.g;lo,hi,_=g._bounds(dt)
        qlo=np.maximum(g.low,g.q+lo*dt);qhi=np.minimum(g.high,g.q+hi*dt)
        start=self.s
        # Preserve the current accepted endpoint exactly, including C0 at rest.
        # A zero-progress candidate is legal ONLY if all old v/a bounds permit
        # its actual (q_new-q_old)/dt; velocity is never overwritten to zero.
        def at(s):
            if s==start:return g.q.copy()
            from pus6_kinematics.kinematics_interface import KinematicsError
            try:return self.at(s)[2]
            except KinematicsError:return np.full(6,np.nan)
        progress,solver=first_feasible_progress(at,self.enclosure,start,start+dt,qlo,qhi)
        if progress==start:p,R,q=g.p.copy(),g.R.copy(),g.q.copy()
        else:p,R,q=self.at(progress)
        v=(q-g.q)/dt;a=(v-g.v)/dt
        if max(abs(v))>g.vmax+1e-9 or max(abs(a))>g.amax+1e-7 or np.any(q<g.low) or np.any(q>g.high):raise ValueError('common stop violates retained reference bounds')
        if np.any(v<lo-1e-12) or np.any(v>hi+1e-12):raise ValueError('common stop violates measured-state braking bounds')
        # Commit only after exact native IK and every original bound passes.
        self.s=progress;g.p=p;g.R=R;g.q=q;g.v=v;self.last_solver=solver
        return dict(q=q.copy(),qd=v.copy(),qdd=a,coordinated_pose=np.r_[p,Rotation.from_matrix(R).as_euler('xyz')],
            policy='G1 common task-path interval braking under original v/a',solver=solver)
