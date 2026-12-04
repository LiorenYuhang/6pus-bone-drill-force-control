"""Rejected first G2.1 prototype; retained for negative-result reproduction.

All six optimization coordinates describe ONE task pose. Original actuator
inequalities are never relaxed, and no accepted joint target is independently
clipped. Predictor terms are a local model, not measured future motion.
"""
import bootstrap21
import time
import numpy as np
from scipy.optimize import minimize
from scipy.spatial.transform import Rotation
from g2_reference import ResourceReference
from g2_stop import CommonPathStop
from reference import rotation_left_jacobian


class DynamicCoordinator(ResourceReference):
    def __init__(self,*args,full_budget=True,dynamic=True,braking=True,rates=None,horizon_s=.20,**kwargs):
        super().__init__(*args,condition=False,allocate=False,**kwargs)
        self.full_budget=full_budget;self.dynamic=dynamic;self.braking=braking
        self.rates=None if rates is None else np.asarray(rates,float)
        if dynamic and (self.rates is None or self.rates.shape!=(6,) or np.any(self.rates<=0)):
            raise ValueError('dynamic coordinator requires a recorded identified model')
        self.horizon_s=float(horizon_s);self.lc=float(self.kin.geometry_config.platform_radius_m) if hasattr(self.kin.geometry_config,'platform_radius_m') else .0275
        self.diagnostics={};self.fallbacks=0

    def jacobian(self,p,R,q):
        s=self.anchors@R.T;L=p+s-self.base_anchors;L[:,2]-=q
        if np.min(abs(L[:,2]))<1e-8:raise ValueError('degenerate IK vertical projection')
        g=L/L[:,2,None]
        return np.c_[g,np.cross(s,g)/self.lc]

    def update(self,p,R,dt):
        start=time.perf_counter_ns()
        if not np.isfinite(dt) or not 0<dt<.1:raise ValueError('invalid original reference interval')
        p=np.asarray(p,float);R=np.asarray(R,float);oldq=self.q.copy();oldv=self.v.copy()
        J=self.jacobian(self.p,self.R,self.q);U,sv,Vt=np.linalg.svd(J)
        # Damping smoothly increases only at poor conditioning; original exact
        # nonlinear IK inequalities, not this inverse, certify accepted poses.
        damping=max(0.,sv[0]/100.-sv[-1])
        inverse=Vt.T@np.diag(sv/(sv*sv+damping*damping+1e-24))@U.T
        lo,hi,predicted=self._bounds(dt)
        goal=self.ik(p,R)
        if not np.isfinite(goal).all():raise ValueError('nonfinite requested IK')
        horizon=max(dt,self.horizon_s);scale=self.vmax*dt
        delta=np.r_[p-self.p,self.lc*Rotation.from_matrix(R@self.R.T).as_rotvec()]
        if self.dynamic and self.actual is not None:
            actual=self.actual;qact=np.asarray(actual['q_m']);vact=np.asarray(actual.get('qd_m_s',[0]*6))
            age=np.minimum(np.asarray(actual.get('age_s',[0]*6)),.05)
            qact=qact+vact*age+.5*np.asarray(actual.get('qdd_m_s2',[0]*6))*age**2
            a=np.exp(-self.rates*horizon);B=horizon-(1-a)/self.rates
            offset=inverse@((a*qact+(1-a)*oldq)-oldq)
            gain=(1-a)+B/dt
            M=inverse@(gain[:,None]*J)*scale
        else:offset=np.zeros(6);M=np.eye(6)*scale*horizon/dt
        demand=delta.copy()
        if self.full_budget:
            # Budget the COMPLETE pose including attitude-origin transport,
            # not only raw XYZ minus a moving origin. Keep direction, use a
            # Cartesian pullback metric to distribute available XYZ resources.
            full_joint=J@demand
            radius=self.vmax*horizon+.5*self.amax*horizon*horizon
            ratio=max(1.,np.max(abs(full_joint))/max(radius,1e-12))
            demand=demand/ratio
        else:ratio=1.
        if self.braking:
            distance=goal-oldq
            cap=2*self.amax*abs(distance)/(np.sqrt((self.amax*dt)**2+2*self.amax*abs(distance))+self.amax*dt)
            # Tighten toward the held goal, but when already unable to stop at
            # it request maximum permissible braking instead of an infeasible
            # instantaneous velocity reset. Existing stroke bounds still apply.
            hi=np.where(distance>=0,np.minimum(hi,np.maximum(lo,cap)),hi)
            lo=np.where(distance<0,np.maximum(lo,np.minimum(hi,-cap)),lo)
        qlo=np.maximum(self.low,oldq+lo*dt);qhi=np.minimum(self.high,oldq+hi*dt)
        norm=max(self.vmax*horizon,1e-9)
        target=demand-offset
        cache={}
        def candidate(y):
            key=tuple(y)
            if key not in cache:
                phi=scale*y[3:]/self.lc;Rc=Rotation.from_rotvec(phi).as_matrix()@self.R
                pc=self.p+scale*y[:3];q=self.ik(pc,Rc)
                D=self.jacobian(pc,Rc,q).copy();D[:,3:]=D[:,3:]@rotation_left_jacobian(phi);D*=scale
                cache[key]=(pc,Rc,q,D)
            return cache[key]
        def con(y):
            q=candidate(y)[2];return np.r_[(q-qlo)/scale,(qhi-q)/scale]
        def cjac(y):
            D=candidate(y)[3]/scale;return np.vstack([D,-D])
        # An acceleration-feasible common-path seed is retained for reversals
        # and pathological configurations. It does not modify the old object.
        vguess=np.clip(oldv,lo,hi);y0=inverse@vguess/self.vmax
        Mr=M[3:]/norm;tr=target[3:]/norm;Mp=M[:3]/norm;tp=target[:3]/norm
        Rcost=lambda y:.5*np.sum((Mr@y-tr)**2)
        Rjac=lambda y:Mr.T@(Mr@y-tr)
        # Six-dimensional, exact-IK constrained orientation priority; XYZ is
        # available to meet orientation under coupled actuator inequalities.
        first=minimize(Rcost,y0,jac=Rjac,constraints={'type':'ineq','fun':con,'jac':cjac},method='SLSQP',options=dict(maxiter=12,ftol=1e-9))
        if np.min(con(first.x)) < -1e-9:
            self.fallbacks+=1
            # Retained current-state G1/G2 solver, never stale target reuse.
            result=super().update(p,R,dt)
            self.diagnostics=dict(fallback=True,fallback_count=self.fallbacks,condition_number=float(sv[0]/sv[-1]),compute_ns=time.perf_counter_ns()-start)
            return result
        best=Rcost(first.x)
        def c2(y):return np.r_[con(y),best+1e-8-Rcost(y)]
        def j2(y):return np.vstack([cjac(y),-Rjac(y)])
        weights=J[:,:3].T@J[:,:3];weights/=max(np.trace(weights)/3,1e-15)
        objective=lambda y:.5*(Mp@y-tp)@weights@(Mp@y-tp)+1e-7*np.sum(y*y)
        ojac=lambda y:Mp.T@weights@(Mp@y-tp)+2e-7*y
        second=minimize(objective,first.x,jac=ojac,constraints={'type':'ineq','fun':c2,'jac':j2},method='SLSQP',options=dict(maxiter=10,ftol=1e-9))
        y=second.x if np.min(c2(second.x))>=-1e-9 else first.x
        pc,Rc,q,_=candidate(y);v=(q-oldq)/dt;acc=(v-oldv)/dt
        if np.any(q<self.low) or np.any(q>self.high) or max(abs(v))>self.vmax+1e-9 or max(abs(acc))>self.amax+1e-7:
            raise ValueError('G2.1 exact IK violates unchanged constraints')
        result=self._accept(pc,Rc,q,goal,v,dt,p,R,predicted,[0.,0.,0.],first.nit+second.nit,len(cache),False,False)
        result.update(policy='G2.1 complete-pose predicted lexicographic reference',solver_work_ns=time.perf_counter_ns()-start,solver_budget_exits=0)
        self.diagnostics=dict(fallback=False,fallback_count=self.fallbacks,condition_number=float(sv[0]/sv[-1]),
            characteristic_length_m=self.lc,horizon_s=horizon,full_pose_budget_ratio=ratio,
            raw_request_m=p.tolist(),conditioned_request_m=(self.p+(demand[:3]-delta[:3])).tolist(),
            model_prediction_scope='local fixed-target forecast; not future measurement',compute_ns=time.perf_counter_ns()-start)
        return result

