"""Attitude-first seed, then independent XYZ task coordinates BEFORE exact IK."""
import g2_bootstrap
from g_reference import AttitudePriorityReference
from reuse_c import *
from scipy.optimize import minimize
import time


class ResourceReference(AttitudePriorityReference):
    def __init__(self,*args,condition=True,allocate=True,band_hz=.35,**kwargs):
        super().__init__(*args,**kwargs);self.condition=condition;self.allocate=allocate;self.band_hz=band_hz;self.attitude_p=None;self.extra=None
    def update(self,p,R,dt):
        if not np.isfinite(dt) or not 0<dt<.1:raise ValueError('invalid original reference interval')
        raw=np.asarray(p,float).copy();p=raw.copy();q0=self.q.copy();v0=self.v.copy();p0=self.p.copy();lo,hi,predicted=self._bounds(dt)
        s=self.anchors@self.R.T;ell=self.p+s-self.base_anchors;ell[:,2]-=self.q;Jt=ell/ell[:,2,None]
        sensitivity=np.maximum(np.max(abs(Jt),axis=0),1e-3)
        radius=np.minimum(self.vmax/(2*np.pi*self.band_hz*sensitivity),self.amax/((2*np.pi*self.band_hz)**2*sensitivity))
        if self.condition and self.attitude_p is not None:
            center=np.asarray(self.attitude_p);offset=raw-center;p=center+radius*np.tanh(offset/radius)
        d=super().update(p,R,dt);seed_p=self.p.copy();seed_R=self.R.copy();seed_q=self.q.copy();seed_v=self.v.copy();used=False;iterations=0
        attitude_reached=np.linalg.norm(log(seed_R@R.T))<1e-10
        if self.allocate and not d['exact_feasible_full_target']:
            # R is frozen at the verified attitude-priority result of THIS tick.
            # Solve only Cartesian translation, not independent actuator targets.
            errors=p-p0
            distance=np.maximum(abs(errors)*sensitivity,1e-15)
            speed=np.minimum(self.vmax,2*self.amax*distance/(np.sqrt((self.amax*dt)**2+2*self.amax*distance)+self.amax*dt))
            guide=p0+np.sign(errors)*np.minimum(abs(errors),speed*dt/sensitivity)
            scale=self.vmax*dt/sensitivity
            # The pullback of six-leg displacement norm to Cartesian XYZ.
            # This accounts for Z moving all six legs without an empirical
            # per-axis gain or a single common XYZ progress scalar.
            weights=Jt.T@Jt;weights*=3/np.trace(weights)
            # A one-encoder-cell trust region around the already verified G1
            # priority seed prevents the XYZ refinement from using the whole
            # remaining interval aggressively. This only TIGHTENS feasibility;
            # all six inequalities constrain one Cartesian pose, not leg clips.
            trust=float(self.kin.geometry_config.meters_per_step)
            qlo=np.maximum.reduce([self.low,q0+lo*dt,seed_q-trust]);qhi=np.minimum.reduce([self.high,q0+hi*dt,seed_q+trust])
            cache={}
            def candidate(u):
                key=tuple(u)
                if key not in cache:
                    pc=p0+scale*u;qc=self.ik(pc,seed_R);anchors=self.anchors@seed_R.T;L=pc+anchors-self.base_anchors;L[:,2]-=qc
                    cache[key]=(pc,qc,(L/L[:,2,None])*scale)
                return cache[key]
            def objective(u):
                pc,_,_=candidate(u);e=(pc-guide)/(self.vmax*dt);return .5*e@weights@e
            def jac(u):
                pc,_,_=candidate(u);return (weights@(pc-guide))*scale/(self.vmax*dt)**2
            def con(u):
                _,q,_=candidate(u);return np.r_[(q-qlo)/(self.vmax*dt),(qhi-q)/(self.vmax*dt)]
            def con_jac(u):
                _,_,J=candidate(u);return np.vstack([J,-J])/(self.vmax*dt)
            u0=(seed_p-p0)/scale
            result=minimize(objective,u0,jac=jac,constraints={'type':'ineq','fun':con,'jac':con_jac},method='SLSQP',options=dict(maxiter=6,ftol=1e-10))
            iterations=result.nit;pc,qc,_=candidate(result.x);v=(qc-q0)/dt;a=(v-v0)/dt
            valid=np.all(qc>=qlo-1e-14) and np.all(qc<=qhi+1e-14) and np.all(qc>=self.low) and np.all(qc<=self.high) and np.all(v>=lo-1e-12) and np.all(v<=hi+1e-12) and max(abs(v))<=self.vmax+1e-9 and max(abs(a))<=self.amax+1e-7
            if valid and objective(result.x)<objective(u0)-1e-12:
                self.p=pc;self.q=qc;self.v=v;used=True
                d=dict(d,q=qc.copy(),qd=v.copy(),qdd=a,coordinated_pose=np.r_[pc,Rotation.from_matrix(seed_R).as_euler('xyz')],saturated=not np.allclose(qc,d['requested_q'],atol=1e-10),
                       common_xyz_progress=float((pc-p0)@(p-p0)/max((p-p0)@(p-p0),1e-24)))
        self.extra=dict(raw_request_m=raw.tolist(),conditioned_request_m=p.tolist(),dynamic_radius_m=radius.tolist(),axis_allocation_used=used,axis_allocation_iterations=iterations,
                        accepted_R_preserved_from_priority_seed=True,full_requested_attitude_reached=bool(attitude_reached),seed_position_m=seed_p.tolist(),
                        max_joint_refinement_steps=float(max(abs(self.q-seed_q))/self.kin.geometry_config.meters_per_step))
        d.update(policy='G2 attitude-first exact-IK Cartesian resource allocation',g2=self.extra,solver_work_ns=time.perf_counter_ns()-self.solve_start)
        self.last_result=d;return d

