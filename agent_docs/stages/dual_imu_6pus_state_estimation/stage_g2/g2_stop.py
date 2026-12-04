"""G1 interval-feasibility braking with fast vectorized analytic IK queries.

Same path and physical bounds. Exact native IK still verifies every accepted
point. A verified incumbent limits search work, not feasibility tolerances.
"""
import g2_bootstrap
import numpy as np
from g_reference import CommonPathStop as OriginalStop
from g_stop_intervals import first_feasible_progress
from reuse_c import Rotation


class CommonPathStop(OriginalStop):
    def fast_q(self,s):
        e=self.enclosure
        anchors=self.p0+self.linear*s+e.parallel+e.amplitude*np.cos(e.rate*s-e.phase)
        xy=anchors[:,:2]-e.base[:,:2];rad=e.length**2-np.sum(xy*xy,axis=1)
        if not e.zmin<=self.p0[2]+self.linear[2]*s<=e.zmax or np.any(rad < -1e-9):return np.full(6,np.nan)
        return anchors[:,2]-np.sqrt(np.maximum(rad,0.))
    def update(self,dt):
        if not np.isfinite(dt) or not 0<dt<.1:raise ValueError('invalid original reference interval')
        g=self.g;lo,hi,_=g._bounds(dt);qlo=np.maximum(g.low,g.q+lo*dt);qhi=np.minimum(g.high,g.q+hi*dt);start=self.s
        at=lambda s:g.q.copy() if s==start else self.fast_q(s)
        try:progress,solver=first_feasible_progress(at,self.enclosure,start,start+dt,qlo,qhi,max_nodes=64)
        except ValueError as exc:
            if str(exc)!='no verified common braking progress within original bounds':raise
            d=super().update(dt);d['solver']['native_fallback_reason']='fast bounded search had no verified incumbent';return d
        if progress==start:p,R,q=g.p.copy(),g.R.copy(),g.q.copy()
        else:p,R,q=self.at(progress) # original native exact IK
        v=(q-g.q)/dt;a=(v-g.v)/dt
        if max(abs(v))>g.vmax+1e-9 or max(abs(a))>g.amax+1e-7 or np.any(q<g.low) or np.any(q>g.high) or np.any(v<lo-1e-12) or np.any(v>hi+1e-12):
            # Analytic-query rounding never enlarges the physical bounds. The
            # original native-IK interval search is a retained correctness fallback.
            return super().update(dt)
        self.s=progress;g.p=p;g.R=R;g.q=q;g.v=v;self.last_solver=solver
        return dict(q=q.copy(),qd=v.copy(),qdd=a,coordinated_pose=np.r_[p,Rotation.from_matrix(R).as_euler('xyz')],
                    policy='G2 fast G1 nonmonotone common-path braking, retained bounds',solver=solver)
