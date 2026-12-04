"""Optional return to captured mechanical relative pose, never HOME.

The whole SE(3) path has one quintic progress parameter. Duration is chosen
before execution and every emitted native IK point is checked again using
the actual sample interval and unchanged constraints.
"""
import numpy as np
from scipy.spatial.transform import Rotation


class SmoothReturn:
    def __init__(self,governor,target_pose):
        self.g=governor;self.p0=governor.p.copy();self.R0=governor.R.copy()
        self.target=np.asarray(target_pose,float).copy();self.dp=self.target[:3]-self.p0
        self.phi=Rotation.from_matrix(Rotation.from_euler('xyz',self.target[3:]).as_matrix()@self.R0.T).as_rotvec()
        self.elapsed=0.;self.rest_frames=0;self.complete=False
        if max(abs(governor.v))>5e-5:raise ValueError('common braking required before mechanical return')
        dq=max(abs(governor.ik(self.target[:3],Rotation.from_euler('xyz',self.target[3:]).as_matrix())-governor.q))
        self.duration=max(.5,4*dq/governor.vmax,np.sqrt(20*dq/governor.amax))
        for _ in range(12):
            t=np.linspace(0,self.duration,201);q=np.array([self.q_at(x) for x in t]);dt=t[1]-t[0]
            v=np.diff(q,axis=0)/dt;a=np.diff(np.vstack([np.zeros(6),v,np.zeros(6)]),axis=0)/dt
            # The native acceleration is (v_k-v_{k-1})/dt_k with interval-
            # average velocities. For unequal intervals its continuous bound
            # is multiplied by (dt_prev+dt_k)/(2*dt_k). Reserve margin for
            # 5..50ms intervals; still check every actual point at runtime.
            if min(q.flat)>=min(governor.low) and max(q.flat)<=max(governor.high) and max(abs(v).flat)<.6*governor.vmax and max(abs(a).flat)<.15*governor.amax:break
            self.duration*=1.3
        else:raise ValueError('no return path within original constraints')
        if self.duration>60:raise ValueError('mechanical return path exceeds 60 second operational bound')

    def pose_at(self,t):
        u=np.clip(t/self.duration,0,1);s=u**3*(10-15*u+6*u*u)
        return self.p0+s*self.dp,Rotation.from_rotvec(s*self.phi).as_matrix()@self.R0

    def q_at(self,t):return self.g.ik(*self.pose_at(t))

    def update(self,dt):
        if not np.isfinite(dt) or not 0<dt<.1:raise ValueError('invalid original reference interval')
        p,R=self.pose_at(self.elapsed+dt);q=self.g.ik(p,R);v=(q-self.g.q)/dt;a=(v-self.g.v)/dt
        lo,hi,_=self.g._bounds(dt)
        if np.any(q<self.g.low) or np.any(q>self.g.high) or max(abs(v))>self.g.vmax+1e-9 or max(abs(a))>self.g.amax+1e-7 or np.any(v<lo-1e-12) or np.any(v>hi+1e-12):
            raise ValueError('mechanical return violates unchanged exact IK/reference constraints')
        self.elapsed+=dt;self.g.p=p;self.g.R=R;self.g.q=q;self.g.v=v
        # Two actual endpoint samples make both finite-difference reference
        # speed and acceleration zero. Never overwrite derivatives with zero.
        if self.elapsed>=self.duration and max(abs(v))<1e-12 and max(abs(a))<1e-10:self.rest_frames+=1
        else:self.rest_frames=0
        self.complete=self.rest_frames>=2
        return dict(q=q.copy(),qd=v.copy(),qdd=a,coordinated_pose=np.r_[p,Rotation.from_matrix(R).as_euler('xyz')],
                    policy='optional captured-mechanical-pose quintic SE3 return, no HOME')

