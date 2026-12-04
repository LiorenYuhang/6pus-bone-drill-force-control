"""Common task-path feasibility without assuming monotone actuator paths.

Interval enclosures use the existing lower-root 6PUS IK and Rodrigues rotation.
They only prune impossible search intervals; final accepted points are checked
against the ORIGINAL bounds using native exact IK. No joint target is clipped.
"""
import math
import numpy as np


class TaskPathEnclosure:
    def __init__(self,p0,R0,linear,angular,kin):
        self.p0=np.asarray(p0);self.linear=np.asarray(linear)
        r=np.asarray(kin.platform_anchors_body)@np.asarray(R0).T
        self.base=np.asarray(kin.base_anchors);self.length=float(kin.strut_length)
        self.zmin=float(kin.workspace_height_min_m);self.zmax=float(kin.workspace_height_max_m)
        self.rate=float(np.linalg.norm(angular))
        if self.rate:
            axis=np.asarray(angular)/self.rate
            self.parallel=np.outer(r@axis,axis)
            perp=r-self.parallel;cross=np.cross(axis,r)
            self.amplitude=np.hypot(perp,cross);self.phase=np.arctan2(cross,perp)
        else:self.parallel=r;self.amplitude=np.zeros_like(r);self.phase=np.zeros_like(r)

    def __call__(self,left,right):
        # Each anchor coordinate is c + A*cos(rate*s-phase). Include every
        # interior sine/cosine extremum, even with equal endpoint values.
        low=self.rate*left-self.phase;high=self.rate*right-self.phase
        co0=np.cos(low);co1=np.cos(high);cl=np.minimum(co0,co1);ch=np.maximum(co0,co1)
        two_pi=2*math.pi
        ch=np.where(np.ceil(low/two_pi)<=np.floor(high/two_pi),1.,ch)
        cl=np.where(np.ceil((low-math.pi)/two_pi)<=np.floor((high-math.pi)/two_pi),-1.,cl)
        pa=self.p0+self.linear*left;pb=self.p0+self.linear*right
        if min(pa[2],pb[2])>self.zmax or max(pa[2],pb[2])<self.zmin:return None
        anchor_low=np.minimum(pa,pb)+self.parallel+self.amplitude*cl
        anchor_high=np.maximum(pa,pb)+self.parallel+self.amplitude*ch
        xylo=anchor_low[:,:2]-self.base[:,:2];xyhi=anchor_high[:,:2]-self.base[:,:2]
        square_low=np.where((xylo<=0)&(xyhi>=0),0.,np.minimum(xylo**2,xyhi**2))
        square_high=np.maximum(xylo**2,xyhi**2)
        rad_high=self.length**2-np.sum(square_low,axis=1)
        if np.any(rad_high < -1e-9):return None # Same native IK reachability tolerance.
        rad_low=self.length**2-np.sum(square_high,axis=1)
        qlo=anchor_low[:,2]-np.sqrt(np.maximum(rad_high,0.))
        qhi=anchor_high[:,2]-np.sqrt(np.maximum(rad_low,0.))
        # Outward roundoff guard for ENCLOSURES ONLY. Acceptance bounds below
        # are never enlarged; this is not a motion or protection tolerance.
        pad=64*np.finfo(float).eps*(np.abs(anchor_low[:,2])+np.abs(anchor_high[:,2])+self.length)
        return np.nextafter(qlo-pad,-np.inf),np.nextafter(qhi+pad,np.inf)


def first_feasible_progress(evaluate,enclose,left,right,qlo,qhi,*,max_nodes=256):
    """Left-first bounded interval search; return only an exact verified point.

    All six constraints share ONE progress variable. Curves may turn multiple
    times. A feasible incumbent can be returned on numerical-work exhaustion;
    no incumbent means an exception, never a stale/unchecked target. Thus work
    bounds may limit maximal braking precision, never relax feasibility.
    """
    qlo=np.asarray(qlo);qhi=np.asarray(qhi)
    if not np.isfinite(np.r_[left,right,qlo,qhi]).all() or left>right or np.any(qlo>qhi):raise ValueError('empty or invalid common braking bounds')
    cache={};best=None;nodes=0
    def feasible(s):
        if s not in cache:cache[s]=np.asarray(evaluate(s))
        q=cache[s]
        if q.shape!=qlo.shape:raise ValueError('invalid common path IK shape')
        if not np.isfinite(q).all():return False
        return bool(np.all(q>=qlo)&np.all(q<=qhi))
    if feasible(left):return left,dict(nodes=0,IK_evaluations=len(cache),bounded_incumbent=False,progress_resolution_s=0.)
    stack=[(left,right)];resolution=0.
    while stack and nodes<max_nodes:
        a,b=stack.pop()
        if best is not None:
            if a>=best:continue
            b=min(b,best)
        nodes+=1;bounds=enclose(a,b)
        if bounds is None:continue
        low,high=bounds
        if np.any(high<qlo) or np.any(low>qhi):continue
        if feasible(a):best=a;continue
        mid=a+(b-a)*.5
        if feasible(mid):best=mid
        elif feasible(b):best=b
        # Same 1e-13 s scalar precision as the previous bracketing solver;
        # no physical bound is expanded at this numerical resolution.
        tol=max(1e-13,8*np.spacing(max(1.,abs(a),abs(b))))
        if b-a<=tol or mid==a or mid==b:
            resolution=max(resolution,b-a);continue
        if best is None or mid<best:stack.append((mid,b))
        stack.append((a,mid))
    if best is None:raise ValueError('no verified common braking progress within original bounds')
    if not feasible(best):raise ValueError('common braking candidate lost feasibility')
    return best,dict(nodes=nodes,IK_evaluations=len(cache),bounded_incumbent=bool(stack),progress_resolution_s=resolution)
