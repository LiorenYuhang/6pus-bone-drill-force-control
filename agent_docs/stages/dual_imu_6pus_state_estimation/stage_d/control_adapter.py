"""Stage D corrections: braking-aware reference and incremental activation.

No motor/PID code. Existing calibration, gains, stroke/speed/acceleration limits
are retained. Raw estimates remain recorded alongside the control-frame values.
"""
from live_core import *
from control import ReferenceGovernor,BaseReference
from scipy.linalg import expm
from pus6_kinematics.kinematics_interface import KinematicsError

class BrakingReferenceGovernor(ReferenceGovernor):
    def update(self,p,R,dt):
        if not np.isfinite(dt) or dt<=0:raise ValueError('positive finite reference interval required')
        try:target=np.asarray(self.kin.inverse_kinematics(np.r_[p,Rotation.from_matrix(R).as_euler('xyz')]))
        except KinematicsError as exc:raise ValueError(str(exc)) from exc
        if not np.isfinite(target).all() or np.any(target<self.low) or np.any(target>self.high):raise ValueError('IK target exceeds existing native/device working range')
        error=target-self.q
        # e = v*dt + v²/(2*a): reserve a full sample AND stopping distance.
        # Algebraically equivalent form avoids cancellation near the target.
        speed=2*self.amax*np.abs(error)/(np.sqrt((self.amax*dt)**2+2*self.amax*np.abs(error))+self.amax*dt)
        want=np.sign(error)*np.minimum(speed,self.vmax)
        old_v=self.v.copy();v=np.clip(want,old_v-self.amax*dt,old_v+self.amax*dt)
        q=self.q+v*dt
        if np.any(q<self.low) or np.any(q>self.high):raise ValueError('braking reference outside native/device working range')
        self.q=q;self.v=v
        return dict(q=q.copy(),qd=v.copy(),qdd=(v-old_v)/dt,requested_q=target,
            saturated=not np.allclose(q,target,atol=1e-10),policy='one_sample_plus_stopping_distance')

class IncrementalTranslation:
    """Remove pre-enable filter history and a measured pre-motion DC reference.

Original x_dot=A*x+B*a. A reference copy starts at the SAME x0 and is driven by
the measured initial-hold constant a_ref. Thus delta_x_dot=A*delta_x+B*(a-a_ref),
delta_x(0)=0. This is a local origin change, not repeated zeroing/ZUPT/calibration.
"""
    def __init__(self,base,a_reference_W):
        if 'filter_state' not in base:raise ValueError('live estimator v2 filter state required; no fabricated state')
        self.clock0=float(base['filter_clock_s']);self.x0=np.asarray(base['filter_state'],float)
        self.reference=np.asarray(a_reference_W,float);self.wl=float(base['filter_low_rad_s']);self.wh=float(base['filter_washout_rad_s'])
        self.A=np.array([[-self.wh,0,0],[-1.,-self.wl,0],[0,1.,-self.wl]])
        self.equilibrium=np.vstack([self.reference,np.zeros((2,3))])
    def get(self,base):
        dt=float(base['filter_clock_s'])-self.clock0
        if dt<0:raise ValueError('incremental filter clock rollback')
        reference=self.equilibrium+expm(self.A*dt)@(self.x0-self.equilibrium)
        delta=np.asarray(base['filter_state'])-reference
        return BaseReference(int(base['stamp_ns']),np.asarray(base['R_WB']),delta[2],delta[1]-self.wl*delta[2],np.asarray(base['omega_B']),'band_limited')

class TranslationHandover:
    def __init__(self,last_p,new_p,stamp_ns,duration_s=1.):
        self.offset=np.asarray(last_p)-np.asarray(new_p);self.stamp_ns=stamp_ns;self.duration=duration_s
    def apply(self,p,stamp_ns):
        t=np.clip((stamp_ns-self.stamp_ns)*1e-9/self.duration,0,1)
        smooth=t**3*(10-15*t+6*t*t)
        return np.asarray(p)+(1-smooth)*self.offset
