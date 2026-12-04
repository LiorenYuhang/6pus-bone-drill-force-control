"""Causal encoder-cell velocity bounds for experiment completion ONLY.

Each code q denotes [q-1/2,q+1/2] steps. Over a trailing one-second
window find all constant velocities consistent with these intervals. Eliminating
the unknown intercept gives, for every j>i:
 (q[j]-q[i]-1)/dt <= v_steps_s <= (q[j]-q[i]+1)/dt.
An empty interval means nonconstant motion or an inconsistent measurement; it
cannot certify settling. A nonempty interval certifies only compatibility with
bounded low speed under this model, never sub-encoder physical stationarity.
No motor access, no modification to the PID velocity or safety protections.
"""
from collections import deque
import numpy as np


class QuantizedHoldVelocity:
    def __init__(self,meters_per_step,window_s=1.,max_gap_s=.1,max_age_s=.2):
        if not np.isfinite(meters_per_step) or meters_per_step<=0:
            raise ValueError('positive encoder resolution required')
        self.step=float(meters_per_step);self.window_ns=round(window_s*1e9)
        self.max_gap_ns=round(max_gap_s*1e9);self.max_age_ns=round(max_age_s*1e9)
        if min(self.window_ns,self.max_gap_ns,self.max_age_ns)<=0:raise ValueError('positive time bounds required')
        self.history=[deque() for _ in range(6)]

    def update(self,raw_steps,rx_ns,now_ns):
        q=np.asarray(raw_steps);stamps=list(rx_ns)
        if q.shape!=(6,) or len(stamps)!=6 or not np.isfinite(q).all() or np.any(q!=np.round(q)):
            raise ValueError('six finite integer encoder codes and RX stamps required')
        axes=[]
        for h,x,t in zip(self.history,q,stamps):
            axis=dict(valid=False,reason='initializing',source_rx_ns=t,raw_steps=int(x),
                velocity_lower_m_s=None,velocity_upper_m_s=None,speed_bound_m_s=None,ols_velocity_m_s=None)
            axes.append(axis)
            if type(t) is not int or not 0<=now_ns-t<=self.max_age_ns:
                h.clear();axis['reason']='invalid_or_stale_timestamp';continue
            if h and (t<h[-1][0] or (t==h[-1][0] and int(x)!=h[-1][1])):
                h.clear();axis['reason']='timestamp_reversal_or_changed_duplicate';continue
            if h and t-h[-1][0]>self.max_gap_ns:h.clear();axis['reason']='feedback_gap'
            if not h or t>h[-1][0]:h.append((t,int(x)))
            # Retain the sample just before the window edge as well, so the
            # time span is >=1s rather than silently accepting a shorter window.
            while len(h)>2 and t-h[1][0]>=self.window_ns:h.popleft()
            span=h[-1][0]-h[0][0]
            axis.update(samples=len(h),window_span_s=span*1e-9,
                net_displacement_steps=h[-1][1]-h[0][1],span_steps=max(y for _,y in h)-min(y for _,y in h))
            if len(h)<3 or span<self.window_ns:continue
            a=np.array(h,dtype=np.int64);times=(a[:,0]-a[-1,0])*1e-9
            i,j=np.triu_indices(len(a),k=1);dt=times[j]-times[i]
            delta=a[j,1]-a[i,1]
            lower=float(np.max((delta-1)/dt))*self.step
            upper=float(np.min((delta+1)/dt))*self.step
            centered=times-times.mean()
            ols=float(centered@(a[:,1]-a[:,1].mean())/(centered@centered))*self.step
            axis.update(velocity_lower_m_s=lower,velocity_upper_m_s=upper,ols_velocity_m_s=ols)
            if lower>upper+1e-12:
                axis['reason']='inconsistent_constant_velocity_cells';continue
            axis.update(valid=True,reason='quantization_consistent_velocity_interval',
                speed_bound_m_s=max(abs(lower),abs(upper)))
        return dict(method='encoder_cell_velocity_interval_v1',valid=all(a['valid'] for a in axes),
            axes=axes,window_s=self.window_ns*1e-9,meters_per_step=self.step,
            model='constant velocity within encoder cells; sub-cell oscillations are unresolved',
            speed_bound_m_s=[a['speed_bound_m_s'] for a in axes] if all(a['valid'] for a in axes) else None)
