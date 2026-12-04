"""Stage D observer unchanged; add causal measured actuator derivatives."""
from reference import *
from collections import deque

class ActuatorHistory:
    def __init__(self,geometry):self.g=geometry;self.axes=[deque() for _ in range(6)]
    def ingest(self,steps,rx):
        for i,h in enumerate(self.axes):
            stamp=int(rx[i]);q=self.g.operating_home_stroke_m[i]+(steps[i]-self.g.operating_home_raw_steps[i])*self.g.meters_per_step
            if h and stamp<=h[-1][0]:continue
            h.append((stamp,q))
            while len(h)>5 and stamp-h[0][0]>120_000_000:h.popleft()
    def at(self,now):
        if any(len(h)<5 for h in self.axes):return None
        q=[];v=[];a=[];rx=[];span=[]
        for h in self.axes:
            if h[-1][0]>now or now-h[-1][0]>150_000_000:return None
            times=(np.array([x[0] for x in h],np.int64)-h[-1][0])*1e-9
            X=np.c_[np.ones(len(h)),times,.5*times*times];coef=np.linalg.lstsq(X,np.array([x[1] for x in h]),rcond=None)[0]
            q.append(h[-1][1]);v.append(coef[1]);a.append(coef[2]);rx.append(h[-1][0]);span.append(-times[0])
        return dict(q_m=q,qd_m_s=v,qdd_m_s2=a,axis_rx_ns=rx,age_s=((now-np.array(rx))*1e-9).tolist(),
            method='causal quadratic fit, last raw q, 0.12s window; acceleration is estimated',fit_span_s=span)

class StageECore(LiveCore):
    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs);self.actuators=ActuatorHistory(self.geometry.baseline.kin.geometry_config);self.last_actuator_row=None
    def joint(self,row):
        super().joint(row);raw=row['raw']
        if not any(raw.get('fault_codes',[0]*6)):self.actuators.ingest(raw['raw_steps'],raw['per_axis_rx_done_monotonic_ns'])
    def step(self,now):
        result=super().step(now)
        if result is not None:result['actuation']=self.actuators.at(now)
        return result
