"""Reuse the existing coupled synthetic dual-IMU/FK/LADRC model.

Original illustrative 120ms actuator is retained; it differs from the
identified rates. This is a genuine synthetic feedback loop, not hardware.
"""
import bootstrap21
from bootstrap21 import STAGE
import argparse,json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from coordinator import DynamicCoordinator
from g2_reference import ResourceReference
from phase_match import PhaseMatchedOrigin
import simulate_g as sim


def main():
    p=argparse.ArgumentParser();p.add_argument('--out',type=Path,required=True);a=p.parse_args();a.out.mkdir(parents=True,exist_ok=False)
    rates=json.loads((STAGE/'execution_model.json').read_text())['rates_per_s']
    base_disturbance=sim.disturbance;sample=sim.SyntheticPair.sample;context={};original_origin=sim.TranslationOrigin
    def disturbance(t):
        b,R=base_disturbance(t);context['RB']=R;return b,R
    def sensor(self,t,pB,RB,vB,wB,aB,r,R,v,w):
        context.update(p=r.copy(),R=R.copy(),v=v.copy(),w=w.copy(),t=t)
        return sample(self,t,pB,RB,vB,wB,aB,r,R,v,w)
    class RefBase(ResourceReference):
        def __init__(self,*args,**kw):super().__init__(*args,**kw);self.pstart=self.p.copy()
        def update(self,p,R,dt):
            self.attitude_p=context['RB'].T@self.pstart;return super().update(p,R,dt)
    class RefNew(DynamicCoordinator):
        def __init__(self,*args,**kw):super().__init__(*args,rates=rates,**kw);self.previous_v=None
        def update(self,p,R,dt):
            q=self.ik(context['p'],context['R']);J=self.jacobian(context['p'],context['R'],q)
            qd=J@np.r_[context['v'],self.lc*context['w']]
            qdd=np.zeros(6) if self.previous_v is None else (qd-self.previous_v)/dt
            self.previous_v=qd.copy()
            self.observe(dict(q_m=q.tolist(),qd_m_s=qd.tolist(),qdd_m_s2=qdd.tolist(),age_s=[0]*6,axis_rx_ns=[round(1e9+context['t']*1e9)]*6))
            return super().update(p,R,dt)
    metrics=[]
    try:
        sim.disturbance=disturbance;sim.SyntheticPair.sample=sensor
        for name,ref in [('G2',RefBase),('G21_no_phase',RefNew),('G21',RefNew)]:
            context.clear();sim.AttitudePriorityReference=ref
            tau=1/min(rates)
            sim.TranslationOrigin=(lambda *args,**kw:PhaseMatchedOrigin(original_origin(*args,**kw),[tau,tau,0.])) if name=='G21' else original_origin
            result=sim.run(name,a.out);result['scope']='coupled synthetic sensor feedback; illustrative 120ms plant, not native hardware';metrics.append(result)
            print(name,json.dumps(result),flush=True)
    finally:sim.disturbance=base_disturbance;sim.SyntheticPair.sample=sample;sim.TranslationOrigin=original_origin
    (a.out/'metrics.json').write_text(json.dumps(metrics,indent=2))
    import matplotlib;matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axs=plt.subplots(2,3,figsize=(14,8),sharex=True)
    for r in metrics:
        x=np.load(a.out/(r['method']+'.npz'))['values']
        for i in range(3):axs[0,i].plot(x[:,0],1000*x[:,7+i],label=r['method']);axs[1,i].plot(x[:,0],np.rad2deg(x[:,10+i]),label=r['method'])
    for i in range(3):axs[0,i].set_ylabel('XYZ'[i]+' world error mm');axs[1,i].set_ylabel(['Roll','Pitch','Yaw'][i]+' world error deg')
    for ax in axs.flat:ax.grid(alpha=.3);ax.set_xlabel('synthetic seconds')
    axs[0,0].legend();fig.tight_layout();fig.savefig(a.out/'simulation.png',dpi=150)

if __name__=='__main__':main()

