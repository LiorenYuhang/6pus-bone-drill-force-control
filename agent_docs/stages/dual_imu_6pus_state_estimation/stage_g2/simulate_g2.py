"""Reuse the G coupled known-truth model with G1/G2 reference adapters.

120ms first-order actuator is illustrative, NOT the native PID or measured plant.
All methods receive the same synthetic disturbance/sensor model. No hardware.
"""
import g2_bootstrap
from g2_reference import ResourceReference
from g2_translation import DualTranslation as CandidateDual,TranslationOrigin as CandidateOrigin
import simulate_g as sim
from reuse_c import *
import argparse
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

original=dict(reference=sim.AttitudePriorityReference,disturbance=sim.disturbance,dual=sim.DualTranslation,origin=sim.TranslationOrigin)
context={}
DESIGN_BAND=.35
def disturbance(t):
    p,R=original['disturbance'](t);context['RB']=R;return p,R

class SimReference(ResourceReference):
    def __init__(self,*args,**kwargs):super().__init__(*args,band_hz=DESIGN_BAND,**kwargs);self.initial_p=self.p.copy()
    def update(self,p,R,dt):
        self.attitude_p=context['RB'].T@self.initial_p
        return super().update(p,R,dt)

def main():
    global DESIGN_BAND
    p=argparse.ArgumentParser();p.add_argument('--out',type=Path,required=True);p.add_argument('--methods',nargs='+',default=['G1','G2','all_candidate','G_attitude_only']);p.add_argument('--band-hz',type=float,default=.35);p.add_argument('--candidate',choices=['slow_bias','butterworth'],default='slow_bias');a=p.parse_args();DESIGN_BAND=a.band_hz;a.out.mkdir(parents=True,exist_ok=False);metrics=[]
    save(a.out/'parameters.json',dict(design_band_hz=a.band_hz,candidate=a.candidate))
    for method in a.methods:
        sim.AttitudePriorityReference=SimReference if method in ['G2','all_candidate'] else original['reference']
        sim.disturbance=disturbance
        sim.DualTranslation=((lambda unused:CandidateDual(.08,.09,2**-.5)) if a.candidate=='butterworth' else (lambda unused:CandidateDual(.03,.08))) if method=='all_candidate' else original['dual']
        sim.TranslationOrigin=CandidateOrigin if method=='all_candidate' else original['origin']
        print('SIMULATING',method,flush=True);m=sim.run(method,a.out);metrics.append(m);print(json.dumps(serializable(m)),flush=True)
    save(a.out/'metrics.json',metrics)
    fig,axs=plt.subplots(2,3,figsize=(14,7),sharex=True)
    for method in [m['method'] for m in metrics]:
        x=np.load(a.out/(method+'.npz'))['values']
        for i in range(3):axs[0,i].plot(x[:,0],1000*x[:,7+i],label=method);axs[1,i].plot(x[:,0],np.rad2deg(x[:,10+i]),label=method)
    for i in range(3):axs[0,i].set_title('XYZ'[i]+' world error mm');axs[1,i].set_title(['Roll','Pitch','Yaw'][i]+' world error deg')
    for ax in axs.flat:ax.grid(alpha=.3);ax.set_xlabel('simulated seconds')
    axs[0,0].legend(fontsize=8);fig.suptitle('Known-truth coupled simulation, illustrative 120ms plant; NOT hardware');fig.tight_layout();fig.savefig(a.out/'simulation.png',dpi=160)
if __name__=='__main__':main()
