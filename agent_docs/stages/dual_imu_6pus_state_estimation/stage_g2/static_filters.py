"""Fixed-Base real-data filter comparison; missing inputs remain unavailable."""
import g2_bootstrap
from g2_bootstrap import ROOT
from g2_translation import DualTranslation,TranslationOrigin
from reuse_c import *
from replay_g2 import csv_save
import argparse

def main():
    p=argparse.ArgumentParser();p.add_argument('--out',type=Path,required=True);a=p.parse_args();a.out.mkdir(parents=True,exist_ok=False);rs=[]
    for name in ['e0','m1','stage_a']:
        cache=ROOT/'results/dual_imu_6pus_state_estimation/Stage_G_offline_20261129_120254/validated_replay'/name
        meta=json.loads((cache/'metrics.json').read_text());assert meta['future_uses']==0
        inputs=np.load(cache/'mechanical_inputs.npz')['values']
        for label,params in [('G1_transfer',(.08,.08,1.)),('slow_bias_candidate',(.03,.08,1.)),('butterworth_candidate',(.08,.09,2**-.5))]:
            f=DualTranslation(*params);origin=None;static=[];values=[]
            for row in inputs:
                ns=int(row[0]);b=None if not np.isfinite(row[1:4]).all() else row[1:4];p=None if not np.isfinite(row[4:7]).all() else row[4:7]
                g=f.step(ns,b,p,row[7:10],row[10:13]);base=dict(stage_g_translation=g,R_WB=np.eye(3),omega_B=np.zeros(3))
                if ns<inputs[0,0]+8e9:
                    if b is not None and p is not None:static.append(np.r_[b,p])
                    continue
                if origin is None:
                    st=np.array(static[-512:]);assert len(st)>=20
                    origin=TranslationOrigin(base,st[:,:3].mean(0),st[:,3:].mean(0),st[:,:3].var(0),st[:,3:].var(0),len(st));begin=ns
                if ns-begin>25e9:break
                estimate=origin.get(base);values.append(np.r_[estimate.p_WB,estimate.v_WB])
            x=np.array(values);rs.append(dict(dataset=name,method=label,parameters=params,samples=len(x),p_RMS_mm=1000*rms(x[:,:3]),v_RMS_mm_s=1000*rms(x[:,3:]),missing_inputs=f.missing.copy(),future_source_uses=meta['future_uses'],scope='fixed-Base condition, common causal transfer protocol, NOT absolute accuracy',hardware_write_count=0))
    save(a.out/'metrics.json',rs);csv_save(a.out/'metrics.csv',rs);print(json.dumps(serializable(rs),indent=2))
if __name__=='__main__':main()
