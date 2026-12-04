"""Publication-oriented diagnostic figures from saved outputs, no rerun/tuning."""
import argparse,csv,json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from reuse import log


def main(root):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    root=Path(root);out=root/'summary_figures';out.mkdir(exist_ok=False)
    results=json.loads((root/'comparison.json').read_text());methods=['fk_only','cv_fk','platform_fk','dual_fk','eskf_v1']
    trials=['M1-B-X','M1-B-Y','M1-B-Z'];x=np.arange(3);width=.15
    fig,axes=plt.subplots(2,1,figsize=(11,7),sharex=True);rows=[]
    for j,method in enumerate(methods):
        record=results['m1_regression'][method]
        pos=[];rot=[]
        for trial in trials:
            w=record['windows'][trial];a=w['pre_update_position_residual_m']['rms']*1000;b=w['pre_update_attitude_residual_rad']['rms']*180/np.pi
            pos.append(a);rot.append(b);rows.append([method,trial,a,b,w['phase_lag_to_parent_deg']])
        axes[0].bar(x+(j-2)*width,pos,width,label=method);axes[1].bar(x+(j-2)*width,rot,width,label=method)
    axes[0].set_ylabel('Pre-update FK residual RMS, mm');axes[1].set_ylabel('Pre-update FK SO(3) residual RMS, deg')
    axes[0].legend(ncol=3,fontsize=8);axes[1].set_xticks(x,trials)
    axes[0].set_title('Real M1: uncalibrated fallback; FK residuals are NOT independent accuracy')
    fig.tight_layout();fig.savefig(out/'real_m1_prediction.png');plt.close(fig)
    with (out/'m1_trial_prediction.csv').open('x',newline='') as f:
        writer=csv.writer(f);writer.writerow(['method','trial','pre_update_position_rms_mm','pre_update_attitude_rms_deg','phase_to_parent_deg']);writer.writerows(rows)
    for name in ['synthetic_nominal','synthetic']:
        true=np.load(root/name/'truth.npz');fig,axes=plt.subplots(3,1,figsize=(12,9),sharex=True)
        for method in [*methods,'dual_no_fk']:
            z=np.load(root/name/method/'states.npz');idx=np.searchsorted(true['stamp_ns'],z['stamp_ns'])
            t=(z['stamp_ns']-true['stamp_ns'][0])*1e-9
            p=np.linalg.norm(z['p']-true['p'][idx],axis=1)*1000
            R=Rotation.from_quat(z['q_xyzw']).as_matrix();r=np.array([np.linalg.norm(log(a@b.T)) for a,b in zip(R,true['R'][idx])])*180/np.pi
            v=np.linalg.norm(z['v']-true['v'][idx],axis=1)
            for ax,values in zip(axes,[p,r,v]):ax.semilogy(t,np.maximum(values,1e-10),lw=.7,label=method)
        for ax,title in zip(axes,['Position error mm','SO(3) error deg','Velocity error m/s']):ax.set_ylabel(title);ax.legend(fontsize=7,ncol=3)
        axes[0].set_title(name+': known extrinsics and simulated truth ONLY; all methods shown')
        axes[-1].set_xlabel('Simulated time s');fig.tight_layout();fig.savefig(out/(name+'_truth_errors.png'));plt.close(fig)
    print(out.resolve())


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('root',type=Path);a=p.parse_args();main(a.root)
