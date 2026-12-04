"""Known-transform, noise and deficient-excitation numerical experiments."""
import argparse
from pathlib import Path
import numpy as np
from common import save,exp,log,transform,compose_base
from stage_a import fit as fit_a
from stage_b import fit as fit_b,derive_base_uncertainty
from synthetic import stage_a_data,stage_b_data


def run(out):
    out=Path(out);out.mkdir(parents=True,exist_ok=False);summary={};anchors={}
    for label,noise,degenerate in [('low_noise',.002,False),('higher_noise',.015,False),('static_degenerate',.002,True)]:
        motion,g,a,x=stage_a_data(noise=noise,degenerate=degenerate);report,residual=fit_a(motion,g,a)
        z=report['parameters'];errors=dict(rotation_rad=np.linalg.norm(log(exp(z[:3])@exp(x[:3]).T)),lever_m=np.linalg.norm(z[3:6]-x[3:6]),
            gyro_bias_rad_s=np.linalg.norm(z[6:9]-x[6:9]),accel_bias_m_s2=np.linalg.norm(z[9:12]-x[9:12]),offset_s=abs(z[15]-x[15]))
        report.update(truth=x,errors=errors,hardware_write_count=0);save(out/f'A_{label}.json',report)
        anchors[label]=report
        np.savez_compressed(out/f'A_{label}_input.npz',gyro_t=g[0],gyro=g[1],accel_t=a[0],accel=a[1],truth=x)
        summary['A_'+label]=dict(errors=errors,rank=report['information']['rank'],dimension=16,metrics=report['metrics'])
        for key,v in residual.items():np.savetxt(out/f'A_{label}_{key}_residual.csv',v,delimiter=',',header='t_s,raw_x,raw_y,raw_z,pred_x,pred_y,pred_z,error_x,error_y,error_z',comments='')
        print('A',label,errors,'rank',report['information']['rank'],flush=True)
    for label,noise in [('low_noise',.002),('higher_noise',.015)]:
        channels,truth=stage_b_data(noise=noise);anchor=anchors[label];report,residual=fit_b(*channels,anchor=anchor)
        z=report['parameters'];errors=dict(rotation_rad=np.linalg.norm(log(exp(z[:3])@truth['C'].T)),lever_m=np.linalg.norm(z[3:6]-truth['r']),
            gyro_bias_B_rad_s=np.linalg.norm(z[6:9]-truth['bgB']),accel_bias_B_m_s2=np.linalg.norm(z[9:12]-truth['baB']),offset_s=abs(z[12]-truth['offset']))
        BP=transform(exp([.03,-.02,.04]),[.001,-.002,.133]);base=derive_base_uncertainty(anchor,report,BP)
        xa=anchor['truth'];true_base=compose_base(transform(exp(xa[:3]),xa[3:6]),BP,transform(truth['C'],truth['r']))
        estimated=base['T_B_IB'];errors.update(Base_rotation_rad=np.linalg.norm(log(estimated[:3,:3]@true_base[:3,:3].T)),Base_lever_m=np.linalg.norm(estimated[:3,3]-true_base[:3,3]))
        report.update(errors=errors,truth=truth,hardware_write_count=0,base_composition=base,T_B_P=BP,T_B_IB=estimated);save(out/f'B_{label}.json',report)
        np.savez_compressed(out/f'B_{label}_input.npz',**{f'{i}_{k}':v for i,pair in enumerate(channels) for k,v in zip(['t','value'],pair)})
        summary['B_'+label]=dict(errors=errors,rank=report['information']['rank'],dimension=13,metrics=report['metrics'])
        print('B',label,errors,'rank',report['information']['rank'],flush=True)
    # Relative-only mode has an explicit bias anchor, never claims individual ba.
    channels,truth=stage_b_data();report,_=fit_b(*channels,static_bgB=truth['bgB']);save(out/'B_relative_only.json',report)
    summary['B_relative_only']=dict(individual_accel_bias_B=report['accel_bias_B'],individual_accel_bias_P=report['accel_bias_P'],rank=report['information']['rank'])
    save(out/'summary.json',summary)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axes=plt.subplots(1,3,figsize=(12,3.5))
    names=['A_low_noise','A_higher_noise','B_low_noise','B_higher_noise']
    for ax,key,scale,title in zip(axes,['rotation_rad','lever_m','offset_s'],[180/np.pi,1000,1000],['rotation error (deg)','lever error (mm)','host offset error (ms)']):
        ax.bar(names,[summary[n]['errors'][key]*scale for n in names]);ax.set_title(title);ax.tick_params(axis='x',rotation=35);ax.grid(axis='y',alpha=.3)
    fig.suptitle('Known synthetic truth only; not physical calibration accuracy');fig.tight_layout();fig.savefig(out/'synthetic_errors.png',dpi=160);plt.close(fig)
    return summary


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--out',type=Path,required=True);a=p.parse_args();run(a.out)
