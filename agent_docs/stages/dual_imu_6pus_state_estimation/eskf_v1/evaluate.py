"""Prediction-before-update metrics, continuity, truth only for synthetic data."""
import csv,json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from reuse import log,serializable


def summary(x):
    x=np.asarray(x,float);x=x[np.isfinite(x)]
    return None if not len(x) else dict(n=len(x),rms=float(np.sqrt(np.mean(x*x))),mean=float(x.mean()),p50=float(np.percentile(x,50)),p95=float(np.percentile(x,95)),p99=float(np.percentile(x,99)),max=float(x.max()))


def analyze(directory,truth=None,windows=None):
    directory=Path(directory)
    if not (directory/'states.npz').exists():return json.loads((directory/'metrics.json').read_text())
    z=np.load(directory/'states.npz');t=z['stamp_ns'];p=z['p'];v=z['v'];w=z['omega'];R=Rotation.from_quat(z['q_xyzw']).as_matrix()
    innovations=[json.loads(s) for s in (directory/'innovations.jsonl').open()]
    innovations=[r for r in innovations if r['stamp']>=int(t[0])]
    result=dict(metadata=json.loads((directory/'metadata.json').read_text()),
        state_count=len(t),time_span_s=float((t[-1]-t[0])/1e9),
        output_interval_ms=summary(np.diff(t)/1e6),
        position_step_m=summary(np.linalg.norm(np.diff(p,axis=0),axis=1)),
        velocity_step_m_s=summary(np.linalg.norm(np.diff(v,axis=0),axis=1)),
        angular_rate_step_rad_s=summary(np.linalg.norm(np.diff(w,axis=0),axis=1)),
        position_std_m=p.std(0,ddof=1).tolist(),velocity_rms_m_s=np.sqrt(np.nanmean(v*v,axis=0)).tolist(),
        velocity_valid_rows=int(np.isfinite(v).all(axis=1).sum()),velocity_unavailable_rows=int((~np.isfinite(v).all(axis=1)).sum()),
        pre_update_position_residual_m=summary([np.linalg.norm(r['innovation'][:3]) for r in innovations]),
        pre_update_attitude_residual_rad=summary([np.linalg.norm(r['innovation'][3:]) for r in innovations]),
        pre_update_nis=summary([r['nis'] for r in innovations if r['nis'] is not None]),
        accepted_fk=sum(r['accepted'] for r in innovations),rejected_fk=sum(not r['accepted'] for r in innovations),
        independent_accuracy='UNAVAILABLE for real data; FK updates are reused data, never independent truth',windows={})
    accepted=[r for r in innovations if r['accepted']]
    result['accepted_pre_update_position_residual_m']=summary([np.linalg.norm(r['innovation'][:3]) for r in accepted])
    result['accepted_pre_update_attitude_residual_rad']=summary([np.linalg.norm(r['innovation'][3:]) for r in accepted])
    result['downweighted_fk']=sum(r.get('robust_weight',1.)<1. for r in innovations)
    result['robust_weight']=summary([r.get('robust_weight',1.) for r in innovations])
    P=z['internal_covariance']
    if len(P):
        # Full trajectory covariance check, not a handful of selected frames.
        eigen=np.linalg.eigvalsh(P);result['internal_covariance']=dict(dimension=P.shape[-1],
            min_eigenvalue=float(eigen.min()),max_eigenvalue=float(eigen.max()),
            nonpositive_count=int(np.sum(eigen.min(1)<=0)),trace=summary(np.trace(P,axis1=1,axis2=2)))
    if truth is not None:
        lookup={r['stamp']:r for r in truth};pairs=[(i,lookup[int(s)]) for i,s in enumerate(t) if int(s) in lookup]
        pe=[];ve=[];we=[];re=[]
        for i,r in pairs:
            pe.append(np.linalg.norm(p[i]-r['p']));ve.append(np.linalg.norm(v[i]-r['v']));we.append(np.linalg.norm(w[i]-r['omega']));re.append(np.linalg.norm(log(R[i]@r['R'].T)))
        result['synthetic_truth']=dict(position_m=summary(pe),velocity_m_s=summary(ve),attitude_rad=summary(re),omega_rad_s=summary(we),known_simulation_only=True)
    if windows:
        for name,info in windows.items():
            lo,hi=info['interval'];axis=info['axis'];mask=(t>=lo)&(t<=hi)
            if mask.sum()<10:continue
            # Same 0.5 Hz temporal fit; no shifting either input or estimates.
            tt=(t[mask]-lo)*1e-9;X=np.column_stack([np.ones(len(tt)),tt,np.sin(np.pi*tt),np.cos(np.pi*tt)])
            c=np.linalg.lstsq(X,p[mask,axis],rcond=None)[0]
            desired_phase=info['desired_phase'];phase=float(np.arctan2(np.sin(desired_phase-np.arctan2(c[3],c[2])),np.cos(desired_phase-np.arctan2(c[3],c[2]))))
            ev=[r for r in innovations if lo<=r['stamp']<=hi]
            result['windows'][name]=dict(samples=int(mask.sum()),position_amplitude_m=float(np.hypot(c[2],c[3])),
                phase_lag_to_parent_deg=float(np.rad2deg(phase)),
                phase_equivalent_ms=phase/np.pi*1000,
                pre_update_position_residual_m=summary([np.linalg.norm(r['innovation'][:3]) for r in ev]),
                pre_update_attitude_residual_rad=summary([np.linalg.norm(r['innovation'][3:]) for r in ev]),
                accepted=sum(r['accepted'] for r in ev),rejected=sum(not r['accepted'] for r in ev))
    (directory/'metrics.json').write_text(json.dumps(serializable(result),indent=2)+'\n')
    return result


def windows_from_run(run):
    run=Path(run);path=run/'control/tracking.jsonl'
    if not path.exists():return {}
    groups={}
    for line in path.open():
        r=json.loads(line);key=r.get('attitude',{}).get('m1_trial')
        if not key:continue
        elapsed=r['attitude']['m1_trial_elapsed_s']
        if 5<=elapsed<=55:groups.setdefault(key,[]).append(r)
    result={}
    for key,rows in groups.items():
        axis='XYZ'.index(key[-1]);t=np.array([r['target_timestamp_ns'] for r in rows],np.int64)
        tt=(t-t[0])*1e-9;X=np.column_stack([np.ones(len(t)),tt,np.sin(np.pi*tt),np.cos(np.pi*tt)])
        c=np.linalg.lstsq(X,[r['target_pose_m_rad'][axis] for r in rows],rcond=None)[0]
        result[key]=dict(interval=[int(t[0]),int(t[-1])],axis=axis,desired_phase=float(np.arctan2(c[3],c[2])))
    return result


def plots(dataset_directory,results,observations,truth=None):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    directory=Path(dataset_directory);fig,axes=plt.subplots(3,1,figsize=(12,8),sharex=True);t0=None
    for name,m in results.items():
        path=directory/name/'states.npz'
        if not path.exists():continue
        z=np.load(path);t=z['stamp_ns'];t0=int(t[0]) if t0 is None else t0
        tt=(t-t0)*1e-9
        for i in range(3):axes[i].plot(tt,z['p'][:,i]*1000,label=name,lw=.7)
    for i in range(3):axes[i].set_ylabel('XYZ'[i]+' mm');axes[i].legend(ncol=3,fontsize=7)
    axes[-1].set_xlabel('Host monotonic elapsed s; no fitted time shift');fig.tight_layout();fig.savefig(directory/'positions.png');plt.close(fig)
    fig,axes=plt.subplots(3,1,figsize=(12,9),sharex=True)
    for name,m in results.items():
        path=directory/name/'states.npz'
        if not path.exists():continue
        z=np.load(path);tt=(z['stamp_ns']-t0)*1e-9
        axes[0].plot(tt,np.linalg.norm(z['v'],axis=1),lw=.6,label=name)
        axes[1].plot(tt,np.linalg.norm(z['omega'],axis=1),lw=.6,label=name)
        covariance=z['covariance']
        if np.isfinite(covariance).all():axes[2].semilogy(tt,np.trace(covariance[:,:3,:3],axis1=1,axis2=2),lw=.6,label=name)
    for ax,label in zip(axes,['|v| m/s','|omega| rad/s','position covariance trace m^2']):ax.set_ylabel(label);ax.legend(fontsize=7,ncol=3)
    axes[-1].set_xlabel('elapsed s');fig.tight_layout();fig.savefig(directory/'velocity_rate_covariance.png');plt.close(fig)
    fig,axes=plt.subplots(2,1,figsize=(12,7),sharex=True)
    for name in results:
        path=directory/name/'innovations.jsonl'
        if not path.exists():continue
        rows=[json.loads(s) for s in path.open()];tt=[(r['stamp']-t0)*1e-9 for r in rows]
        axes[0].plot(tt,[np.linalg.norm(r['innovation'][:3])*1000 for r in rows],lw=.6,label=name)
        axes[1].plot(tt,[np.linalg.norm(r['innovation'][3:])*180/np.pi for r in rows],lw=.6,label=name)
    axes[0].set_ylabel('pre-update translation residual mm');axes[1].set_ylabel('pre-update SO(3) residual deg')
    for ax in axes:ax.legend(fontsize=7,ncol=3)
    axes[-1].set_xlabel('elapsed s; innovations are NOT independent accuracy');fig.tight_layout();fig.savefig(directory/'innovations.png');plt.close(fig)
