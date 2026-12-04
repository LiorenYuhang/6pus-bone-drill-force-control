"""Paired archived A/B trials, normalized by the measured Base disturbance."""
from argparse import ArgumentParser
from concurrent.futures import ProcessPoolExecutor
import csv
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from scipy.signal import csd, welch
from scipy.spatial.transform import Rotation

from benchmark import axis_rms, write_json
from evaluate_formal_disturbance import bracket_valid, read_json
from evaluate_velocity import replay, read_variant
from historical import archive_inputs, references
from real_identify import sampled_positions
from scenarios import CAPTURE, STEP
from pus6_kinematics.analytical_6pus import Analytical6PusKinematics


def spectrums(time, mask, base_rate, output):
    """Regular-grid comparison using a common valid support for all methods."""
    idx=np.flatnonzero(mask)
    if len(idx)<100:
        return None
    t=time[idx]
    grid=np.arange(t[0],t[-1],.02)
    valid=bracket_valid(t,grid)
    chunks=np.flatnonzero(np.diff(np.r_[False,valid,False])).reshape(-1,2)
    if not len(chunks):
        return None
    a,b=max(chunks,key=lambda q:q[1]-q[0])
    grid=grid[a:b]
    if len(grid)<100:
        return None
    interp=lambda arr:np.column_stack([np.interp(grid,t,v) for v in arr[idx].T])
    x=interp(base_rate)
    hz,sxx=welch(x,50,nperseg=100,axis=0)
    useband=(hz>=.5)&(hz<=5.)
    base_axis=axis_rms(x-x.mean(0))
    noise_floor=(np.deg2rad(.15)**2)*.02
    peak=hz[np.argmax(np.where(useband[:,None],sxx,0.),axis=0)]
    summary={}
    for name,data in output.items():
        y=interp(data)
        _,syy=welch(y,50,nperseg=100,axis=0)
        _,sxy=csd(x,y,50,nperseg=100,axis=0)
        with np.errstate(divide='ignore',invalid='ignore'):
            h1=abs(sxy/sxx)
            c2=abs(sxy)**2/(sxx*syy)
        passed=useband[:,None]&(sxx>np.maximum(.02*sxx[useband].max(0),noise_floor))&(c2>=.6)
        summary[name]=dict(rate_rms_deg_s=np.rad2deg(axis_rms(y-y.mean(0))),
            ratio_axis=np.divide(axis_rms(y-y.mean(0)),base_axis,
                                 out=np.full(3,np.nan),where=base_axis>np.deg2rad(.25)),
            H1=h1,coherence=c2, candidate_bins=passed)
    shared=np.logical_and.reduce([v['candidate_bins'] for v in summary.values()])
    for val in summary.values():
        val['h1_shared_weighted']=np.array([np.sqrt(np.sum(sxx[use,i]*val['H1'][use,i]**2)/sxx[use,i].sum())
                                          if use.sum()>=2 else np.nan for i,use in enumerate(shared.T)])
    return dict(grid_samples=len(grid),band_hz=[.5,5.],frequency_hz=hz,base_rms_deg_s=np.rad2deg(base_axis),
                base_peak_hz=peak,base_power=sxx,base_motion_covariance_rad2_s2=np.cov(x.T),
                shared_h1_bins=shared,methods=summary)


def run_trial(folder, window, choices, out):
    both,joints,q,cal,geo,cap,init,source,_=archive_inputs(folder)
    epoch=q[0]
    t=(q-epoch)*1e-9
    quat, gyro, _, ref_valid, _=references(both,epoch,t,cap,init,cal)
    is_quiet=(t>=2)&(t<4)
    quiet_rate={k:np.nanpercentile(np.linalg.norm(v[is_quiet],axis=1),95) for k,v in gyro.items()}
    quiet=(epoch+2_000_000_000,epoch+4_000_000_000) if all(r<.05 for r in quiet_rate.values()) else None
    trace=replay([r for rows in both.values() for r in rows],joints,q,cap['base_q_xyzw'],cal,geo,
                 choices,quiet,True)
    common=ref_valid & np.all([[row['valid'] for row in seq] for seq in trace.values()],axis=0)
    valid_time=t[common]
    common_rows={name:[r for r,keep in zip(seq,common) if keep] for name,seq in trace.items()}
    base_quat=Rotation.from_matrix(quat['B'][common])
    ref=Rotation.from_matrix(quat['P'][common])
    raw_gyro_world=base_quat.apply(gyro['B'][common])
    if quiet is not None:
        raw_gyro_world-=np.median(raw_gyro_world[(valid_time>=2)&(valid_time<4)],axis=0)
    query_window=common.copy()
    if window is not None:
        query_window=(valid_time>=window[0])&(valid_time<=window[1])
    else:
        query_window=np.zeros(len(valid_time),dtype=bool)
    q0,q1=(sampled_positions(joints,valid_time+h,epoch) for h in (0.,.06))
    observed_delta_q=q1-q0
    kin=Analytical6PusKinematics()
    pose_scores, world_vel, dump={}, {}, {}
    overall_base=np.linalg.norm(axis_rms(raw_gyro_world[query_window])) if query_window.any() else np.nan
    for name,seq in common_rows.items():
        world=Rotation.from_matrix([r['r_wp'] for r in seq])
        e=(world*ref.inv()).as_rotvec(degrees=True)
        R=Rotation.from_matrix([r['r_bp'] for r in seq])
        p=np.array([r['p_bp_m'] for r in seq])
        v=np.array([r['v_bp_m_s'] for r in seq])
        omega=np.asarray([r['gyro_omega'] for r in seq])
        endpoint_v=np.asarray([r['fk_v'] for r in seq])
        differ_omega=np.rad2deg(np.asarray([r['fk_omega'] for r in seq])-omega)
        dump[f'{name}_native_difference_deg']=e
        dump[f'{name}_omega_consistency_deg_s']=differ_omega
        dump[f'{name}_v_m_s']=v
        dump[f'{name}_fk_v_m_s']=endpoint_v
        # Derivative proxy. All methods share the same future encoder
        # observations. Prediction uses current relative gyro for rotation.
        def ik_series(x,rot):
            pivot=x[:,None,:]+np.einsum('nij,kj->nki',rot.as_matrix(),kin.platform_anchors_body)
            xy=pivot[:,:,:2]-np.asarray(kin.base_anchors)[:,:2]
            return (pivot[:,:,2]-np.sqrt(kin.strut_length**2-np.sum(xy*xy,axis=2)))/STEP
        predicted_delta=ik_series(p+.06*v,Rotation.from_rotvec(.06*omega)*R)-ik_series(p,R)
        predicted_rate_difference=(predicted_delta-observed_delta_q)/.06
        dump[f'{name}_future_rate_proxy_steps_s']=predicted_rate_difference
        usable=np.isfinite(predicted_rate_difference).all(axis=1)
        world_vel[name]=np.full_like(raw_gyro_world,np.nan)
        # Actual derivative of each estimator orientation, rather than
        # relabelling the common Platform gyro as each branch's rate.
        pairspan=np.diff(valid_time)
        moment=(world[1:]*world[:-1].inv()).as_rotvec()
        pair=np.r_[False,(pairspan>0)&(pairspan<=.04)]
        world_vel[name][pair]=(moment/pairspan[:,None])[pair[1:]]
        qn=usable&query_window
        active=axis_rms(e[query_window]) if query_window.any() else None
        diff_blocks=[]
        for n in np.unique(np.floor(valid_time[query_window]/2).astype(int)):
            block=query_window&(np.floor(valid_time/2)==n)
            diff_blocks.append(dict(block=int(n),n=int(block.sum()),error2=np.sum(e[block]**2)))
        values=dict(valid=sum(r['valid'] for r in trace[name]), all_pose_difference_deg=axis_rms(e),
            active_pose_difference_deg=active, active_omega_consistency_deg_s=axis_rms(differ_omega[query_window]) if query_window.any() else None,
            active_pose_difference_deg_per_base_deg_s=np.linalg.norm(active)/np.rad2deg(overall_base)
                if active is not None and overall_base>0 else None,
            future_rate_proxy_steps_s=axis_rms(predicted_rate_difference[usable]),
            active_future_rate_proxy_steps_s=axis_rms(predicted_rate_difference[qn]) if qn.any() else None,
            two_second_active_blocks=diff_blocks)
        pose_scores[name]=values
    freq_keep=query_window & np.isfinite(raw_gyro_world).all(1) & np.all(
        [np.isfinite(x).all(axis=1) for x in world_vel.values()],axis=0)
    spectral=spectrums(valid_time,freq_keep,raw_gyro_world,world_vel)
    np.savez_compressed(out/f'{folder.name}.npz',query_ns=q[common],active=query_window,base_rate_rad_s=raw_gyro_world,**dump)
    return dict(source=str(folder),encoder_provenance=source,queries=len(q),common=int(common.sum()),
                disturbance_window_s=window,active_queries=int(query_window.sum()),quiet_calibration=quiet is not None,
                spectral=spectral,scores=pose_scores)


def run(out,selection,workers,extra):
    choices=dict(A=None,B=None,C=None,D=read_variant(read_json(selection)['selected']))
    if extra:
        choices['E']=read_variant(read_json(extra)['selected'])
    definitions=read_json(CAPTURE.parent/'manual_disturbance_v2/metrics.json')['trials']
    windows={Path(x['directory']).name:x['disturbance_s'] for x in definitions.values()}
    folders=[x for x in sorted(CAPTURE.parent.iterdir()) if (x/'raw_imu.jsonl').is_file()]
    with ProcessPoolExecutor(max_workers=workers) as pool:
        jobs={p.name:pool.submit(run_trial,p,windows.get(p.name),choices,out) for p in folders}
        reports={k:job.result() for k,job in jobs.items()}
    write_json(out/'archived.json',dict(hardware_write_count=0,sessions=reports,
        interpretation='Each A/B/C/D set replays a single disturbance. Native Platform is a consistency comparator.'))
    with (out/'archived.csv').open('w',newline='') as f:
        w=csv.writer(f)
        w.writerow(('session','method','common','active','active_reference_difference_deg','normalized_s',
                    'base_x_deg_s','base_y_deg_s','base_z_deg_s','active_future_rate_xyz_norm_steps_s'))
        for label,r in reports.items():
            for name,s in r['scores'].items():
                act=s['active_pose_difference_deg']
                vel=s['active_future_rate_proxy_steps_s']
                base=r['spectral']['base_rms_deg_s'] if r['spectral'] else [None]*3
                w.writerow([label,name,r['common'],r['active_queries'],np.linalg.norm(act) if act is not None else None,
                    s['active_pose_difference_deg_per_base_deg_s'],*base,np.linalg.norm(vel) if vel is not None else None])
    fig,axes=plt.subplots(3,1,figsize=(10,8),layout='constrained',sharex=True)
    for r,ax in zip([v for v in reports.values() if v['spectral']],axes):
        sp=r['spectral']
        for i,name in enumerate(('roll','pitch','yaw')):
            ax.semilogy(sp['frequency_hz'],np.rad2deg(1.)**2*sp['base_power'][:,i],label=name)
        ax.set(title=Path(r['source']).name,ylabel='Base rate PSD',xlim=(.3,8.))
        ax.legend(ncols=3)
    axes[-1].set_xlabel('Frequency (Hz)')
    fig.savefig(out/'base_disturbance_spectra.png',dpi=155)
    plt.close(fig)


if __name__=='__main__':
    cli=ArgumentParser(description=__doc__)
    cli.add_argument('--out',required=True,type=Path)
    cli.add_argument('--selection',required=True,type=Path)
    cli.add_argument('--extra-selection',type=Path)
    cli.add_argument('--workers',type=int,default=4)
    args=cli.parse_args()
    args.out.mkdir(parents=True,exist_ok=False)
    run(args.out,args.selection,args.workers,args.extra_selection)
