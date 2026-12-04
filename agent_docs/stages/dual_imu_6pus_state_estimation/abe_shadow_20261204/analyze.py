"""Generate reproducible A/B/E CSV, JSON, and charts from one or more recordings."""
from argparse import ArgumentParser
from concurrent.futures import ProcessPoolExecutor
import csv
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial.transform import Rotation

from evaluate_formal_disturbance import read_json
from historical import references
from real_identify import sampled_positions
from replay_velocity import spectrums
from pus6_kinematics.analytical_6pus import Analytical6PusKinematics
from scenarios import STEP
from pus6_abe_shadow.core import METHODS
from pus6_abe_shadow.record import rows, write_json


def rms(x):
    return np.sqrt(np.mean(np.square(x),axis=0))


def vector_rms(x, mask):
    usable=mask & np.isfinite(x).all(axis=1)
    return np.linalg.norm(rms(x[usable])) if usable.any() else None


def percentiles(x):
    a=np.asarray(x,dtype=float)
    valid=np.isfinite(a).all(axis=1) if a.ndim==2 else np.isfinite(a)
    return np.percentile(a[valid],[50,95,99],axis=0) if valid.any() else None


def calibrate_raw(table):
    # Legacy consistency helpers treat -1 as missing and filter vector
    # contents independently. Recorded null maps to missing here.
    for one in table.values():
        for row in one:
            for key in ('orientation_covariance','angular_velocity_covariance','linear_acceleration_covariance'):
                if row[key][0] is None:
                    row[key][0]=-1.
            for key in ('orientation_xyzw','gyro_rad_s','acceleration_m_s2'):
                if None in row[key]:
                    row[key]=[np.nan if x is None else x for x in row[key]]
    return table


def native(both, epoch, t, first, meta):
    cap=dict(base_q_xyzw=first['base_reference_q'],platform_q_xyzw=first['platform_reference_q'])
    init=Rotation.from_matrix(meta.get('initialization_rotation_bp',first['branches']['A']['r_bp']))
    missing=np.full((len(t),3),np.nan)
    if not all(cap.values()):
        return np.full((len(t),3,3),np.nan),missing,np.zeros(len(t),dtype=bool)
    try:
        quat,gyro,_,valid,_=references(calibrate_raw(both),epoch,t,cap,init,meta['calibration'])
    except ValueError:
        return np.full((len(t),3,3),np.nan),missing,np.zeros(len(t),dtype=bool)
    base=np.einsum('nij,nj->ni',quat['B'],gyro['B'])
    return quat['P'],base,valid


def read_states(path):
    count=0
    boot=None
    output=[]
    anchor_checks=[]
    for row in rows(path):
        count+=1
        if not row['common_valid']:
            continue
        if boot is None:
            boot=row
        stamps={v['consume_ns'] for v in row['branches'].values()}
        assert stamps=={row['query_ns']}
        anchor_checks.append(len({v['anchor_cycle'] for v in row['branches'].values()})==1)
        slim={}
        for name,r in row['branches'].items():
            P=np.asarray(r['state_covariance'],float)
            slim[name]={**{key:r[key] for key in ('r_wp','r_bp','p_bp_m','v_bp_m_s','relative_omega_rad_s',
                'covariance_ns','anchor_ns','encoder_rx_ns','gyro_source_ns','state_std','innovation')},
                'cross_position_velocity':np.linalg.norm(P[:3,3:6]),
                'cov_min_eigenvalue':np.linalg.eigvalsh((P+P.T)*.5)[0]}
        output.append((row['query_ns'],slim))
    return count,boot,output,all(anchor_checks)


def ik_for(kin, pos, rot):
    pivot=pos[:,None,:]+np.einsum('nij,kj->nki',rot.as_matrix(),kin.platform_anchors_body)
    xy=pivot[:,:,:2]-np.asarray(kin.base_anchors)[:,:2]
    return (pivot[:,:,2]-np.sqrt(kin.strut_length**2-np.sum(xy*xy,axis=2)))/STEP


def analyze_one(path,out,horizon,window_override):
    meta=read_json(path/'metadata.json')
    queries,first,states,keys=read_states(path/'states.jsonl')
    info=dict(recording=str(path),source=meta['source'],queries=queries,common_queries=len(states),
              same_anchor_keys=keys,hardware_write_count=0)
    if not states:
        write_json(out/'summary.json',info | {'status':'no_common_state'})
        return info
    tt=np.array([s[0] for s in states],dtype=np.int64)
    epoch=int(meta.get('epoch_ns',tt[0]))
    t=(tt-epoch)*1e-9
    both={'base':[],'platform':[]}
    joints=[]
    for e in rows(path/'events.jsonl'):
        if e['kind']=='imu':
            both[e['data']['sensor']].append(e['data'])
        elif e['kind']=='joint':
            joints.append(e['data'])
    window=window_override if window_override is not None else meta.get('disturbance_window_s')
    active=(t>=window[0])&(t<=window[1]) if window is not None else np.zeros(len(t),dtype=bool)
    all_query=np.ones(len(t),dtype=bool)
    q0,q1=(sampled_positions(joints,t+h,epoch) for h in (0.,horizon))
    native_r,base,reference_ok=native(both,epoch,t,first,meta)
    native_r=Rotation.from_matrix(np.where(reference_ok[:,None,None],native_r,np.eye(3)))
    kin=Analytical6PusKinematics()
    base_a=[s['A'] for _,s in states]
    kp0=np.asarray([r['p_bp_m'] for r in base_a])
    kv0=np.asarray([r['v_bp_m_s'] for r in base_a])
    ka0=Rotation.from_matrix([r['r_bp'] for r in base_a])
    report,series,native_rates={}, {}, {}
    for name in METHODS:
        component=[r[name] for _,r in states]
        col=lambda key:np.asarray([r[key] for r in component])
        world=Rotation.from_matrix(col('r_wp'))
        rel=Rotation.from_matrix(col('r_bp'))
        p,v=col('p_bp_m'),col('v_bp_m_s')
        w=col('relative_omega_rad_s')
        displacement=ik_for(kin,p+horizon*v,Rotation.from_rotvec(horizon*w)*rel)-ik_for(kin,p,rel)
        future=(displacement-(q1-q0))/horizon
        ref_error=(world*native_r.inv()).as_rotvec(degrees=True)
        ref_error[~reference_ok]=np.nan
        correction=[]; ids=[]
        for i,r in enumerate(component):
            nxt=r['innovation']
            if nxt and nxt['innovation_p_m'] is not None and (not ids or ids[-1]!=nxt['anchor_ns']):
                correction.append(np.r_[1000*np.asarray(nxt['innovation_p_m']),np.rad2deg(nxt['innovation_theta_rad'])])
                ids.append(nxt['anchor_ns'])
        deltaR=(rel*ka0.inv()).as_rotvec(degrees=True)
        state_std=col('state_std')
        std=np.column_stack((1000*state_std[:,:6],np.rad2deg(state_std[:,6:9])))
        state_age=(tt-col('covariance_ns'))*1e-6
        ages=np.column_stack(([(tt[i]-r['gyro_source_ns']['B'])*1e-6 for i,r in enumerate(component)],
                              [(tt[i]-r['gyro_source_ns']['P'])*1e-6 for i,r in enumerate(component)],
                              (tt[:,None]-col('encoder_rx_ns'))*1e-6))
        pdelta=1000*(p-kp0)
        vdelta=1000*(v-kv0)
        native_rates[name]=np.full_like(w,np.nan)
        elapsed=np.diff(t)
        pair=(elapsed>0)&(elapsed<=.04)
        native_rates[name][1:][pair]=(world[1:]*world[:-1].inv()).as_rotvec()[pair]/elapsed[pair,None]
        data=dict(position_delta_from_A_mm=pdelta,velocity_delta_from_A_mm_s=vdelta,
            attitude_delta_from_A_deg=deltaR,native_error_deg=ref_error,future_error_steps_s=future,
            std=std,state_age_ms=state_age,ages_ms=ages,innovations=np.asarray(correction),
            innovation_t_s=(np.asarray(ids,dtype=np.int64)-epoch)*1e-9)
        series[name]=data
        report[name]=dict(
            position_range_mm=np.ptp(p,axis=0)*1000, velocity_rms_mm_s=np.linalg.norm(rms(v))*1000,
            attitude_delta_from_A_rmse_deg=vector_rms(deltaR,all_query),
            position_delta_from_A_rmse_mm=vector_rms(pdelta,all_query),
            velocity_delta_from_A_rmse_mm_s=vector_rms(vdelta,all_query),
            native_pose_difference_deg=vector_rms(ref_error,all_query),
            native_active_pose_difference_deg=vector_rms(ref_error,active),
            future_encoder_rate_difference_steps_s=vector_rms(future,all_query),
            active_future_encoder_rate_difference_steps_s=vector_rms(future,active),
            active_future_count=int((active&np.isfinite(future).all(1)).sum()),
            future_count=int(np.isfinite(future).all(1).sum()),
            native_pose_active_per_base_rate_s=None,
            posterior_std_p_mm_v_mm_s_theta_deg_p50_p95_p99=percentiles(std),
            cov_pv_cross_frobenius_percentiles=percentiles(col('cross_position_velocity')),
            lowest_cov_eigenvalue=np.nanmin(col('cov_min_eigenvalue')),
            covariance_state_age_ms_p50_p95_p99=percentiles(state_age),
            gyro_B_P_and_enc_1_to_6_age_ms_p50_p95_p99=percentiles(ages),
            distinct_innovations=len(correction),
            innovation_abs_p_mm_theta_deg_p50_p95_p99=percentiles(abs(np.asarray(correction))),
        )
        base_rate=vector_rms(np.rad2deg(base),active)
        if base_rate and report[name]['native_active_pose_difference_deg'] is not None:
            report[name]['native_pose_active_per_base_rate_s']=report[name]['native_active_pose_difference_deg']/base_rate
    shared=active & np.isfinite(base).all(1) & np.logical_and.reduce(
        [np.isfinite(v).all(1) for v in native_rates.values()])
    frequency=spectrums(t,shared,base,native_rates)
    if frequency is not None:
        # The existing spectral utility uses NaN for unobservable bins.
        from pus6_abe_shadow.record import finite_json
        frequency=finite_json(frequency)
    info.update(status='ok',active_queries=int(active.sum()),horizon_ms=1000*horizon,
        native_reference_queries=int(reference_ok.sum()),source_spectrum=frequency,branches=report,
        observation='Historical native attitude and future encoder change are consistency proxies.')
    write_json(out/'summary.json',info)
    paper_figures(out,t,window,series)
    np.savez_compressed(out/'paired_series.npz',time_s=t,query_ns=tt,active=active,
                        **{f'{m}_{key}':v for m,s in series.items() for key,v in s.items()})
    return info


def paper_figures(out,t,window,series):
    fig,axs=plt.subplots(3,1,figsize=(11,7),sharex=True,layout='constrained')
    fields=('native_error_deg','position_delta_from_A_mm','velocity_delta_from_A_mm_s')
    labels=('Native attitude difference (deg)','Position delta from A (mm)','Velocity delta from A (mm/s)')
    for ax,key,label in zip(axs,fields,labels):
        for name,x in series.items():
            ax.plot(t,np.linalg.norm(x[key],axis=1),lw=.8,label=name)
        if window:
            ax.axvspan(*window,color='grey',alpha=.12)
        ax.set_ylabel(label)
    axs[0].legend(ncols=3)
    axs[-1].set_xlabel('Time since reference (s)')
    fig.savefig(out/'pose_velocity.png',dpi=145)
    plt.close(fig)
    fig,axs=plt.subplots(3,1,figsize=(11,7),sharex=True,layout='constrained')
    for name,x in series.items():
        axs[0].plot(t,x['state_age_ms'],lw=.7,label=name)
        axs[1].plot(t,np.linalg.norm(x['std'][:,3:6],axis=1),lw=.7,label=name)
        if len(x['innovations']):
            axs[2].plot(x['innovation_t_s'],np.linalg.norm(x['innovations'][:,:3],axis=1),lw=.7,label=name)
    for ax,label in zip(axs,('Posterior state age (ms)','Velocity state standard deviation (mm/s)','FK position innovation (mm)')):
        if window:
            ax.axvspan(*window,color='grey',alpha=.12)
        ax.set_ylabel(label)
    axs[0].legend(ncols=3)
    axs[-1].set_xlabel('Time since reference (s)')
    fig.savefig(out/'covariance_innovation_age.png',dpi=145)
    plt.close(fig)


def batch(parent,out,workers,horizon,window_override=None):
    if (parent/'metadata.json').exists():
        inputs=[parent]
    else:
        inputs=sorted(p.parent for p in parent.glob('*/metadata.json'))
    if not inputs:
        raise ValueError(f'No Shadow recordings in {parent}')
    with ProcessPoolExecutor(max_workers=workers) as pool:
        jobs={}
        for p in inputs:
            destination=out/p.name
            destination.mkdir()
            jobs[p.name]=pool.submit(analyze_one,p,destination,horizon,window_override)
        results={k:f.result() for k,f in jobs.items()}
    write_json(out/'summary.json',results)
    with (out/'comparison.csv').open('w',newline='') as stream:
        cols=('position_delta_from_A_rmse_mm','velocity_delta_from_A_rmse_mm_s','attitude_delta_from_A_rmse_deg',
            'native_pose_difference_deg','native_active_pose_difference_deg','native_pose_active_per_base_rate_s',
            'future_encoder_rate_difference_steps_s','active_future_encoder_rate_difference_steps_s',
            'distinct_innovations','lowest_cov_eigenvalue')
        w=csv.writer(stream)
        w.writerow(('recording','branch','queries','common','active',*cols))
        for key,r in results.items():
            for method,s in r.get('branches',{}).items():
                w.writerow([key,method,r['queries'],r['common_queries'],r['active_queries'],*(s[k] for k in cols)])


if __name__=='__main__':
    cli=ArgumentParser(description=__doc__)
    cli.add_argument('recordings',type=Path)
    cli.add_argument('--out',required=True,type=Path)
    cli.add_argument('--workers',type=int,default=3)
    cli.add_argument('--horizon-ms',type=float,default=60.)
    cli.add_argument('--window-s',nargs=2,type=float,metavar=('START','STOP'))
    args=cli.parse_args()
    if not np.isfinite(args.horizon_ms) or args.horizon_ms<=0 or args.workers<1:
        cli.error('horizon and worker count must be positive')
    if args.window_s is not None and (not np.isfinite(args.window_s).all() or
                                     not 0<=args.window_s[0]<args.window_s[1]):
        cli.error('window must satisfy 0 <= START < STOP')
    args.out.mkdir(parents=True,exist_ok=False)
    batch(args.recordings,args.out,args.workers,args.horizon_ms*.001,args.window_s)
