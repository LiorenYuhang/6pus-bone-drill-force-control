"""Real-data tilt projection and effective timing sensitivity on observed motions."""
from argparse import ArgumentParser
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from scipy.signal import savgol_filter
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from benchmark import RawFK, axis_rms, write_json
from evaluate_formal_disturbance import bracket_valid, consecutive, stream
from historical import ARCHIVE, CAPTURE, archive_inputs, references
from identify import LABELS, matrices, pose_rows, spectral, fit
from scenarios import STEP
from v5_filter import cross_matrix


def chronological_pairs(t, q, indices, signs, rotations, positions):
    if not len(indices):
        return []
    T = cKDTree(q[indices])
    result = []
    for ai, bj in sorted(T.query_pairs(2, p=np.inf)):
        i,j = indices[[ai,bj]]
        if t[j]-t[i] < .5 or not np.any(signs[i]*signs[j]<0):
            continue
        result.append(dict(t_a_s=t[i],t_b_s=t[j],q_a=q[i],q_b=q[j],
            difference_in_q_steps_linf=np.max(abs(q[i]-q[j])),
            opposite_axes=np.flatnonzero(signs[i]*signs[j]<0)+1,
            fk_rotation_delta_deg=np.rad2deg((rotations[j]*rotations[i].inv()).magnitude()),
            fk_translation_delta_mm=1000*np.linalg.norm(positions[j]-positions[i])))
    return result


def sampled_positions(joints, grid, epoch):
    steps = np.asarray([x['actual_positions_steps'] for x in joints],dtype=float)
    reception = (np.asarray([x['per_axis_rx_done_monotonic_ns'] for x in joints],dtype=np.int64)-epoch)*1e-9
    value = np.full((len(grid),6),np.nan)
    for i in range(6):
        good = np.r_[True,np.diff(reception[:,i])>0]
        ts = reception[good,i]
        xi = np.searchsorted(ts, grid, side='right')
        k = np.clip(xi,1,len(ts)-1)
        valid = (xi>0)&(xi<len(ts))&(ts[k]-ts[k-1] <= .06)
        value[valid,i] = np.interp(grid[valid],ts,steps[good,i])
    return value


def gyro_track(rows, t, epoch, side, cal):
    ts,values,_ = stream(rows,'gyro_rad_s','angular_velocity_covariance',epoch)
    x = np.column_stack([np.interp(t,ts,v) for v in values.T])
    x = (x-np.asarray(cal['biases'][f'gyro_bias_{side}']))@np.asarray(cal[f'C_{side}_I{side}']).T
    x[~bracket_valid(ts,t)] = np.nan
    return x


def timing_sensitivity(both, t, epoch, cal, R, omega, ok, moving):
    offsets = np.arange(-20,21,2)*.001
    wb = gyro_track(both['base'],t,epoch,'B',cal)
    wp = np.stack([gyro_track(both['platform'],t+offset,epoch,'P',cal) for offset in offsets])
    mask = ok & moving & np.isfinite(wb).all(axis=1) & np.isfinite(wp).all(axis=(0,2))
    if mask.sum()<40:
        return dict(samples=int(mask.sum()),status='insufficient dynamic excitation')
    r = R[mask].as_matrix()
    values = (np.einsum('nij,knj->kni',r,wp[:,mask])+(-wb[mask]-omega[mask])[None,:,:])
    rms = np.sqrt(np.mean(np.sum(values**2,axis=2),axis=1))
    blocks = [ix for ix in np.array_split(np.arange(mask.sum()),4) if len(ix)>=10]
    opt = lambda z: float(1000*offsets[np.argmin(np.mean(z*z,axis=(1,2)))])
    base = wb[mask]
    plat = wp[10,mask]
    dt = .002
    d_wb = (gyro_track(both['base'],t+dt,epoch,'B',cal)-
            gyro_track(both['base'],t-dt,epoch,'B',cal))[mask]/(2*dt)
    d_wp = (wp[11,mask]-wp[9,mask])/(2*dt)
    valid = np.isfinite(d_wb).all(axis=1)
    design = np.stack([np.column_stack((np.eye(3),-rr, cross_matrix(wb_i),
        -rr@cross_matrix(wp_i), bd[:,None],-rr@pd[:,None]))
        for rr,wb_i,wp_i,bd,pd in zip(r[valid],base[valid],plat[valid],d_wb[valid],d_wp[valid])])
    scale = np.r_[np.full(6,np.deg2rad(.1)),np.full(6,np.deg2rad(.25)),.005,.005]
    return dict(samples=int(mask.sum()), offsets_ms=offsets*1000, rms_rate_difference_deg_s=np.rad2deg(rms),
        optimum_ms=opt(values), four_block_optima_ms=[opt(values[:,ix]) for ix in blocks],
        imu_rate_design=spectral(design.reshape(-1,14)*scale),
        rate_columns='B/P gyro biases, B/P extrinsic rotation errors, B/P effective host-clock shifts',
        rate_scales=scale)


def analyze(folder):
    both,joints,query,cal,geo,cap,init,_,_ = archive_inputs(folder)
    epoch = query[0]
    t = np.arange(0,(query[-1]-epoch)*1e-9,.02)
    quat,gyro,acc,pose_keep,_ = references(both,epoch,t,cap,init,cal)
    model = RawFK(cal,geo).geometry.baseline
    q = sampled_positions(joints,t,epoch)
    q_smooth = np.full_like(q,np.nan)
    dq = np.full_like(q,np.nan)
    for i,j in consecutive(np.isfinite(q).all(axis=1)):
        if j-i>=7:
            q_smooth[i+2:j-2] = savgol_filter(q[i:j],5,2,axis=0)[2:-2]
            dq[i+2:j-2] = savgol_filter(q[i:j],5,2,deriv=1,delta=.02,axis=0)[2:-2]
    speed = np.linalg.norm(dq,axis=1)
    valid = np.isfinite(q_smooth).all(axis=1)
    R, P, omega = np.broadcast_to(np.eye(3),(len(t),3,3)).copy(),np.zeros((len(t),3)),np.zeros((len(t),3))
    for i in np.flatnonzero(valid):
        q_m = .05+(q_smooth[i]-1000)*STEP
        f,J,_,_ = pose_rows(model,q_m)
        R[i],P[i] = f.rotation_matrix,f.position_m
        omega[i] = np.linalg.solve(J,dq[i]*STEP)[3:]
    R = Rotation.from_matrix(R)
    t_hat = R.apply(acc['P'])
    both_static = (np.linalg.norm(gyro['B'],axis=1)<.05)&(np.linalg.norm(gyro['P'],axis=1)<.05)
    acceleration_static = (abs(np.linalg.norm(acc['B'],axis=1)-9.80665)<.25)&(
                           abs(np.linalg.norm(acc['P'],axis=1)-9.80665)<.25)
    still = valid & both_static & acceleration_static & (speed<15)
    shift = 15
    sign = np.zeros_like(q_smooth)
    d = q_smooth[shift:]-q_smooth[:-shift]
    sign[shift:] = np.where(abs(d)>=2,np.sign(d),0)
    # At least 100 ms within one static visit. Keep distinct motion episodes.
    idx = np.array([(a+b)//2 for a,b in consecutive(still) if b-a>=6],dtype=int)
    pair = chronological_pairs(t,q_smooth,idx,sign,R,P)
    design, rhs = [], []
    for i in idx:
        imu = [np.asarray(cal[f'C_{s}_I{s}']).T@acc[s][i]+cal['biases'][f'accel_bias_{s}'] for s in ('B','P')]
        row = dict(q_steps=q_smooth[i],preceding_steps=q_smooth[i]-sign[i]*3,imu_specific_force=imu)
        A,b,*_ = matrices(model,row,cal,False)
        design.append(A)
        rhs.append(b)
    design = np.vstack(design) if design else np.empty((0,len(LABELS)))
    rhs = np.concatenate(rhs) if rhs else np.empty(0)
    def group(mask):
        wb, af = acc['B'][mask],t_hat[mask]
        tilt = np.rad2deg(np.arctan2(np.linalg.norm(np.cross(wb,af),axis=1),np.sum(wb*af,axis=1)))
        return dict(n=int(mask.sum()), tilt_rms_deg=float(axis_rms(tilt)) if len(tilt) else None)
    groups = {}
    masks = {'still':still,'moving_15_to_100':valid&(speed>=15)&(speed<100),
             'moving_over_100':valid&(speed>=100)}
    for key,mask in masks.items():
        groups[key] = group(mask&np.isfinite(t_hat).all(axis=1)&np.isfinite(acc['B']).all(axis=1))
        rmask = mask & pose_keep
        if np.any(rmask):
            native = Rotation.from_matrix(quat['B'][rmask]).inv()*Rotation.from_matrix(quat['P'][rmask])
            e = (R[rmask]*native.inv()).as_rotvec(degrees=True)
            groups[key]['relative_quat_axes_rms_deg'] = axis_rms(e)
    report = dict(visits=len(idx), duration_s=t[-1], pose_span_mm=1000*np.ptp(P[valid],axis=0),
        native_and_gravity_by_speed=groups, near_encoder_opposite_arrival_pairs=pair,
        direction_supported_visits=(abs(sign[idx])>0).sum(0),
        static_rank=spectral(design) if len(design)>=len(LABELS) else None,
        timing=timing_sensitivity(both,t,epoch,cal,R,omega,valid,speed>=30))
    return report, (design,rhs)


def run(out):
    folders = {'A_formal':next(CAPTURE.parent.glob('A_formal_*Z')),
               'A_retry':next(CAPTURE.parent.glob('A_retry_*Z')), 'B_retry':CAPTURE}
    prefixes = {'development_a085':'ccsv_a085_live_20261203_100018_',
        'development_a086':'ccsv_a086_live_20261203_101955_',
        'shadow_static':'ccsv_a087_run1_static_', 'shadow_dyn1':'ccsv_a087_run2_dyn1b_',
        'shadow_dyn2':'ccsv_a087_run3_dyn2_','shadow_dyn3':'ccsv_a087_run4_dyn3_',
        'shadow_basepush':'ccsv_a087_run5_basepush_'}
    folders |= {label:next(path for path in ARCHIVE.glob(prefix+'*') if path.is_dir()) for label,prefix in prefixes.items()}
    results, blocks = {}, {}
    fig,ax = plt.subplots(figsize=(8,4),layout='constrained')
    with ProcessPoolExecutor(max_workers=3) as pool:
        jobs = {label:pool.submit(analyze,folder) for label,folder in folders.items()}
        for label,folder in folders.items():
            results[label], blocks[label] = jobs[label].result()
            print(label,flush=True)
    for label,folder in folders.items():
        results[label]['source'] = str(folder.relative_to(ARCHIVE))
        tm = results[label]['timing']
        if 'offsets_ms' in tm:
            y = np.asarray(tm['rms_rate_difference_deg_s'])
            ax.plot(tm['offsets_ms'],y/y[10],label=label)
    dev = ('A_formal','A_retry','development_a085','development_a086')
    A,b = (np.concatenate([blocks[k][i] for k in dev]) for i in (0,1))
    coeff = fit(A,b)
    score = {}
    for label,(x,y) in blocks.items():
        if len(y):
            score[label] = dict(n=len(y),raw_rms=float(axis_rms(y)),calibrated_rms=float(axis_rms(y-x@coeff)))
    write_json(out/'real_identification.json',dict(hardware_write_count=0, sessions=results,
        exploratory_transfer=dict(development_sessions=dev,scaled_coefficients=coeff,
        spectrum=spectral(A),session_scores=score,field='projected dual-gravity consistency; not absolute pose')))
    ax.set(xlabel='Platform gyro query shift (ms)', ylabel='Relative rate discrepancy / zero-shift discrepancy')
    ax.grid(alpha=.2)
    ax.legend(fontsize=8,ncols=2)
    fig.savefig(out/'host_clock_sensitivity.png',dpi=160)


if __name__=='__main__':
    parser=ArgumentParser(description=__doc__)
    parser.add_argument('--out',type=Path,required=True)
    args=parser.parse_args()
    args.out.mkdir(parents=True,exist_ok=False)
    run(args.out)
