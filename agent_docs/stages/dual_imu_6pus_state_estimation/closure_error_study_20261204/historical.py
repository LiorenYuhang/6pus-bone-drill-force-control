"""Archived A/B and repeated-motion replays, including sensor-only consistency."""
from argparse import ArgumentParser
from concurrent.futures import ProcessPoolExecutor
from collections import defaultdict
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from benchmark import axis_rms, bank_for, paired_replay, write_json
from candidate import CandidateSettings
from evaluate_formal_disturbance import bracket_valid, consecutive, read_json, read_rows, stream
from evaluate_formal_disturbance_v2 import read_trial
from history import encoder_events
from scenarios import CALIBRATION_PATH, CAPTURE, calibration

ARCHIVE = CALIBRATION_PATH.parent.parent


def imu_rows(path, sensor):
    def vector(raw, field, keys):
        return [raw[field][key] for key in keys]
    for row in read_rows(path):
        raw = row['raw']
        yield dict(sensor=sensor, receipt_ns=row['monotonic_ns'],
            receiver_ros_ns=row['ros_now_ns'], header_ns=row['ros_header_ns'],
            orientation_xyzw=vector(raw,'orientation','xyzw'),
            gyro_rad_s=vector(raw,'angular_velocity','xyz'),
            acceleration_m_s2=vector(raw,'linear_acceleration','xyz'),
            **{k+'_covariance':raw[k+'_covariance'] for k in
               ('orientation','angular_velocity','linear_acceleration')})


def joint_rows(path):
    for row in read_rows(path):
        raw = row['raw']
        yield dict(now_ns=row['monotonic_ns'], uart_cycle_sequence=raw['uart_cycle_sequence'],
            actual_positions_steps=raw['raw_steps'], fault_codes=raw['fault_codes'],
            per_axis_rx_done_monotonic_ns=raw['per_axis_rx_done_monotonic_ns'])


def archive_inputs(folder):
    cal, geo = calibration()
    if (folder/'ab_meta.json').exists():
        trial = read_trial({'directory':str(folder)})
        both = trial['raw']
        joints, provenance = encoder_events(folder)
        cap = trial['plan']['imu_reference']['sample']
        init = Rotation.from_euler('xyz', trial['plan']['initial_pose_m_rad'][3:])
        meta = read_json(folder/'ab_meta.json')
        matching = read_json(CAPTURE/'ab_meta.json')
        cal = meta.get('dual_gyro_calibration', matching['dual_gyro_calibration'])
        geo = meta.get('dual_gyro_geometry', matching['dual_gyro_geometry'])
        query = np.array([r['target_request']['ns'] for r in trial['active'].values()], dtype=np.int64)
        recorded = [r.get('attitude',{}).get('attitude_feedback',{}) for r in trial['active'].values()]
        return both, joints, query, cal, geo, cap, init, provenance, recorded
    raw_dir, = (folder/'force/raw').glob('*/metadata.json')
    raw_dir = raw_dir.parent
    both = {s:list(imu_rows(raw_dir/f'{s}_imu.jsonl',s)) for s in ('base','platform')}
    collected = list(joint_rows(raw_dir/'joint_feedback.jsonl'))
    joints = []
    for row in collected:
        if joints and row['uart_cycle_sequence'] <= joints[-1]['uart_cycle_sequence']:
            continue
        joints.append(row)
    t0,t1 = joints[0]['now_ns'], joints[-1]['now_ns']
    query = np.arange(t0+100_000_000,t1,20_000_000,dtype=np.int64)
    cap = {s+'_q_xyzw':next(r['orientation_xyzw'] for r in rows
           if r['receipt_ns']>=t0 and r['orientation_covariance'][0]>=0) for s,rows in both.items()}
    from benchmark import RawFK
    from v5_replay import observe_joint
    fk = RawFK(cal, geo)
    observe_joint(fk, joints[0])
    if fk.geometry.latest is None:
        raise ValueError('initial FK unavailable for Shadow reference capture')
    init = Rotation.from_matrix(fk.geometry.latest['R'])
    return both,joints,query,cal,geo,cap,init,'joint feedback subscriber availability',None


def references(both, epoch, t, cap, init, cal):
    quat, gyro, acceleration, validity, meta = {}, {}, {}, {}, {}
    for sensor, side in (('base','B'),('platform','P')):
        ts,y,m = stream(both[sensor], 'orientation_xyzw', 'orientation_covariance', epoch)
        keep = bracket_valid(ts,t)
        quat[side] = np.full((len(t),3,3),np.nan)
        mount = Rotation.from_matrix(cal[f'C_{side}_I{side}'])
        r0 = Rotation.from_quat(cap[sensor+'_q_xyzw'])
        delta = mount*r0.inv()*Slerp(ts,Rotation.from_quat(y))(t[keep])*mount.inv()
        quat[side][keep] = ((init*delta) if side=='P' else delta).as_matrix()
        validity[side] = keep
        meta[side] = dict(quaternion=m)
        for field,cov,result,kind in [('gyro_rad_s','angular_velocity_covariance',gyro,'gyro'),
                                      ('acceleration_m_s2','linear_acceleration_covariance',acceleration,'accel')]:
            ts,y,meta[side][kind] = stream(both[sensor],field,cov,epoch)
            data = np.column_stack([np.interp(t,ts,column) for column in y.T])
            data[~bracket_valid(ts,t)] = np.nan
            if kind=='accel':
                data -= cal['biases']['accel_bias_'+side]
            result[side] = data@mount.as_matrix().T
    return quat, gyro, acceleration, validity['B']&validity['P'], meta


def discrepancy(traces, reference, keep, t):
    output = {}
    for name, seq in traces.items():
        if keep.sum():
            actual = Rotation.from_matrix([r['r_wp'] for r,k in zip(seq,keep) if k])
            e = (actual*reference[keep].inv()).as_rotvec(degrees=True)
            g = np.floor(t[keep]/2).astype(int)
            output[name] = dict(available=sum(r['valid'] for r in seq), axis_rms_deg=axis_rms(e),
                error_per_time_block=[dict(block=int(i), count=int((g==i).sum()),
                    sum_squared_deg2=float(np.sum(e[g==i]**2))) for i in np.unique(g)])
        else:
            output[name] = dict(available=sum(r['valid'] for r in seq), axis_rms_deg=None)
    return output


def repeats(t, steps, fkp, r_fk, r_proxy, tilt_vector):
    """Count separated visits; within one hold all frames count as one visit."""
    groups = defaultdict(list)
    for a,b in zip(np.r_[0,np.flatnonzero(np.any(np.diff(steps,axis=0),axis=1))+1],
                   np.r_[np.flatnonzero(np.any(np.diff(steps,axis=0),axis=1))+1,len(t)]):
        if b-a < 3 or t[b-1]-t[a] < .08:
            continue
        i = (a+b)//2
        prior = np.searchsorted(t,t[a]-.3)
        s = np.sign(steps[a]-steps[prior])
        s[abs(steps[a]-steps[prior])<2] = 0
        groups[tuple(steps[i])].append((i,s))
    opposite, same, visits, tilt_deltas = [], [], [], []
    for key, entries in groups.items():
        for (i,si),(j,sj) in zip(entries,entries[1:]):
            if t[j]-t[i]<.4:
                continue
            residual = (r_proxy[j]*r_proxy[i].inv()).as_rotvec(degrees=True)
            axes = np.flatnonzero(si*sj<0)+1
            visit = dict(t0_s=t[i],t1_s=t[j],steps=key,opposite_axes=axes,
                         native_relative_change_deg=residual,
                         identical_encoder_fk_change_deg=np.rad2deg((r_fk[j]*r_fk[i].inv()).magnitude()),
                         fk_position_change_mm=1000*np.linalg.norm(fkp[j]-fkp[i]),
                         gravity_vector_discrepancy_delta=tilt_vector[j]-tilt_vector[i])
            if len(axes):
                opposite.append(np.linalg.norm(residual))
            else:
                same.append(np.linalg.norm(residual))
            if np.isfinite(tilt_vector[[i,j]]).all():
                tilt_deltas.append(np.linalg.norm(tilt_vector[j]-tilt_vector[i]))
            visits.append(visit)
    return dict(plateau_keys=len(groups), plateau_visits=sum(map(len,groups.values())),
                separated_repeat_pairs=len(visits), opposite_pairs=len(opposite),
                opposite_rms_deg=float(axis_rms(opposite)) if opposite else None,
                unclassified_or_same_rms_deg=float(axis_rms(same)) if same else None,
                measured_gravity_consistency_delta_deg=float(axis_rms(tilt_deltas)) if tilt_deltas else None,
                pairs=visits)


def run_one(folder, settings, out):
    both, joints, query, cal, geo, cap, init, provenance, logged = archive_inputs(folder)
    epoch = query[0]
    t = (query-epoch)*1e-9
    imus = [r for rows in both.values() for r in rows]
    quat, gyro, a, ref_valid, inputs = references(both, epoch, t, cap, init, cal)
    quiet = (epoch+2_000_000_000,epoch+4_000_000_000)
    # Historic windows are used only when both rigid bodies are near-static.
    qmask = (t>=2)&(t<4)
    rate_p95 = {side:np.nanpercentile(np.linalg.norm(value[qmask],axis=1),95)
                for side,value in gyro.items()}
    if not all(np.isfinite(k) and k < .05 for k in rate_p95.values()):
        quiet = None
    traces = paired_replay(imus,joints,query,cap['base_q_xyzw'],cal,geo,bank_for(settings),quiet)
    reference = Rotation.from_matrix(np.where(ref_valid[:,None,None],quat['P'],np.eye(3)))
    use = {k:np.array([r['valid'] for r in v]) for k,v in traces.items()}
    fused = ref_valid & np.all([v for k,v in use.items() if k!='IMU only'],axis=0)
    all_valid = fused & use['IMU only']
    summary = discrepancy(traces, reference, all_valid, t)
    sustained = discrepancy({k:v for k,v in traces.items() if k!='IMU only'},reference,fused,t)
    use_fk = use['Raw FK'] & ref_valid
    poses = [r for r,k in zip(traces['Raw FK'],use_fk) if k]
    R = Rotation.from_matrix([r['r_bp'] for r in poses])
    relative_proxy = Rotation.from_matrix(quat['B'][use_fk]).inv()*reference[use_fk]
    p = np.array([r['p_bp_m'] for r in poses])
    j = np.maximum(np.searchsorted([r['now_ns'] for r in joints],query[use_fk],side='right')-1,0)
    steps = np.asarray([r['actual_positions_steps'] for r in joints])[j]
    af = R.apply(a['P'][use_fk])
    ab = a['B'][use_fk]
    gravity_difference = np.rad2deg(np.cross(ab,af)/(np.linalg.norm(ab,axis=1)*np.linalg.norm(af,axis=1))[:,None])
    er = (R*relative_proxy.inv()).as_rotvec(degrees=True)
    t_fk = t[use_fk]
    speed = np.linalg.norm(np.gradient(steps.astype(float), t_fk, axis=0),axis=1)
    moving = speed>100
    conditions = [r['fk_condition'] for r in poses]
    phase = {key:dict(count=int(mask.sum()), angles_rms_deg=axis_rms(er[mask]),
                     mean_position_mm=1000*np.mean(p[mask],axis=0))
             for key,mask in [('moving',moving),('slow',~moving)] if mask.any()}
    paired = repeats(t_fk,steps,p,R,relative_proxy,gravity_difference)
    residual_file = out/f'{folder.name}_residuals.npz'
    np.savez_compressed(residual_file,query_ns=query[use_fk],steps=steps,Fk_position_m=p,
                        orientation_difference_deg=er,raw_speed_steps_s=speed,
                        gravity_vector_discrepancy_deg=gravity_difference,condition=conditions)
    exact = []
    if logged is not None:
        for actual,again in zip(logged,traces['V3']):
            if actual.get('used')=='dual_gyro' and again['valid']:
                e = Rotation.from_matrix(np.asarray(actual['estimate']['r_wp'])@np.asarray(again['r_wp']).T)
                exact.append(np.rad2deg(e.magnitude()))
    rx = np.array([x['per_axis_rx_done_monotonic_ns'] for x in joints],dtype=np.int64)
    availability = np.array([x['now_ns'] for x in joints],dtype=np.int64)
    report = dict(source=str(folder.relative_to(ARCHIVE)), encoder_provenance=provenance,
        requests=len(query), joints=len(joints), imu_packets={k:len(v) for k,v in both.items()},
        scan_span_ms_percentiles=np.percentile(np.ptp(rx,axis=1)*1e-6,[50,95,99]),
        oldest_axis_age_ms_percentiles=np.percentile((availability-rx.min(1))*1e-6,[50,95,99]),
        condition_percentiles=np.percentile(conditions,[50,95,99]),
        ref_valid=int(ref_valid.sum()), paired_all=int(all_valid.sum()), sustained_paired=int(fused.sum()),
        quiet_bias_update=quiet is not None, quiet_rate_p95_rad_s=rate_p95, input_channels=inputs,
        same_input_all=summary,same_input_sustained=sustained,phase=phase,repeat=paired,
        exact_v3_logged=dict(matches=len(exact), median_max_deg=[np.median(exact),max(exact)] if exact else None))
    write_json(out/f'{folder.name}.json',report)
    return report, (t_fk, er, speed)


def run(out, selection, workers):
    candidate = CandidateSettings(**read_json(selection)['settings'])
    folders = [p for p in sorted(CAPTURE.parent.iterdir()) if (p/'raw_imu.jsonl').is_file()]
    folders += [next(path for path in ARCHIVE.glob(prefix+'*') if path.is_dir()) for prefix in
                ('ccsv_a085_live_20261203_100018_', 'ccsv_a086_live_20261203_101955_',
                 'ccsv_a087_run1_static_', 'ccsv_a087_run2_dyn1b_', 'ccsv_a087_run3_dyn2_',
                 'ccsv_a087_run4_dyn3_', 'ccsv_a087_run5_basepush_')]
    results = {}
    fig,axes = plt.subplots(2,2,figsize=(13,8),layout='constrained')
    names = ('A_formal','A_retry','B_formal','B_retry')
    with ProcessPoolExecutor(max_workers=workers) as pool:
        jobs = {}
        for folder in folders:
            if not (out/f'{folder.name}.json').is_file():
                print('Recorded:',folder.name,flush=True)
                jobs[folder] = pool.submit(run_one,folder,candidate,out)
        for folder in folders:
            if folder in jobs:
                report,(t,e,speed) = jobs[folder].result()
            else:
                report = read_json(out/f'{folder.name}.json')
                with np.load(out/f'{folder.name}_residuals.npz') as data:
                    t = (data['query_ns']-data['query_ns'][0])*1e-9
                    e = data['orientation_difference_deg']
                    speed = data['raw_speed_steps_s']
            results[folder.name] = report
            for ax, name in zip(axes.flat,names):
                if folder.name.startswith(name):
                    ax.scatter(speed,np.linalg.norm(e,axis=1),s=5,alpha=.25)
                    ax.set(title=name, xlabel='Six-axis encoder speed norm (steps/s)',
                           ylabel='FK/native relative discrepancy (deg)')
                    ax.grid(alpha=.2)
    fig.savefig(out/'ab_residual_vs_speed.png',dpi=155)
    plt.close(fig)
    write_json(out/'historical.json',dict(hardware_write_count=0, sessions=results))


if __name__=='__main__':
    parser = ArgumentParser(description=__doc__)
    parser.add_argument('--out',type=Path,required=True)
    parser.add_argument('--selection',type=Path,required=True)
    parser.add_argument('--workers',type=int,default=3)
    parser.add_argument('--resume',action='store_true')
    args = parser.parse_args()
    args.out.mkdir(parents=True,exist_ok=args.resume)
    run(args.out,args.selection,args.workers)
