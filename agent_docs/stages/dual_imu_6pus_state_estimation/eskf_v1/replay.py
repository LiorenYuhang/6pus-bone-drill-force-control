"""Event-arrival replay. Causal mode processes no future observation or IMU.

Full calibrated endpoint mode and explicitly reduced uncalibrated mode share
the existing UnifiedState output conventions, not a fictitious common covariance.
"""
import csv,json,time
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from reuse import serializable,StateQuality,UnifiedState,log
from model import EndpointESKF,State,Noise,Extrinsics
from degraded import NormConstrainedESKF
from data import Slots,OfflineInterpolator

METHODS=['fk_only','cv_fk','platform_fk','dual_fk','dual_no_fk','eskf_v1']


def noise_from_static(stats):
    def q(sensor,channel,floor):
        C=np.array(stats[sensor][channel]['effective_psd_under_iid'])
        return C+np.eye(3)*floor**2
    return Noise(q('base','angular_velocity',.00025),q('platform','angular_velocity',.00025),
        q('base','linear_acceleration',.004),q('platform','linear_acceleration',.004))


def run(data,obs,stats,out,method,mode='causal',extrinsics=None,start_ns=None,robust_pose=False):
    out=Path(out);out.mkdir(parents=True,exist_ok=False);full=extrinsics is not None and method!='cv_fk'
    if method=='dual_no_fk' and not full:
        result=dict(method=method,status='UNAVAILABLE',reason='No mounting rotations/lever arms: mechanical inertial dead reckoning is not identifiable. Not replaced with a constant pose pretending to be inertial propagation.',hardware_write_count=0)
        (out/'metrics.json').write_text(json.dumps(result,indent=2));return result
    slots=Slots();interp=OfflineInterpolator(data) if mode!='causal' else None
    bgb=np.array(stats['base']['gyro_bias']);bgp=np.array(stats['platform']['gyro_bias'])
    cgB=np.array(stats['base']['angular_velocity']['sample_covariance']);cgP=np.array(stats['platform']['angular_velocity']['sample_covariance'])
    events=[(r['monotonic_ns'],0,r) for r in data.base]+[(r['monotonic_ns'],1,r) for r in data.platform]+[(r['stamp'],2,r) for r in obs]
    events.sort(key=lambda r:(r[0],r[1]));model=None;epoch=None;latest_fk=None;previous_fk=None
    fk_p=fk_R=None;fk_v=np.zeros(3);fk_w=np.zeros(3);history=[];covariances=[];internal=[];innovations=[]
    stamps=[];publishes=[];qualities=[];ages=[];sources=[];biases=[];validities=[];runtime=[];last_advance=None
    missing_steps=0;future_uses=0;norm_applied=0;norm_rejected=0;first_fk=True
    def sampled(t):
        nonlocal future_uses
        raw,age,source=slots.sample(t) if interp is None else interp.sample(t)
        future_uses+=int(any(v is not None and v>t for v in source.values()))
        return raw,age,source
    def advance(t):
        nonlocal epoch,missing_steps,last_advance
        if epoch is None:epoch=t;return
        while epoch<t:
            dt=min((t-epoch)*1e-9,.01);raw,_,_=sampled(epoch)
            if model is not None:
                if full:
                    if method=='platform_fk' and raw['gP'] is not None and raw['aP'] is not None:
                        raw=dict(raw,gB=bgb.copy(),aB=extrinsics.C_B_IB.T@np.array([0.,0.,9.80665]))
                    if all(raw[k] is not None for k in ['gB','gP','aB','aP']):model.predict(raw,dt)
                    elif raw['gB'] is not None and raw['gP'] is not None:model.predict_gyro_only(raw,dt);missing_steps+=1
                    else:model.predict_missing(dt);missing_steps+=1
                else:model.predict(dt)
            epoch+=min(t-epoch,int(round(dt*1e9)))
        last_advance=t
    start_clock=time.perf_counter();costs=[]
    for stamp,kind,row in events:
        event_clock=time.perf_counter_ns()
        advance(stamp)
        if kind<2:
            slots.ingest('B' if kind==0 else 'P',row)
            if kind==1 and model is not None and not full and method not in ('fk_only','cv_fk'):
                raw,age,_=sampled(stamp)
                gp=None if raw['gP'] is None else raw['gP']-bgp;gb=None if raw['gB'] is None else raw['gB']-bgb
                # Per-channel causal age remains in output; a declared bound
                # margin accounts for inter-IMU arrival skew, not a fitted delay.
                age_sigma=.5*max([v for k,v in age.items() if k.startswith('g') and v is not None],default=0)/1000
                update=model.gyro_interval(gp,gb,cgP,cgB,age_sigma)
                norm_applied+=int(update.get('accepted',False));norm_rejected+=int('nis' in update and not update['accepted'])
        else:
            if model is None and method!='fk_only':
                if full:
                    d=row['p']+row['R']@extrinsics.l_P_m-extrinsics.l_B_m
                    calibrated_bias=stats.get('calibrated_bias',{})
                    state=State(d,np.zeros(3),row['R'].copy(),bgb.copy(),bgp.copy(),
                        np.asarray(calibrated_bias.get('accel_bias_B',[0.,0.,0.]),float),
                        np.asarray(calibrated_bias.get('accel_bias_P',[0.,0.,0.]),float))
                    model=EndpointESKF(state,extrinsics,noise_from_static(stats),gate=None if method=='dual_fk' else 22.4577444848,
                        fixed_base=method=='platform_fk',gyro_sample_cov=(cgB,cgP),robust_pose=robust_pose)
                else:model=NormConstrainedESKF(row['p'],row['R'],gate=None if method=='dual_fk' else 22.4577444848,use_base=method!='platform_fk')
                latest_fk=stamp;first_fk=False
            elif method=='fk_only' or (method!='dual_no_fk' and model is not None):
                if method=='fk_only':
                    if fk_p is not None:innovations.append(dict(stamp=stamp,index=row['index'],innovation=np.r_[row['p']-fk_p,log(row['R']@fk_R.T)],accepted=True,nis=None))
                else:
                    Rm=row['covariance_uninflated'] if method=='dual_fk' else row['covariance']
                    update=model.update(row['p'],row['R'],Rm)
                    innovations.append(dict(stamp=stamp,index=row['index'],**update))
                    if update['accepted']:latest_fk=stamp
            if method=='fk_only':
                if previous_fk is not None:
                    dt=(stamp-previous_fk['stamp'])*1e-9
                    fk_v=(row['p']-previous_fk['p'])/dt;fk_w=log(row['R']@previous_fk['R'].T)/dt
                fk_p=row['p'].copy();fk_R=row['R'].copy();previous_fk=row;latest_fk=stamp
        costs.append((time.perf_counter_ns()-event_clock)/1e6)
        if kind!=0 or (start_ns is not None and stamp<start_ns):continue
        if (method=='fk_only' and fk_p is None) or (method!='fk_only' and model is None):continue
        raw,age,source=sampled(stamp);a_fk=None if latest_fk is None else (stamp-latest_fk)/1e6
        valid_gyro=raw['gB'] is not None and raw['gP'] is not None
        quality='normal' if full else 'degraded'
        if (a_fk is None or a_fk>150) and method!='dual_no_fk':quality='missing_propagation'
        if not valid_gyro and method!='fk_only':quality='missing_propagation'
        if full and any(raw[k] is None for k in ['gB','gP','aB','aP']):quality='missing_propagation'
        if method=='fk_only':p,R,v,w=fk_p,fk_R,fk_v,fk_w;C=np.full((12,12),np.nan);P=None
        elif full:
            if valid_gyro:p,R,v,w,C=model.output(raw)
            else:
                p=model.state.d-model.state.R@extrinsics.l_P_m+extrinsics.l_B_m;R=model.state.R;v=np.full(3,np.nan);w=np.full(3,np.nan);C=np.full((12,12),np.nan)
            P=model.P
        else:p,R,v,w,C=model.output();P=model.P
        if not np.isfinite(p).all():quality='failed'
        # Dense arrays preserve all covariance terms; CSV is a readable index.
        history.append(np.r_[p,Rotation.from_matrix(R).as_quat(),v,w]);covariances.append(C.copy())
        if P is not None:internal.append(P.copy())
        stamps.append(stamp);publishes.append(time.monotonic_ns());qualities.append(quality)
        ages.append([np.nan if age[k] is None else age[k] for k in ['gB','gP','aB','aP']]+[np.nan if a_fk is None else a_fk])
        sources.append([-1 if source[k] is None else source[k] for k in ['gB','gP','aB','aP']])
        validities.append([raw[k] is not None for k in ['gB','gP','aB','aP']]+[a_fk is not None and a_fk<=150])
        if full and model is not None:biases.append(np.r_[model.state.bgB,model.state.bgP,model.state.baB,model.state.baP])
        else:biases.append(np.r_[bgb,bgp,[np.nan]*6])
    elapsed=time.perf_counter()-start_clock
    h=np.asarray(history);stamps=np.array(stamps,np.int64);C=np.asarray(covariances);age=np.asarray(ages);source=np.asarray(sources,np.int64)
    np.savez_compressed(out/'states.npz',stamp_ns=stamps,publish_stamp_ns=np.asarray(publishes,np.int64),
        p=h[:,:3],q_xyzw=h[:,3:7],v=h[:,7:10],omega=h[:,10:13],covariance=C,
        internal_covariance=np.asarray(internal),bias=np.asarray(biases),quality=np.asarray(qualities),
        data_age_ms=age,source_stamp_ns=source,measurement_validity=np.asarray(validities,bool))
    with (out/'states.csv').open('x',newline='') as f:
        writer=csv.writer(f);writer.writerow(['state_stamp','publish_stamp','px','py','pz','qx','qy','qz','qw','vx','vy','vz','wx','wy','wz','quality','gyro_base_age_ms','gyro_platform_age_ms','accel_base_age_ms','accel_platform_age_ms','fk_age_ms','covariance_trace'])
        for i in range(len(h)):writer.writerow([int(stamps[i]),publishes[i],*h[i],qualities[i],*age[i],float(np.trace(C[i]))])
    with (out/'innovations.jsonl').open('x') as f:
        for r in innovations:f.write(json.dumps(serializable(r))+'\n')
    meta=dict(method=method,mode=mode,status='KINEMATIC_BASELINE' if method=='fk_only' else ('KINEMATIC_CV_ABLATION' if method=='cv_fk' else ('CALIBRATED_MODEL' if full else 'DEGRADED_NO_EXTRINSICS')),
        internal_state_order=None if method=='fk_only' else ('d,w,theta,bgB,bgP,baB,baP' if full else 'p,v,theta,omega'),
        covariance_order='p,theta_B,coordinate_v,spatial_omega_B',covariance_artifact='states.npz',
        accel_aiding_enabled=full and method!='fk_only',gyro_direction_aiding_enabled=full and method!='fk_only',gyro_norm_aiding_enabled=not full and method not in ('fk_only','cv_fk'),
        accel_bias='estimated online with prior' if full and method!='fk_only' else 'unavailable; no invented six-face calibration',
        gyro_bias='estimated online' if full and method!='fk_only' else 'E0 static estimate held; unobservable drift not claimed identified',
        manufacturer_quaternion_used=False,visual_reference_used=False,independent_accuracy=False,
        runtime_s=elapsed,output_count=len(stamps),output_hz=float((len(stamps)-1)*1e9/(stamps[-1]-stamps[0])) if len(stamps)>1 else None,
        innovations=len(innovations),accepted_fk=sum(x['accepted'] for x in innovations),
        rejected_fk=sum(not x['accepted'] for x in innovations),gyro_norm_updates=norm_applied,gyro_norm_rejected=norm_rejected,
        missing_inertial_steps=missing_steps,future_input_use_count=future_uses,
        noncausal_fk_count=sum(r['noncausal'] for r in obs),
        limitation='real dual inertial drift unavailable without frame/lever-arm calibration' if not full else 'known extrinsic model only',
        fixed_base_assumption=method=='platform_fk',hardware_write_count=0)
    meta['event_compute_ms']={k:float(np.percentile(costs,n)) for k,n in [('p50',50),('p95',95),('p99',99),('max',100)]}
    meta['fk_robust_policy']=('Student_t_nu5_one_step_IRLS' if robust_pose else 'joint_NIS_hard_gate') if full else ('Gaussian_no_gate' if method=='dual_fk' else 'Student_t_nu5_one_step_IRLS')
    if not full:
        meta['gyro_bias_mean_covariance_under_stationary_AR1_approximation']={}
        for key in ['base','platform']:
            s=stats[key]['angular_velocity'];rho=max(s['lag1']);factor=(1+rho)/(1-rho)
            meta['gyro_bias_mean_covariance_under_stationary_AR1_approximation'][key]=(np.array(s['sample_covariance'])*factor/s['count']).tolist()
        meta['unobservable_gyro_bias_rw_prior_rad_s_per_sqrt_s']=2e-5
        meta['accel_bias_covariance']=None
    (out/'metadata.json').write_text(json.dumps(meta,indent=2)+'\n')
    return meta


def unified_at(archive,index,metadata):
    """Adapter to unchanged baseline UnifiedState; NPZ keeps dense covariances."""
    z=archive;p=z['p'][index];v=z['v'][index];w=z['omega'][index];C=z['covariance'][index]
    validity=dict(zip(['gyro_base','gyro_platform','accel_base','accel_platform','fk_constraint_recent'],
        z['measurement_validity'][index].tolist())) if 'measurement_validity' in z else {}
    validity.update(accel_aiding=metadata['accel_aiding_enabled'],
        directional_gyro=metadata['gyro_direction_aiding_enabled'],gyro_norm=metadata['gyro_norm_aiding_enabled'])
    return UnifiedState(state_stamp=int(z['stamp_ns'][index]),publish_stamp=int(z['publish_stamp_ns'][index]),
        r_BP_m=p,R_BP=Rotation.from_quat(z['q_xyzw'][index]).as_matrix(),
        rdot_BP_m_s=v if np.isfinite(v).all() else None,
        omega_rel_B_rad_s=w if np.isfinite(w).all() else None,
        covariance=C if np.isfinite(C).all() else None,
        data_age=dict(zip(['gB','gP','aB','aP','fk'],z['data_age_ms'][index].tolist())),
        quality=StateQuality(str(z['quality'][index])),
        measurement_validity=validity,
        source='eskf_v1_'+metadata['status'])
