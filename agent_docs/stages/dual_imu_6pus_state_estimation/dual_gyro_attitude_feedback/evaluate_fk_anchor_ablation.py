"""Frozen-trajectory ablations for B's Dual Gyro relative FK anchors.

The diagnostic arms replace logged estimates only. No controller or plant is rerun.
"""
from argparse import ArgumentParser
import json
from pathlib import Path

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from scipy.ndimage import median_filter
from scipy.spatial.transform import Rotation, Slerp

import evaluate_formal_disturbance as v1
import evaluate_formal_disturbance_v2 as v2


Z90 = v2.Z90
KEYS = ('A_original', 'A_repeat', 'B')


def rotation_sampler(t, q):
    slerp = Slerp(t, Rotation.from_quat(q))

    def at(times):
        if not np.all(v1.bracket_valid(t,times)):
            raise ValueError('requested diagnostic rotations outside valid native waveform brackets')
        return slerp(times)

    return at


def native_recovery(trial):
    folder = v2.resolve(trial['directory'])
    epoch = next(r['target_request']['ns'] for r in v1.read_rows(folder/'parent_reference_details.jsonl')
                 if r['target_request']['phase']=='stabilize')
    plan = v1.read_json(folder/'motion_parent_configuration.json')['plan']
    platform = [r for r in v1.read_rows(folder/'raw_imu.jsonl') if r['sensor']=='platform']
    t,q,quality = v1.stream(platform,'orientation_xyzw','orientation_covariance',epoch)
    reference = Rotation.from_euler('xyz',plan['initial_pose_m_rad'][3:])
    q0 = Rotation.from_quat(plan['imu_reference']['sample']['platform_q_xyzw'])
    angles = v1.resampler(t,q,lambda q: v2.so3_error(reference,reference*Z90*q0.inv()*q*Z90.inv()))
    _,end = trial['disturbance_s']
    rel = v1.time_grid(0.,v1.P.recovery_horizon_s)
    e = angles(end+rel)
    valid = np.isfinite(e).all(axis=1)
    within = valid & (np.linalg.norm(e,axis=1)<=v1.P.recovery_threshold_deg)
    first = next((float(rel[i]) for i,j in v1.consecutive(within)
                  if (j-i-1)/v1.P.analysis_hz >= v1.P.recovery_dwell_s), None)
    spans = {'first_5s': (0,5), '5_to_30s': (5,30), '0_to_30s': (0,30)}
    summary = dict(source='native Platform IMU for all trials',stop_s=end,
                   observed_samples=int(valid.sum()),grid_samples=len(rel),threshold_dwell_start_s=first,
                   quality=quality,windows={name:v2.stats(e[(rel>=lo)&(rel<=hi)])
                                            for name,(lo,hi) in spans.items()})
    return summary,(rel,e)


def preview_relative(estimator, now):
    if estimator.rotation is None or not estimator._gyro_ready(now):
        return None
    dt = (now-estimator.state_ns)*1e-9
    if dt < 0:
        raise ValueError('preview before propagation state')
    b,p = (estimator.gyros[s][1] for s in ('B','P'))
    return (Rotation.from_rotvec(-dt*b)*Rotation.from_matrix(estimator.rotation)*Rotation.from_rotvec(dt*p)).as_matrix()


def without_reanchors(context, rows, first_index):
    """Seed at a recorded query, then reproduce the IMU updates with no later FK resets."""
    from feedback import DualGyro, stamp_from_ros

    meta = v1.read_json(context['folder']/'ab_meta.json')
    shadow = DualGyro(meta['dual_gyro_calibration'],meta['dual_gyro_geometry'])
    raw = sorted((r for batch in context['raw'].values() for r in batch),key=lambda x:x['receipt_ns'])
    cursor = 0
    selection = rows[first_index:]
    angles = np.full((len(rows),3),np.nan)
    r0 = Rotation.from_matrix(rows[0]['attitude']['attitude_feedback']['reference_r_wp'])
    for i,row in enumerate(selection,start=first_index):
        entry = row['attitude']['attitude_feedback']['estimate']
        now = entry['consume_ns']
        while cursor<len(raw) and raw[cursor]['receipt_ns']<=now:
            v2.feed_recorded_imu(shadow,raw[cursor],stamp_from_ros)
            cursor+=1
        if i==first_index:
            shadow.rotation = np.array(entry['r_bp'])
            shadow.state_ns = now
        rp = preview_relative(shadow,now)
        if rp is not None:
            angles[i] = v2.so3_error(r0,Rotation.from_matrix(entry['r_wb']) * Rotation.from_matrix(rp))
    finite = np.isfinite(angles).all(axis=1)
    return angles,dict(seed_consume_ns=selection[0]['attitude']['attitude_feedback']['estimate']['consume_ns'],
                       valid_queries=int(finite.sum()),requested_queries=len(selection),
                       scope='no relative FK reset after seed; original logged Base estimate; not a closed-loop trajectory')


def first_persistent(t, signal, threshold, dwell_s):
    good = np.isfinite(signal)&(signal>=threshold)
    return next((float(t[i]) for i,j in v1.consecutive(good) if t[j-1]-t[i]>=dwell_s),None)


def timing_sensitivity(qbase, qplatform, times, anchors, r0, qb0, qp0):
    def anchor_yaw(t_b,t_p):
        rb=Z90*qb0.inv()*qbase(t_b)*Z90.inv()
        rp=r0*Z90*qp0.inv()*qplatform(t_p)*Z90.inv()
        return (v2.so3_error(r0,rb*anchors)-v2.so3_error(r0,rp))[:,2]
    reference=anchor_yaw(times,times)
    checks={}
    for offset in (-.020,-.010,.010,.020):
        checks[f'base_{offset*1000:+.0f}ms']=anchor_yaw(times+offset,times)-reference
        checks[f'platform_{offset*1000:+.0f}ms']=anchor_yaw(times,times+offset)-reference
    return checks


def gyro_static(context, event, mounts):
    start,end=event
    meta=v1.read_json(context['folder']/'ab_meta.json')
    summary={}
    for sensor,short in (('base','B'),('platform','P')):
        t,g,_=v1.stream(context['raw'][sensor],'gyro_rad_s','angular_velocity_covariance',context['epoch'])
        bias=np.asarray(meta['dual_gyro_calibration']['biases'][f'gyro_bias_{short}'])
        static={}
        for name,(a,b) in dict(initial_2_to_4=(2,4),pre_event=(start-12,start-2),
                               late_recovery=(end+10,end+30)).items():
            values=g[(t>=a)&(t<=b)]
            median=np.median(values,axis=0)
            static[name]=dict(samples=len(values),median_raw_deg_s=np.rad2deg(median),
                residual_after_calibrated_bias_in_body_deg_s=np.rad2deg(mounts[sensor].apply(median-bias)))
        summary[sensor]=dict(calibrated_bias_imu_deg_s=np.rad2deg(bias),windows=static)
    return summary


def anchors_ablation(context, trial):
    rows=[r for r in context['active'].values() if r['attitude']['attitude_feedback']['used']=='dual_gyro']
    anchors,base_unpredicted,replay=v2.replay_b(context,rows)
    now=(np.array([r['target_request']['ns'] for r in rows],dtype=np.int64)-context['epoch'])*1e-9
    qb0,qp0=(Rotation.from_quat(context['plan']['imu_reference']['sample'][name+'_q_xyzw']) for name in v1.SENSORS)
    r0=Rotation.from_euler('xyz',context['plan']['initial_pose_m_rad'][3:])
    nbase,nplatform=(rotation_sampler(*v2.orientation(context,name)) for name in v1.SENSORS)
    rb=Z90*qb0.inv()*nbase(now)*Z90.inv()
    rp=r0*Z90*qp0.inv()*nplatform(now)*Z90.inv()
    def estimate(row):
        return row['attitude']['attitude_feedback']['estimate']
    def info(row):
        return row['attitude']['attitude_feedback']
    bbase=v2.matrices(rows,lambda r:estimate(r)['r_wb'])
    relative=v2.matrices(rows,lambda r:estimate(r)['r_bp'])
    wp=v2.matrices(rows,lambda r:info(r)['used_r_wp'])
    qb_virtual=Rotation.from_quat([r['attitude']['imu']['base_q_xyzw'] for r in rows])
    qp_virtual=Rotation.from_quat([r['attitude']['imu']['platform_q_xyzw'] for r in rows])
    n_legacy_q=Rotation.from_quat([info(r)['legacy_imu']['platform_q_xyzw'] for r in rows])
    n_legacy_wp=v2.matrices(rows,lambda r:info(r)['legacy_r_wp'])
    rotations=dict(platform_product=v2.relative_angle(wp,bbase*relative),
        virtual_base=v2.relative_angle(Z90*qb0.inv()*qb_virtual*Z90.inv(),bbase),
        virtual_platform=v2.relative_angle(r0*Z90*qp0.inv()*qp_virtual*Z90.inv(),wp),
        native_legacy=v2.relative_angle(r0*Z90*qp0.inv()*n_legacy_q*Z90.inv(),n_legacy_wp))
    for name,value in rotations.items():
        if np.max(np.linalg.norm(value,axis=1))>1e-6:
            raise ValueError(f'quaternion or frame composition mismatch: {name}')
    e_native=v2.so3_error(r0,rp)
    e_anchor=v2.so3_error(r0,rb*anchors)
    e_propagated=v2.so3_error(r0,rb*relative)
    e_full=v2.so3_error(r0,wp)
    signals=dict(native_platform=e_native, full_fused=e_full,
        no_relative_gyro_propagation=v2.so3_error(r0,bbase*anchors),
        no_base_short_prediction=v2.so3_error(r0,base_unpredicted*relative),
        native_base_with_b_relative=e_propagated,
        native_base_with_fk_anchor=e_anchor)
    delta=dict(fk_anchor=e_anchor-e_native,relative_gyro=e_propagated-e_anchor,base_estimate=e_full-e_propagated)
    np.testing.assert_allclose(sum(delta.values()),e_full-e_native,atol=1e-9)
    start,end=trial['disturbance_s']
    seed=int(np.searchsorted(now,start-5.))
    signals['no_fk_refresh_after_pre_event_seed'],preview_limited=without_reanchors(context,rows,seed)
    signals['no_fk_refresh_after_first_active_seed'],preview_full=without_reanchors(context,rows,0)
    meta=v1.read_json(context['folder']/'ab_meta.json')
    mounts={s:Rotation.from_matrix(meta['dual_gyro_calibration'][key])
            for s,key in (('base','C_B_IB'),('platform','C_P_IP'))}
    cb,cp=(mounts[name] for name in v1.SENSORS)
    calibrated_rb=cb*qb0.inv()*nbase(now)*cb.inv()
    calibrated_rp=r0*cp*qp0.inv()*nplatform(now)*cp.inv()
    sensitivity=dict(timing_sweep=timing_sensitivity(nbase,nplatform,now,anchors,r0,qb0,qp0),
        calibrated_native_anchor_delta=v2.so3_error(r0,calibrated_rb*anchors)-v2.so3_error(r0,calibrated_rp))
    raw_inputs={r['uart_cycle_sequence']:r for r in v1.read_rows(context['folder']/'dual_gyro_joint_input.jsonl')}
    first=estimate(rows[0])
    first_input=raw_inputs[first['anchor_cycle']]
    age=np.array([r['target_request']['ns']-estimate(r)['anchor_ns'] for r in rows])*1e-6
    anchor_cycle=np.array([estimate(r)['anchor_cycle'] for r in rows])
    new_anchor=np.r_[True,np.diff(anchor_cycle)>0]
    landmark=dict(first_active_s=float(now[0]), first_active_anchor_steps=first_input['actual_positions_steps'],
        initial_capture_steps=np.rint(context['plan']['initial_steps']).astype(int),
        first_anchor_residual_deg=delta['fk_anchor'][0],
        first_anchor_attitude_relative_to_R0_deg=v2.relative_angle(anchors[0:1],r0)[0],
        distinct_anchor_updates=int(new_anchor.sum()),active_queries=len(rows),
        anchor_age_ms_p50_p95_max=np.percentile(age,[50,95,100]))
    grid=v1.time_grid(now[0],min(now[-1],end+30))
    drift=v2.interpolate(now,delta['fk_anchor'],grid)[:,2]
    smooth=median_filter(drift,size=51,mode='nearest')
    landmark['first_smoothed_0_2deg_dwell_s'] = first_persistent(grid,smooth,.20,.20)
    landmark['first_smoothed_0_6deg_dwell_s'] = first_persistent(grid,smooth,.60,2.)
    last = landmark['first_smoothed_0_6deg_dwell_s']
    if last is not None:
        i=int(np.searchsorted(now,last))
        landmark['dwell_entry_anchor_steps']=raw_inputs[anchor_cycle[i]]['actual_positions_steps']
    phase_boundaries=dict(first_2_to_4=(2.,4.),pre_main=(start-12,start-2),main=(start,end),
        recovery_0_to_5=(end,end+5),recovery_5_to_30=(end+5,end+30))
    early = next((interval for interval in trial['other_base_motion_intervals_s'] if interval[1]+11<start),None)
    if early is not None:
        phase_boundaries.update(early_motion=early,after_early_motion=(early[1]+1,early[1]+11))
        within=np.flatnonzero((grid>=early[0])&(grid<=early[1]+3.)&np.isfinite(smooth))
        peak=within[np.argmax(smooth[within])]
        landmark['first_early_peak_smoothed_s']=float(grid[peak])
        landmark['first_early_peak_smoothed_yaw_deg']=float(smooth[peak])
    steps=np.array([raw_inputs[k]['actual_positions_steps'] for k in anchor_cycle])
    pre=np.unique(steps[(now>=start-12)&(now<=start-2)],axis=0)
    late=np.unique(steps[(now>=end+5)&(now<=end+30)],axis=0)
    nearest=min(np.abs(late-row).max(axis=1).min() for row in pre)
    landmark['pre_vs_late_recovery_fk_anchor_step_match']=dict(
        unique_pre_poses=len(pre),unique_late_poses=len(late),
        closest_max_per_axis_distance_steps=int(nearest))
    diagnostics={}
    for label,(lo,hi) in phase_boundaries.items():
        pick=(now>=lo)&(now<=hi)
        diagnostics[label]=dict(interval_s=[lo,hi],
            error_by_arm={key:v2.stats(value[pick]) for key,value in signals.items()},
            telescope={key:v2.stats(value[pick]) for key,value in delta.items()},
            calibrated_native_anchor_delta=v2.stats(sensitivity['calibrated_native_anchor_delta'][pick]),
            timing_sweep_yaw_change_deg={key:{'p95_abs_deg':float(np.percentile(abs(value[pick]),95)),
                                                    'mean_deg':float(value[pick].mean())}
                                        for key,value in sensitivity['timing_sweep'].items()},
            encoder_steps_median=np.median(steps[pick],axis=0),
            distinct_anchor_cycles=int(np.unique(anchor_cycle[pick]).size))
    output=dict(replay=replay,rotations_max_error_deg={k:float(np.max(np.linalg.norm(v,axis=1))) for k,v in rotations.items()},
        native_time_matched_queries=len(now),landmarks=landmark,
        no_reanchor_preview=dict(pre_event_seed=preview_limited,first_active_seed=preview_full),
        ablation_apparent_recovery={k:v2.recovery_dwell(now,v,end) for k,v in signals.items()},
        static_gyro=gyro_static(context,(start,end),mounts),
        diagnostics=diagnostics,
        interpretation='Frozen trajectory and measured inputs. Alternative arms change estimated feedback only; no alternative physical Platform recovery is inferred.')
    return output,(now,signals,delta,smooth,grid)


def plot(out,timeline,recovery,trial):
    t,est,delta,smooth,grid=timeline
    start,end=trial['disturbance_s']
    fig,axs=plt.subplots(3,1,figsize=(12,8),sharex=True,layout='constrained')
    for key,label,color in [('native_platform','Native Platform','#305f83'),
        ('full_fused','Recorded Dual Gyro estimate','#b95330'),
        ('no_relative_gyro_propagation','FK anchor only relative','#6d812e'),
        ('native_base_with_b_relative','Native Base substitution','#925c92'),
        ('no_fk_refresh_after_pre_event_seed','No FK refresh after pre-event seed','#737373')]:
        axs[0].plot(t,est[key][:,2],label=label,color=color,lw=1)
    for key,label in [('fk_anchor','Relative FK anchor'),
                      ('relative_gyro','Relative gyro propagation'),
                      ('base_estimate','Base estimate substitution')]:
        axs[1].plot(t,delta[key][:,2],label=label,lw=1)
    axs[2].plot(grid,smooth,color='#305f83',label='1 s median of FK substitution')
    axs[2].axhline(.60,color='.45',ls='--',lw=.8,label='Landmark threshold')
    for ax,ylab in zip(axs,['Yaw error (deg)','Yaw error decomposition (deg)','FK contribution (deg)']):
        ax.axvspan(start,end,color='.75',alpha=.25)
        for left,right in trial['other_base_motion_intervals_s']:
            ax.axvspan(left,right,color='.85',alpha=.4)
        ax.set_ylabel(ylab)
        ax.set_xlim(0,end+30)
        ax.grid(alpha=.23)
        ax.legend(loc='upper right',fontsize=7.5)
    axs[-1].set_xlabel('Time since B stabilized (s)')
    axs[0].set_title('FK-anchor ablation on recorded B motion · shaded: early and main Base motions')
    fig.savefig(out/'fk_anchor_ablation.png',dpi=155)
    plt.close(fig)

    fig,ax=plt.subplots(figsize=(9.5,4.8),layout='constrained')
    for key,label,color in [('A_original','A original, native','#7698b1'),('A_repeat','A repeat, native','#305f83'),
                            ('B','B, native','#b95330')]:
        tt,e=recovery[key]
        ax.plot(tt,np.linalg.norm(e,axis=1),label=label,color=color,lw=1)
    mask=(t>=end)&(t<=end+30)
    ax.plot(t[mask]-end,np.linalg.norm(est['full_fused'][mask],axis=1),
            label='B fusion feedback (diagnostic)',color='#b95330',ls='--',lw=1.1)
    ax.axhline(v1.P.recovery_threshold_deg,color='.4',ls=':',lw=1)
    ax.set(xlabel='Time since actual disturbance end (s)',ylabel='Platform SO(3) error norm (deg)',
           title='Recovery | common native Platform IMU and B internal feedback')
    ax.grid(alpha=.25)
    ax.legend(fontsize=8)
    fig.savefig(out/'native_platform_recovery.png',dpi=155)
    plt.close(fig)


def main():
    p=ArgumentParser(description=__doc__)
    p.add_argument('--v2',type=Path,required=True)
    p.add_argument('--out',type=Path,required=True)
    args=p.parse_args()
    baseline=v1.read_json(args.v2)
    if baseline.get('version')!='manual-disturbance-v2':
        p.error('expected the preserved V2 report')
    trials=baseline['trials']
    if any(args.out.resolve().is_relative_to(v2.resolve(t['directory'])) for t in trials.values()):
        p.error('output must be outside raw trials')
    recoveries,trace={},{}
    for name in KEYS:
        recoveries[name],trace[name]=native_recovery(trials[name])
    context=v2.read_trial(trials['B'])
    original=v1.read_json(Path(baseline['source_v1']))
    b=dict(trials['B'],other_base_motion_intervals_s=original['trials']['B']['other_base_motion_intervals_s'])
    diagnostic,series=anchors_ablation(context,b)
    args.out.mkdir(parents=True,exist_ok=False)
    result=dict(version='fk-anchor-ablation-v1',source_v2=str(args.v2.resolve()),trials={k:t['directory'] for k,t in trials.items()},
                native_recovery=recoveries,b_diagnostic=diagnostic,hardware_write_count=0,
                units='orientation errors in SO(3) rotation vector degrees, z component called Yaw')
    with (args.out/'metrics.json').open('x') as f:
        json.dump(v1.clean(result),f,indent=2,allow_nan=False)
        f.write('\n')
    plot(args.out,series,trace,b)
    print(json.dumps(v1.clean(dict(replay=diagnostic['replay'],landmarks=diagnostic['landmarks'],
        native_recovery={k:v['threshold_dwell_start_s'] for k,v in recoveries.items()},
        b_fused_feedback_dwell=diagnostic['ablation_apparent_recovery']['full_fused'],
        output_dir=str(args.out.resolve()),hardware_write_count=0)),indent=2))


if __name__=='__main__':
    main()
