"""Offline V2 real-run review: handover, tracking, finite-band frame and hold.

Uses the corrected control origin, never the original filter history as world
position. Two-sided interpolation below is explicitly offline display/analysis;
no time shift is optimized into the reported tracking errors. No hardware API.
"""
import argparse,csv,collections
from analyze_real import read,stats,rate,log_batch
from control_adapter import *
from scipy.spatial.transform import Slerp

def rms(a):return np.sqrt(np.mean(np.asarray(a)**2,axis=0))
def lag_profile(reference,actual,dt=.02,max_lag_s=1.5):
    limit=round(max_lag_s/dt);pairs=[]
    for k in range(-limit,limit+1):
        a=reference[:len(reference)-k] if k>0 else reference[-k:];b=actual[k:] if k>0 else actual[:len(actual)+k]
        if len(a)<10 or min(np.std(a),np.std(b))<1e-9:continue
        pairs.append((float(np.corrcoef(a,b)[0,1]),k))
    if not pairs:return None
    c,k=max(pairs)
    return dict(lag_ms=k*dt*1000,correlation=c,search_boundary_hit=abs(k)==limit,search_half_width_ms=max_lag_s*1000,
        interpretation='positive means output trails input; correlation diagnostic, not identified pure delay')
def spans(mask,stamps):
    runs=[];begin=None
    for k,valid in enumerate(mask):
        if valid and begin is None:begin=k
        if begin is not None and (not valid or k==len(mask)-1):
            end=k if valid else k-1;runs.append(dict(start_index=begin,end_index=end,duration_s=(int(stamps[end])-int(stamps[begin]))*1e-9));begin=None
    return runs

def write_csv(path,rows):
    with path.open('x') as f:
        fields=list(dict.fromkeys(k for r in rows for k in r));w=csv.DictWriter(f,fieldnames=fields);w.writeheader();w.writerows(rows)

def perf_summary(folder):
    result={}
    for label,file in [('parent','parent_cycles.jsonl'),('child','child_perf_cycles.jsonl')]:
        rows=read(folder/file)
        if not rows:continue
        d=dict(cycle_rate=rate([r['cycle_start_ns'] for r in rows]),
            work_ms=stats([(r.get('work_end_ns',r['cycle_end_ns'])-r['cycle_start_ns'])*1e-6 for r in rows]),
            cpu_ms=stats([r['process_cpu_duration_ns']*1e-6 for r in rows]),
            max_record_queue_depth=max(r['queue_depth'] for r in rows),last_missed_deadline_count=rows[-1]['missed_deadline_count'])
        if label=='parent':
            d.update(publish_intervals_ms=stats(np.diff([r['reference_publish_ns'] for r in rows])*1e-6),
                reference_compute_ms=stats([(r['reference_end_ns']-r['reference_start_ns'])*1e-6 for r in rows]))
        else:
            d.update(imu_age_ms={s:stats([r['imu_age_ms'][s] for r in rows]) for s in ['base','platform']},
                publish_to_receive_ms=stats([(r['child_receive_ns']-r['reference_publish_ns'])*1e-6 for r in rows]),
                publish_to_cycle_ms=stats([(r['cycle_start_ns']-r['reference_publish_ns'])*1e-6 for r in rows]),
                backlog_frames=sum(r['ipc_backlog'] for r in rows))
        result[label]=d
    return result

def analyze(session,out,previous):
    out.mkdir(parents=True,exist_ok=False);control=session/'control';report=json.loads((session/'experiment_report.json').read_text())
    rows=read(control/'tracking.jsonl');states=read(session/'estimator/estimator_state.jsonl');rawdir=next((session/'raw').glob('*/metadata.json')).parent
    raw={name:read(rawdir/(name+'.jsonl')) for name in ['base_imu','platform_imu','joint_feedback']}
    switch=next(i for i,r in enumerate(rows) if r['attitude'].get('stage_d_mode')=='six_dof');end=next(i for i,r in enumerate(rows) if r['phase']=='final_hold')
    first=next(r for r in rows if r['phase']=='stabilize');epoch=first['ns'];ns=np.array([r['ns'] for r in rows],np.int64);t=(ns-epoch)*1e-9
    actual=np.array([r['actual_pose_m_rad'] for r in rows]);target=np.array([r['target_pose_m_rad'] for r in rows]);q=np.array([r['actual_positions_steps'] for r in rows]);qt=np.array([r['target_positions_steps'] for r in rows]);curr=np.array([r['currents_ma'] for r in rows])
    mode=np.array([r['attitude']['stage_d_mode'] for r in rows]);req=np.array([r['attitude'].get('requested_q_m',.05+(np.array(r['target_positions_steps'])-1000)*25e-6) for r in rows]);governed=.05+(qt-1000)*25e-6
    R0=Rotation.from_euler('xyz',report['plan']['initial_pose_m_rad'][3:]).as_matrix()
    rot_error=log_batch(Rotation.from_euler('xyz',actual[:,3:]).as_matrix()@Rotation.from_euler('xyz',target[:,3:]).as_matrix().transpose(0,2,1))
    raw_R=np.array([Rotation.from_euler('xyz',r['attitude']['legacy']['desired_pose_m_rad'][3:]).as_matrix()
        if 'legacy' in r['attitude'] else Rotation.from_euler('xyz',r['target_pose_m_rad'][3:]).as_matrix() for r in rows])
    shaper_rotation_error=log_batch(Rotation.from_euler('xyz',target[:,3:]).as_matrix()@raw_R.transpose(0,2,1))
    start_packet=rows[switch]['attitude'];origin=IncrementalTranslation(start_packet['base_raw'],start_packet['initial_hold_acceleration_W_m_s2'])
    # Offline reconstruction of the exact incremental-origin definition. The
    # old generic analyzer uses raw p_WB, which is NOT the V2 control origin.
    stamp=np.array([s['state_stamp_ns'] for s in states],np.int64);ts=(stamp-epoch)*1e-9
    rB=Slerp(ts,Rotation.from_matrix([s['base']['R_WB'] for s in states]))
    rP=Slerp(ts,Rotation.from_matrix([s['platform_rotation_increment'] for s in states]))
    p_inc=np.full((len(states),3),np.nan)
    for k,s in enumerate(states):
        if s['base']['filter_clock_s']>=start_packet['base_raw']['filter_clock_s']:p_inc[k]=origin.get(s['base']).p_WB
    overlap=(ns>=stamp[0])&(ns<=stamp[-1]);Rb=np.full((len(rows),3,3),np.nan);Pinc=np.full_like(Rb,np.nan)
    Rb[overlap]=rB(t[overlap]).as_matrix();Pinc[overlap]=rP(t[overlap]).as_matrix()
    base_angle=np.full((len(rows),3),np.nan);platform_angle=base_angle.copy();world_fk_angle=base_angle.copy()
    base_angle[overlap]=log_batch(Rb[overlap]);platform_angle[overlap]=log_batch(R0@Pinc[overlap]@R0.T)
    world_fk_angle[overlap]=log_batch(Rb[overlap]@Rotation.from_euler('xyz',actual[overlap,3:]).as_matrix()@R0.T)
    bp=np.full((len(rows),3),np.nan);valid_inc=np.isfinite(p_inc).all(axis=1);post=overlap&(ns>=stamp[valid_inc][0])
    bp[post]=np.column_stack([np.interp(ns[post],stamp[valid_inc],p_inc[valid_inc,i]) for i in range(3)])
    world_p=bp+np.einsum('nij,nj->ni',Rb,actual[:,:3]);world_target=np.array(start_packet['desired_world_p_m'])
    summary=dict(source=str(session.resolve()),hardware_write_count_this_analysis=0,
        native={k:report[k] for k in ['outcome','error','control_cycles','all_mode3_confirmed','all_mode0_exit_confirmed','serial_closed','hardware_write_count','recording','bridge_recording','stages']},
        interpolation='two-sided host-time interpolation for offline display only; no optimized lag used in RMSE',
        translation='V2 incremental finite-band base estimate, not independent world XYZ truth',
        performance=perf_summary(control),sensor_rates={k:rate([r['monotonic_ns'] for r in v]) for k,v in raw.items()},
        estimator_rate=rate(stamp),estimator_compute_ms=stats([s['compute_duration_ns']*1e-6 for s in states]),
        collector=json.loads((rawdir/'summary.json').read_text()),estimator_health=json.loads((session/'estimator/health.json').read_text()),
        scan_span_ms=stats([(max(r['feedback_rx_ns'])-min(r['feedback_rx_ns']))*1e-6 for r in rows]),windows={})
    seq=np.array([r['raw']['uart_cycle_sequence'] for r in raw['joint_feedback']])
    summary['joint_topic_coverage']=dict(first_uart_cycle=int(seq[0]),last_uart_cycle=int(seq[-1]),sequence_gaps=int(sum(np.diff(seq)!=1)),
        native_cycles=len(rows),topic_records=len(seq),interpretation='initial cycles before DDS topic reception remain in native tracking/UART; no inferred device-sample loss count')
    for label,mask in [('legacy',mode=='legacy_attitude'),('handover',(mode=='six_dof')&(t<t[switch]+1)),
        ('early_full_9_to_14s',(t>=9)&(t<14)),('late_full_14_to_33s',(mode=='six_dof')&(t>=14)),('six_dof',mode=='six_dof'),('final_hold',mode=='final_hold')]:
        a=np.where(mask)[0];rotmask=mask&overlap
        refv=np.array([rows[k]['attitude'].get('reference_velocity_m_s',[0]*6) for k in a]);refa=np.array([rows[k]['attitude'].get('reference_acceleration_m_s2',[0]*6) for k in a])
        d=dict(frames=len(a),duration_s=t[a[-1]]-t[a[0]],position_tracking_rms_mm=rms(actual[mask,:3]-target[mask,:3])*1000,
            position_tracking_max_abs_mm=np.max(abs(actual[mask,:3]-target[mask,:3]),axis=0)*1000,
            rotation_tracking_rms_deg=rms(rot_error[mask])*180/np.pi,rotation_tracking_max_deg=np.max(abs(rot_error[mask]),axis=0)*180/np.pi,
            shaper_rotation_deformation_rms_deg=rms(shaper_rotation_error[mask])*180/np.pi,
            shaper_rotation_deformation_max_deg=np.max(abs(shaper_rotation_error[mask]),axis=0)*180/np.pi,
            actual_relative_xyz_p2p_mm=np.ptp(actual[mask,:3],axis=0)*1000,actual_relative_rpy_p2p_deg=np.ptp(actual[mask,3:],axis=0)*180/np.pi,
            joint_tracking_rms_steps=rms(qt[mask]-q[mask]),joint_tracking_max_abs_steps=np.max(abs(qt[mask]-q[mask]),axis=0),
            shaper_gap_rms_steps=rms((req[mask]-governed[mask])/25e-6),shaper_gap_max_abs_steps=np.max(abs((req[mask]-governed[mask])/25e-6),axis=0),
            reference_constrained_fraction=float(np.mean([rows[k]['attitude'].get('reference_saturated',False) for k in a])),
            speed_limit_frame_fraction=np.mean(abs(refv)>=.99*report['plan']['outer_parameters']['reference_speed_m_s'],axis=0),
            acceleration_limit_frame_fraction=np.mean(abs(refa)>=.99*report['plan']['outer_parameters']['reference_acceleration_m_s2'],axis=0),
            current_max_ma=np.max(abs(curr[mask]),axis=0),fault_frames=sum(any(rows[k]['fault_codes']) for k in a),
            base_rotation_rms_deg=rms(base_angle[rotmask])*180/np.pi,platform_quaternion_rms_deg=rms(platform_angle[rotmask])*180/np.pi,
            platform_world_fk_rms_deg=rms(world_fk_angle[rotmask])*180/np.pi,
            attitude_consistency_rms_deg=rms(log_batch((R0@Pinc[rotmask])@(Rb[rotmask]@Rotation.from_euler('xyz',actual[rotmask,3:]).as_matrix()).transpose(0,2,1)))*180/np.pi)
        if label=='six_dof':
            d['finite_band_world_position_error_rms_mm']=rms(world_p[mask]-world_target)*1000
            # Delay estimate uses actual publish time and per-axis feedback RX.
            unique=list({rows[k]['command_seq']:rows[k] for k in a}.values())
            ct=(np.array([r['reference_timestamp_ns'] for r in unique])-epoch)*1e-9
            command=np.array([r['target_positions_steps'] for r in unique]);rq=np.array([r['attitude']['requested_q_m'] for r in unique])/25e-6
            d['lag_diagnostic']=[]
            for axis in range(6):
                ft=(np.array([rows[k]['feedback_rx_ns'][axis] for k in a])-epoch)*1e-9
                grid=np.arange(max(ct[0],ft[0]),min(ct[-1],ft[-1]),.02)
                cmd=np.interp(grid,ct,command[:,axis]);feedback=np.interp(grid,ft,q[mask,axis]);request=np.interp(grid,ct,rq[:,axis])
                d['lag_diagnostic'].append(dict(request_to_governed=lag_profile(request,cmd),published_command_to_feedback=lag_profile(cmd,feedback),
                    qualification='mixed manual input, correlation diagnostic, not identified pure delay; no RMSE time shift'))
        summary['windows'][label]=d
    prev=read(previous/'control/tracking.jsonl');pi=next(i for i,r in enumerate(prev) if r['attitude'].get('stage_d_mode')=='six_dof')
    def jump(rs,k):
        return dict(ns=rs[k]['ns'],uart_cycle_sequence=rs[k]['uart_cycle_sequence'],command_seq=rs[k]['command_seq'],
            raw_ik_jump_steps=(np.array(rs[k]['attitude']['requested_q_m'])-np.array(rs[k-1]['attitude']['requested_q_m']))/25e-6,
            dispatched_jump_steps=np.array(rs[k]['target_positions_steps'])-np.array(rs[k-1]['target_positions_steps']),
            dispatched_xyz_jump_mm=(np.array(rs[k]['target_pose_m_rad'][:3])-np.array(rs[k-1]['target_pose_m_rad'][:3]))*1000)
    summary['switch_comparison']=dict(previous=jump(prev,pi),current=jump(rows,switch))
    active=mode=='six_dof';active_indices=np.where(active)[0];worst_index=active_indices[np.argmax(abs(shaper_rotation_error[active,2]))];wr=rows[worst_index]
    pose_request=np.r_[wr['attitude']['task_pd_p_m'],wr['attitude']['legacy']['desired_pose_m_rad'][3:]]
    reconstructed_q=np.asarray(Analytical6PusKinematicsBaseline().kin.inverse_kinematics(pose_request))
    summary['worst_yaw_reference_deformation']=dict(ns=wr['ns'],elapsed_parent_s=wr['phase_elapsed_s'],uart_cycle=wr['uart_cycle_sequence'],command_seq=wr['command_seq'],
        raw_requested_pose_m_rad=pose_request,governed_pose_m_rad=target[worst_index],actual_fk_pose_m_rad=actual[worst_index],
        rotation_deformation_vector_deg=shaper_rotation_error[worst_index]*180/np.pi,
        raw_ik_reconstruction_max_difference_steps=float(np.max(abs(reconstructed_q-req[worst_index]))/25e-6),
        raw_yaw_range_deg=np.rad2deg(Rotation.from_matrix(raw_R[active]).as_euler('xyz')[:,2])[[np.argmin(Rotation.from_matrix(raw_R[active]).as_euler('xyz')[:,2]),np.argmax(Rotation.from_matrix(raw_R[active]).as_euler('xyz')[:,2])]],
        governed_yaw_range_deg=np.rad2deg([np.min(target[active,5]),np.max(target[active,5])]))
    save(out/'worst_yaw_cycle.json',wr)
    hold=rows[end:];ht=ns[end:];hsettings=report['plan']['settings'];pos=np.abs(qt[end:]-q[end:])<=hsettings['tolerance_steps']+1e-9
    z=np.array([abs(r['actual_z_m']-r['target_z_m'])<=hsettings['z_tolerance_m'] for r in hold]);vel=np.array([r['experiment_hold_velocity']['valid'] and max(r['experiment_hold_velocity']['speed_bound_m_s'])<=hsettings['velocity_tolerance_m_s'] for r in hold])
    good=np.array([r['experiment_hold_settled'] for r in hold]);runs=spans(good,ht)
    assert np.array_equal(good,pos.all(axis=1)&z&vel),'logged hold verdict differs from reconstructed criteria'
    save(out/'analysis_checks.json',dict(native_pid_target_vs_dispatched_q_max_difference_steps=float(np.max(abs(np.asarray(wr['pid']['joint_target_m'])-governed[worst_index]))/25e-6),
        hold_verdict_reconstruction_matches=True,hardware_write_count_this_analysis=0,original_records_modified=False))
    summary['final_hold']=dict(frames=len(hold),required_continuous_s=hsettings['settle_seconds']+hsettings['hold_seconds'],
        position_fail_frames=int(sum(~pos.all(axis=1))),position_fail_by_axis=np.sum(~pos,axis=0),z_fail_frames=int(sum(~z)),velocity_fail_frames=int(sum(~vel)),
        jointly_settled_frames=int(sum(good)),longest_continuous_s=max((r['duration_s'] for r in runs),default=0),settled_runs=runs,
        last_reference_velocity_mm_s=np.array(rows[end-1]['attitude']['reference_velocity_m_s'])*1000,
        first_measured_joint_velocity_mm_s=np.array(rows[end]['pid']['joint_velocity_m_s'])*1000,
        held_target_pose_m_rad=target[end],last_actual_pose_m_rad=actual[-1],
        target_steps=qt[end],last_actual_steps=q[-1],last_position_error_steps=qt[-1]-q[-1],
        late_5_to_15s_position_p2p_steps=np.ptp(np.array([r['actual_positions_steps'] for r in hold if 5<=r['phase_elapsed_s']<15]),axis=0))
    hcsv=[]
    for k,r in enumerate(hold):
        f=dict(ns=r['ns'],elapsed_s=r['phase_elapsed_s'],position_ok=bool(pos[k].all()),z_ok=bool(z[k]),velocity_ok=bool(vel[k]),settled=bool(good[k]))
        for i in range(6):f.update({f'position_error_steps_{i+1}':r['position_error_steps'][i],f'raw_steps_{i+1}':r['actual_positions_steps'][i],f'hold_velocity_reason_{i+1}':r['experiment_hold_velocity']['axes'][i]['reason']})
        hcsv.append(f)
    write_csv(out/'hold_criteria.csv',hcsv)
    flat=[]
    for k,r in enumerate(rows):
        f=dict(ns=r['ns'],t_stabilize_s=t[k],mode=mode[k],command_seq=r['command_seq'])
        for label,array in [('actual_pose_m_rad',actual[k]),('target_pose_m_rad',target[k]),('actual_steps',q[k]),('target_steps',qt[k]),('requested_q_m',req[k]),('current_ma',curr[k]),('base_rotation_rad',base_angle[k]),('platform_quat_rotation_rad',platform_angle[k]),('world_fk_rotation_rad',world_fk_angle[k]),('base_increment_p_m',bp[k]),('world_p_band_m',world_p[k])]:
            for j,v in enumerate(array):f[label+'_'+str(j+1)]=None if not np.isfinite(v) else float(v)
        flat.append(f)
    write_csv(out/'timeline.csv',flat)
    # Raw gyro statistics use the calibrated mount and bias; acceleration stays
    # raw specific force with gravity, never treated as displacement truth.
    b=json.loads((session/'request.json').read_text())['calibration'];imu_stats={}
    imu_plot={}
    for name,key,C in [('base_imu','B',np.array(b['C_B_IB'])),('platform_imu','P',np.array(b['C_P_IP']))]:
        data=raw[name];imu_ns=np.array([r['monotonic_ns'] for r in data],np.int64);it=(imu_ns-epoch)*1e-9
        gyro=np.array([[r['raw']['angular_velocity'][a] for a in 'xyz'] for r in data]);accel=np.array([[r['raw']['linear_acceleration'][a] for a in 'xyz'] for r in data]);gyro=(gyro-np.array(b['biases']['gyro_bias_'+key]))@C.T
        imu_plot[name]=(it,gyro,accel);d={}
        for lo,hi in [(0,8),(8,9),(9,14),(14,33)]:
            m=(it>=lo)&(it<hi);d[f'{lo}_{hi}s']=dict(gyro_rms_rad_s=rms(gyro[m]),raw_specific_force_p2p_m_s2=np.ptp(accel[m],axis=0))
        imu_stats[name]=d
    summary['imu_statistics']=imu_stats
    save(out/'summary.json',summary)
    np.savez_compressed(out/'aligned.npz',stamp_ns=ns,time_s=t,mode=mode,actual_pose=actual,target_pose=target,actual_steps=q,target_steps=qt,requested_q=req,
        base_rotation_rad=base_angle,platform_quat_rotation_rad=platform_angle,world_fk_rotation_rad=world_fk_angle,base_increment_p_m=bp,world_position_band_m=world_p)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    def boundaries(axes):
        for a in np.asarray(axes).ravel():
            a.axvline(t[switch],color='k',linestyle='--',alpha=.5);a.axvline(t[end],color='r',linestyle='--',alpha=.5);a.grid(alpha=.2);a.set_xlabel('s since first stabilize feedback')
    fig,axes=plt.subplots(3,2,figsize=(13,9),sharex=True)
    for i in range(3):
        axes[i,0].plot(t,target[:,i]*1000,label='governed reference');axes[i,0].plot(t,actual[:,i]*1000,label='FK feedback');axes[i,0].set_ylabel('XYZ'[i]+' relative mm')
        axes[i,1].plot(t,np.rad2deg(target[:,i+3]),label='governed reference');axes[i,1].plot(t,np.rad2deg(actual[:,i+3]),label='FK feedback');axes[i,1].set_ylabel(['Roll','Pitch','Yaw'][i]+' relative deg')
    boundaries(axes);axes[0,0].legend();fig.suptitle('Real run 02: reference tracking; black=XYZ enable, red=outer control ends');fig.tight_layout();fig.savefig(out/'tracking.png',dpi=140);plt.close(fig)
    fig,axes=plt.subplots(3,1,figsize=(12,8),sharex=True)
    for i,a in enumerate(axes):
        for values,label in [(base_angle,'Base IMU rotation'),(platform_angle,'Platform IMU rotation'),(world_fk_angle,'Base IMU + relative FK')]:a.plot(t,np.rad2deg(values[:,i]),label=label,linewidth=.8)
        a.set_ylabel(['world x','world y','world z'][i]+' rotvec deg')
    boundaries(axes);axes[0].legend(fontsize=8);fig.suptitle('Orientation response in initial Base world; no external attitude truth');fig.tight_layout();fig.savefig(out/'orientation_response.png',dpi=140);plt.close(fig)
    fig,axes=plt.subplots(3,1,figsize=(12,8),sharex=True);raw_angles=Rotation.from_matrix(raw_R).as_euler('xyz')
    for i,a in enumerate(axes):
        a.plot(t,np.rad2deg(raw_angles[:,i]),label='legacy attitude requested BEFORE shaping',linewidth=.9)
        a.plot(t,np.rad2deg(target[:,i+3]),label='governed reference sent to native PID',linewidth=.9)
        a.plot(t,np.rad2deg(actual[:,i+3]),label='actual FK',linewidth=.7);a.set_ylabel(['Roll','Pitch','Yaw'][i]+' relative deg')
    boundaries(axes);axes[0].legend(fontsize=8);fig.suptitle('Independent joint shaping changes task-space attitude during XYZ compensation');fig.tight_layout();fig.savefig(out/'attitude_reference_deformation.png',dpi=140);plt.close(fig)
    fig,axes=plt.subplots(3,2,figsize=(13,8),sharex=True)
    for i,a in enumerate(axes.ravel()):
        a.plot(t,(req[:,i]-governed[:,i])/25e-6,label='raw IK minus governed steps');a.plot(t,qt[:,i]-q[:,i],label='governed minus feedback steps');a.set_ylabel('ID'+str(i+1))
    boundaries(axes);axes[0,0].legend(fontsize=8);fig.suptitle('Reference shaping and actuator tracking are separate errors');fig.tight_layout();fig.savefig(out/'error_chain.png',dpi=140);plt.close(fig)
    fig,axes=plt.subplots(3,2,figsize=(13,8),sharex=True)
    for i in range(3):
        axes[i,0].plot(t,bp[:,i]*1000,label='Base incremental band estimate');axes[i,0].plot(t,(world_p[:,i]-world_target[i])*1000,label='inferred world position error');axes[i,0].set_ylabel('XYZ'[i]+' mm (not truth)')
        axes[i,1].plot(t,curr[:,i],label='ID'+str(i+1));axes[i,1].plot(t,curr[:,i+3],label='ID'+str(i+4));axes[i,1].set_ylabel('mA');axes[i,1].legend(fontsize=8)
    boundaries(axes);axes[0,0].legend(fontsize=8);fig.suptitle('Finite-band translation and actual motor current; world position is model-dependent');fig.tight_layout();fig.savefig(out/'translation_current.png',dpi=140);plt.close(fig)
    fig,axes=plt.subplots(3,2,figsize=(13,8),sharex=True)
    for i in range(3):
        for name,(it,g,a) in imu_plot.items():
            axes[i,0].plot(it,g[:,i],label=name,linewidth=.6);axes[i,1].plot(it,a[:,i],label=name,linewidth=.6)
        axes[i,0].set_ylabel('gyro '+str(i)+' rad/s');axes[i,1].set_ylabel('raw accel '+str(i)+' m/s2')
    boundaries(axes);axes[0,0].legend();fig.suptitle('Mount-mapped B/P body gyro; raw acceleration contains gravity');fig.tight_layout();fig.savefig(out/'imu_raw_response.png',dpi=140);plt.close(fig)
    fig,axes=plt.subplots(2,1,figsize=(12,7),sharex=True);th=(ht-ht[0])*1e-9
    axes[0].plot(th,qt[end:]-q[end:]);axes[0].axhline(2,color='k',linestyle='--');axes[0].axhline(-2,color='k',linestyle='--');axes[0].set_ylabel('joint error steps')
    for data,label in [(pos.all(axis=1),'position pass'),(z,'height pass'),(vel,'velocity pass'),(good,'all pass')]:axes[1].step(th,data.astype(float),where='post',label=label)
    axes[1].legend(fontsize=8);axes[1].set_ylabel('criterion boolean');axes[1].set_xlabel('s since final_hold starts');fig.suptitle('Hold timeout: last continuous all-pass interval is shorter than 4s');fig.tight_layout();fig.savefig(out/'final_hold.png',dpi=140);plt.close(fig)
    return summary

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--session',type=Path,required=True);p.add_argument('--out',type=Path,required=True)
    p.add_argument('--previous',type=Path,default=ROOT/'results/dual_imu_6pus_state_estimation/Stage_D_real_20261128_01');a=p.parse_args();analyze(a.session,a.out,a.previous)
