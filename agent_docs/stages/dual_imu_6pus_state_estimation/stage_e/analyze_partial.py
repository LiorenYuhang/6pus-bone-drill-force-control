"""Offline analysis of the aborted Stage E run, without inventing a runout."""
import csv
from reference import *
from analyze_run_v2 import read,rms,rate,stats,log_batch,perf_summary,Slerp

def write_csv(path,rows):
    with path.open('x',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for r in rows for k in r)));w.writeheader();w.writerows(rows)

def intervals(ns):
    d=np.diff(np.asarray(ns,np.int64))*1e-6
    return dict(stats(d),over_20ms=int(sum(d>20)),over_40ms=int(sum(d>40)),over_100ms=int(sum(d>100)))

def analyze(session,out):
    out.mkdir(parents=True,exist_ok=False);control=session/'control';report=json.loads((session/'experiment_report.json').read_text())
    rows=read(control/'tracking.jsonl');states=read(session/'estimator/estimator_state.jsonl');parent=read(control/'parent_cycles.jsonl');child=read(control/'child_perf_cycles.jsonl')
    rawdir=next((session/'raw').glob('*/metadata.json')).parent
    raw={n:read(rawdir/(n+'.jsonl')) for n in ['base_imu','platform_imu','joint_feedback']}
    epoch=next(r['ns'] for r in rows if r['phase']=='stabilize');ns=np.array([r['ns'] for r in rows],np.int64);t=(ns-epoch)*1e-9
    actual=np.array([r['actual_pose_m_rad'] for r in rows]);target=np.array([r['target_pose_m_rad'] for r in rows])
    q=np.array([r['actual_positions_steps'] for r in rows]);qt=np.array([r['target_positions_steps'] for r in rows]);curr=np.array([r['currents_ma'] for r in rows])
    mode=np.array([r['attitude'].get('stage_e_mode',r['phase']) for r in rows]);active=mode=='six_dof'
    raw_R=np.array([Rotation.from_euler('xyz',r['attitude'].get('legacy',{}).get('desired_pose_m_rad',r['target_pose_m_rad'])[3:]).as_matrix() for r in rows])
    target_R=Rotation.from_euler('xyz',target[:,3:]).as_matrix();actual_R=Rotation.from_euler('xyz',actual[:,3:]).as_matrix()
    ref_lag=log_batch(target_R@raw_R.transpose(0,2,1));track_R=log_batch(actual_R@target_R.transpose(0,2,1))
    stamp=np.array([s['state_stamp_ns'] for s in states],np.int64);inside=(ns>=stamp[0])&(ns<=stamp[-1])
    R0=Rotation.from_euler('xyz',report['plan']['initial_pose_m_rad'][3:]).as_matrix();rb=np.full((len(rows),3,3),np.nan);rp=rb.copy()
    rb[inside]=Slerp((stamp-epoch)*1e-9,Rotation.from_matrix([s['base']['R_WB'] for s in states]))(t[inside]).as_matrix()
    rp[inside]=Slerp((stamp-epoch)*1e-9,Rotation.from_matrix([s['platform_rotation_increment'] for s in states]))(t[inside]).as_matrix()
    ba=np.full((len(rows),3),np.nan);pa=ba.copy();wa=ba.copy();ba[inside]=log_batch(rb[inside]);pa[inside]=log_batch(R0@rp[inside]@R0.T);wa[inside]=log_batch(rb[inside]@actual_R[inside]@R0.T)
    windows={}
    for name in ['legacy_attitude','six_dof','runout','final_hold']:
        m=mode==name;k=np.flatnonzero(m)
        if len(k):windows[name]=dict(frames=len(k),duration_s=t[k[-1]]-t[k[0]],position_tracking_rms_mm=rms(actual[m,:3]-target[m,:3])*1000,
            rotation_tracking_rms_deg=rms(track_R[m])*180/np.pi,requested_to_accepted_rotation_rms_deg=rms(ref_lag[m])*180/np.pi,
            joint_tracking_rms_steps=rms(qt[m]-q[m]),joint_tracking_max_abs_steps=np.max(abs(qt[m]-q[m]),axis=0),current_max_ma=np.max(abs(curr[m]),axis=0),
            fault_code_frames=sum(any(rows[i]['fault_codes']) for i in k),base_rotation_rms_deg=rms(ba[m&inside])*180/np.pi,
            platform_quaternion_rms_deg=rms(pa[m&inside])*180/np.pi,world_orientation_fk_rms_deg=rms(wa[m&inside])*180/np.pi)
    unique=list({r['command_seq']:r for r in rows if r['phase']=='stabilize'}.values());pub=np.array([r['reference_timestamp_ns'] for r in unique],np.int64)
    pubq=.05+(np.array([r['target_positions_steps'] for r in unique])-1000)*25e-6;dt=np.diff(pub)*1e-9;pv=np.diff(pubq,axis=0)/dt[:,None];paa=np.diff(pv,axis=0)/dt[1:,None]
    vv=np.array([r['attitude']['reference_velocity_m_s'] for r in unique]);aa=np.array([r['attitude']['reference_acceleration_m_s2'] for r in unique])
    kin=Analytical6PusKinematicsBaseline().kin
    ikerr=[np.max(abs(np.asarray(kin.inverse_kinematics(r['attitude']['coordinated_pose_m_rad']))-(.05+(np.array(r['target_positions_steps'])-1000)*25e-6)))/25e-6 for r in unique]
    terminal=report['terminal_recovery'];fault=report['fault_timestamp_ns'];last=child[-1]
    next_parent=next(r for r in parent if r['reference_publish_ns']>fault);gc=[r for r in read(control/'parent_gc.jsonl') if next_parent['reference_start_ns']<=r['start_ns']<=r['end_ns']<=next_parent['reference_end_ns']]
    summary=dict(session=str(session.resolve()),hardware_write_count_this_analysis=0,
        native={k:report.get(k) for k in ['outcome','error','parent_error','control_cycles','all_mode3_confirmed','all_mode0_exit_confirmed','serial_closed','hardware_write_count','recording','bridge_recording']},
        final_axes=[dict(motor_id=a['motor_id'],mode=a['final_mode'],anchor_confirmed=a['anchor_confirmed'],observation_confirmed=a['observation_confirmed']) for a in terminal['axes']],
        hardware_stop_confirmed=terminal['hardware_stop_confirmed'],windows=windows,
        interpolation='two-sided host-time Slerp for offline plots only; no fitted time shift in RMSE',translation='relative FK and finite-band IMU only; no independent world XYZ truth',
        performance=perf_summary(control),sensor_rates={n:rate([r['monotonic_ns'] for r in rs]) for n,rs in raw.items()},estimator_rate=rate(stamp),
        intervals=dict(parent_publish=intervals([r['reference_publish_ns'] for r in parent]),child_cycle=intervals([r['cycle_start_ns'] for r in child])),
        constraints=dict(planner_v_max_m_s=np.max(abs(vv),axis=0),planner_a_max_m_s2=np.max(abs(aa),axis=0),
            dispatched_sample_v_max_m_s=np.max(abs(pv),axis=0),dispatched_sample_a_max_m_s2=np.max(abs(paa),axis=0),coordinated_pose_IK_vs_dispatched_max_steps=max(ikerr),
            interpretation='planner time and dispatch time differ with variable compute duration; dispatch derivatives are not measured actuator derivatives'),
        runout_reached='runout' in windows,final_hold_reached='final_hold' in windows,
        fault_timeline=dict(fault_ns=fault,last_child_uart_sequence=last['uart_cycle_sequence'],last_used_reference_publish_ns=last['reference_publish_ns'],last_used_imu_ns=last['imu_source_stamp'],
            imu_age_at_fault_ms={k:(fault-v)*1e-6 for k,v in last['imu_source_stamp'].items()},next_reference=next_parent,
            next_reference_compute_ms=(next_parent['reference_end_ns']-next_parent['reference_start_ns'])*1e-6,child_fault_before_next_publish_ms=(next_parent['reference_publish_ns']-fault)*1e-6,
            gc_overlap_ms=sum((r['end_ns']-r['start_ns'])*1e-6 for r in gc),parent_fault=json.loads((control/'parent_fault.json').read_text())))
    olddir=ROOT/'results/dual_imu_6pus_state_estimation/Stage_D_real_20261128_02';old=json.loads((ROOT/'results/dual_imu_6pus_state_estimation/Stage_D_analysis_20261128_02_v2/summary.json').read_text())
    summary['comparison']=dict(stage_d_full_window=old['windows']['six_dof'],stage_e_partial_window=windows['six_dof'],
        original_pid_unchanged=report['pid']==json.loads((olddir/'experiment_report.json').read_text())['pid'],interpretation='different input and much shorter E window; no hardware improvement claim')
    flat=[]
    for k,r in enumerate(rows):
        f=dict(ns=int(ns[k]),elapsed_s=t[k],phase=r['phase'],mode=mode[k],command_seq=r['command_seq'],uart_cycle=r['uart_cycle_sequence'])
        for label,a in [('actual_pose',actual[k]),('reference_pose',target[k]),('actual_steps',q[k]),('target_steps',qt[k]),('current_ma',curr[k]),('attitude_lag_rad',ref_lag[k]),('base_rotvec',ba[k]),('platform_rotvec',pa[k]),('world_fk_rotvec',wa[k])]:
            for i,v in enumerate(a):f[label+'_'+str(i+1)]=None if not np.isfinite(v) else float(v)
        flat.append(f)
    write_csv(out/'timeline.csv',flat)
    perf=[dict(command_seq=r['command_seq'],cycle_start_ns=r['cycle_start_ns'],publish_ns=r['reference_publish_ns'],compute_ms=(r['reference_end_ns']-r['reference_start_ns'])*1e-6,
        cpu_ms=r['thread_cpu_duration_ns']*1e-6,publish_interval_ms=None if r['publish_interval_ns'] is None else r['publish_interval_ns']*1e-6,
        base_imu_age_ms=r['imu_age_ms']['base'],platform_imu_age_ms=r['imu_age_ms']['platform']) for r in parent]
    write_csv(out/'parent_timing.csv',perf);save(out/'summary.json',summary)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    switch=t[np.flatnonzero(active)[0]]
    def finish(fig,axes,name,title):
        for a in np.asarray(axes).ravel():a.axvline(switch,color='k',linestyle='--',alpha=.4);a.grid(alpha=.2);a.set_xlabel('s from stabilize start')
        fig.suptitle(title);fig.tight_layout();fig.savefig(out/name,dpi=140);plt.close(fig)
    fig,axes=plt.subplots(3,2,figsize=(13,8),sharex=True);raw_angles=Rotation.from_matrix(raw_R).as_euler('xyz')
    for i in range(3):
        axes[i,0].plot(t,target[:,i]*1000,label='accepted reference');axes[i,0].plot(t,actual[:,i]*1000,label='actual FK');axes[i,0].set_ylabel('XYZ'[i]+' mm')
        axes[i,1].plot(t,np.rad2deg(raw_angles[:,i]),label='legacy request');axes[i,1].plot(t,np.rad2deg(target[:,i+3]),label='accepted reference');axes[i,1].plot(t,np.rad2deg(actual[:,i+3]),label='actual FK');axes[i,1].set_ylabel(['Roll','Pitch','Yaw'][i]+' deg')
    axes[0,0].legend(fontsize=8);axes[0,1].legend(fontsize=8);finish(fig,axes,'tracking.png','Stage E actual PARTIAL run: aborted before runout')
    fig,axes=plt.subplots(3,2,figsize=(13,8),sharex=True)
    for i in range(3):
        axes[i,0].plot(t,np.rad2deg(ba[:,i]),label='Base IMU');axes[i,0].plot(t,np.rad2deg(pa[:,i]),label='Platform IMU');axes[i,0].plot(t,np.rad2deg(wa[:,i]),label='Base IMU + FK');axes[i,0].set_ylabel('rotvec '+str(i)+' deg')
        for j in [i,i+3]:axes[i,1].plot(t,curr[:,j],label='ID'+str(j+1))
        axes[i,1].set_ylabel('mA');axes[i,1].legend(fontsize=8)
    axes[0,0].legend(fontsize=8);finish(fig,axes,'orientation_current.png','Real sensors; this short partial trial cannot establish six-axis attenuation')
    fig,axes=plt.subplots(3,1,figsize=(12,8));pt=(np.array([r['publish_ns'] for r in perf])-epoch)*1e-9
    axes[0].plot(pt,[r['compute_ms'] for r in perf],label='Parent reference compute');axes[0].axhline(20,color='k',linestyle='--');axes[0].set_ylabel('ms');axes[0].legend()
    ct=(np.array([r['cycle_start_ns'] for r in child])-epoch)*1e-9
    for key in ['base','platform']:axes[1].plot(ct,[r['imu_age_ms'][key] for r in child],label=key)
    ft=(fault-epoch)*1e-9
    axes[1].scatter([ft,ft],[summary['fault_timeline']['imu_age_at_fault_ms'][k] for k in ['base','platform']],color='r',marker='x',label='fault check (not a completed cycle)')
    for ax in axes:ax.axvline(ft,color='r',linestyle=':',alpha=.6)
    axes[1].axhline(100,color='r',linestyle='--');axes[1].set_ylabel('Child source age ms');axes[1].legend()
    for name,rs in raw.items():
        s=np.array([r['monotonic_ns'] for r in rs],np.int64);axes[2].plot((s[1:]-epoch)*1e-9,np.diff(s)*1e-6,label=name,linewidth=.7)
    axes[2].set_ylabel('input arrival gap ms');axes[2].legend(fontsize=8);finish(fig,axes,'timing_fault.png','Raw IMUs continue while an old control reference reaches the 100 ms boundary')
    fig,axes=plt.subplots(1,2,figsize=(11,4));x=np.arange(3)
    for ax,key,labels in zip(axes,['position_tracking_rms_mm','rotation_tracking_rms_deg'],[['X','Y','Z'],['Rx','Ry','Rz']]):
        ax.bar(x-.18,old['windows']['six_dof'][key],.36,label='D02 25s');ax.bar(x+.18,windows['six_dof'][key],.36,label='E partial 4.42s')
        ax.set_xticks(x,labels);ax.set_ylabel('mm' if key.startswith('position') else 'deg');ax.grid(axis='y',alpha=.2)
    axes[0].legend(fontsize=8);fig.suptitle('Unequal inputs/windows: smaller partial-run RMS is NOT proof of improvement');fig.tight_layout();fig.savefig(out/'real_comparison.png',dpi=140);plt.close(fig)
    replay=ROOT/'results/dual_imu_6pus_state_estimation/Stage_E_replay_20261128_06'
    stop=json.loads((replay/'runout.json').read_text());oldrows=read(olddir/'control/tracking.jsonl');end=next(i for i,r in enumerate(oldrows) if r['phase']=='final_hold')
    fig,axes=plt.subplots(2,1,figsize=(10,6));tt=np.array([r['t'] for r in stop])
    axes[0].plot(tt,np.array([r['qd'] for r in stop])*1000);axes[0].set_ylabel('replayed E reference mm/s')
    oldv=np.array(oldrows[end-1]['attitude']['reference_velocity_m_s'])*1000
    axes[1].plot([-.02,0,.02],np.array([oldv,oldv,np.zeros(6)]));axes[1].set_ylabel('D02 reference freeze mm/s')
    for ax in axes:ax.grid(alpha=.2);ax.set_xlabel('s relative to stop start')
    fig.suptitle('E stop is SOFTWARE replay only; real E never reached runout');fig.tight_layout();fig.savefig(out/'runout_software_vs_old_freeze.png',dpi=140);plt.close(fig)
    return summary
