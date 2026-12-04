"""Offline E1 analysis for completed or partial runs. No hardware imports."""
from adapter import *
import argparse,csv
from analyze_run_v2 import read,rate,stats,log_batch,Slerp,perf_summary
from pus6_force_control.reference_diagnostics import compact_reference_diagnostics

def write_csv(path,rows):
    with path.open('x',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for r in rows for k in r)));w.writeheader();w.writerows(rows)

def analyze(session,out):
    out.mkdir(parents=True,exist_ok=False);c=session/'control';report=json.loads((session/'experiment_report.json').read_text())
    rows=read(c/'tracking.jsonl');original_count=len(rows);details={r['command_seq']:r for r in read(c/'parent_reference_details.jsonl')} if (c/'parent_reference_details.jsonl').exists() else {}
    rows=[dict(r,attitude=details[r['command_seq']]['attitude']) if r['command_seq'] in details else r for r in rows]
    recovered=0;kin=Analytical6PusKinematicsBaseline().kin;fault=None
    if (c/'fault_snapshot.json').exists():
        fault=json.loads((c/'fault_snapshot.json').read_text());last=fault.get('last_complete_frame')
        if last and last['uart_cycle_sequence'] not in {r['uart_cycle_sequence'] for r in rows}:
            f=kin.forward_kinematics_with_metrics(.05+(np.array(last['actual_positions_steps'])-1000)*25e-6,initial_guess=rows[-1]['actual_pose_m_rad'])
            if f.converged:
                rows.append(dict(last,actual_pose_m_rad=f.pose,recovered_from_fault_snapshot=True));recovered=1
    rows.sort(key=lambda r:r['uart_cycle_sequence']);states=read(session/'estimator/estimator_state.jsonl')
    rawdir=next((session/'raw').glob('*/metadata.json')).parent;raw={k:read(rawdir/(k+'.jsonl')) for k in ['base_imu','platform_imu','joint_feedback']}
    epoch=next(r['ns'] for r in rows if r['phase']=='stabilize');ns=np.array([r['ns'] for r in rows],np.int64);t=(ns-epoch)*1e-9
    actual=np.array([r['actual_pose_m_rad'] for r in rows]);target=np.array([r['target_pose_m_rad'] for r in rows]);q=np.array([r['actual_positions_steps'] for r in rows]);qt=np.array([r['target_positions_steps'] for r in rows]);current=np.array([r['currents_ma'] for r in rows])
    mode=np.array([r['attitude'].get('stage_e_mode',r['phase']) for r in rows]);ar=Rotation.from_euler('xyz',actual[:,3:]).as_matrix();rr=Rotation.from_euler('xyz',target[:,3:]).as_matrix();er=log_batch(ar@rr.transpose(0,2,1))
    stamp=np.array([s['state_stamp_ns'] for s in states],np.int64);inside=(ns>=stamp[0])&(ns<=stamp[-1])
    rb=np.full((len(rows),3,3),np.nan);rp=rb.copy();rb[inside]=Slerp((stamp-epoch)*1e-9,Rotation.from_matrix([s['base']['R_WB'] for s in states]))(t[inside]).as_matrix();rp[inside]=Slerp((stamp-epoch)*1e-9,Rotation.from_matrix([s['platform_rotation_increment'] for s in states]))(t[inside]).as_matrix()
    R0=Rotation.from_euler('xyz',report['plan']['initial_pose_m_rad'][3:]).as_matrix();ba=np.full((len(rows),3),np.nan);pa=ba.copy();wa=ba.copy();ba[inside]=log_batch(rb[inside]);pa[inside]=log_batch(R0@rp[inside]@R0.T);wa[inside]=log_batch(rb[inside]@ar[inside]@R0.T)
    world_error=np.full((len(rows),3),np.nan);base_p=world_error.copy()
    for k,r in enumerate(rows):
        a=r['attitude']
        if mode[k]=='six_dof' and 'base' in a:
            b=a['base'];base_p[k]=b['p_WB'];world_error[k]=np.asarray(b['p_WB'])+np.asarray(b['R_WB'])@actual[k,:3]-np.asarray(a['desired_world_p_m'])
    windows={}
    for name in ['legacy_attitude','six_dof','runout','final_hold']:
        m=mode==name;indices=np.flatnonzero(m)
        if len(indices):
            windows[name]=dict(frames=len(indices),duration_s=t[indices[-1]]-t[indices[0]],position_tracking_rms_mm=rms(actual[m,:3]-target[m,:3])*1000,
                rotation_tracking_rms_deg=rms(er[m])*180/np.pi,actual_relative_xyz_p2p_mm=np.ptp(actual[m,:3],axis=0)*1000,
                joint_tracking_max_steps=np.max(abs(qt[m]-q[m]),axis=0),current_max_ma=np.max(abs(current[m]),axis=0),fault_frames=sum(any(rows[i]['fault_codes']) for i in indices),
                base_rotation_rms_deg=rms(ba[m&inside])*180/np.pi,platform_rotation_rms_deg=rms(pa[m&inside])*180/np.pi,world_fk_rotation_rms_deg=rms(wa[m&inside])*180/np.pi)
            if name=='six_dof':windows[name].update(finite_band_world_error_rms_mm=rms(world_error[m])*1000,finite_band_base_p2p_mm=np.ptp(base_p[m],axis=0)*1000)
    perf=perf_summary(c);parent=read(c/'parent_cycles.jsonl');child=read(c/'child_perf_cycles.jsonl')
    perf['child']['latest_imu_age_ms']={n:stats([r['latest_imu_age_ms'][n] for r in child]) for n in ['base','platform']}
    pcpu=stats([r['thread_cpu_duration_ns']*1e-6 for r in parent]);summary=dict(session=str(session.resolve()),hardware_write_count_this_analysis=0,
        native={k:report.get(k) for k in ['outcome','error','parent_error','control_cycles','hardware_write_count','all_mode3_confirmed','all_mode0_exit_confirmed','serial_closed','recording','bridge_recording']},
        windows=windows,performance=perf,parent_thread_cpu_ms=pcpu,
        data=dict(original_tracking_rows=original_count,recovered_snapshot_rows=recovered,remaining_uart_sequence_gaps=sorted(set(range(report['control_cycles']))-{r['uart_cycle_sequence'] for r in rows}),
            raw_rates={k:rate([r['monotonic_ns'] for r in v]) for k,v in raw.items()},raw_collector_summary=json.loads((rawdir/'summary.json').read_text()),full_parent_reference_details=len(details)),
        interpretation='relative FK tracking; finite-band world translation is model-dependent, not independent XYZ truth; unequal disturbance/windows prevent a hardware improvement claim',
        interpolation='two-sided host-time interpolation for offline plots only, no shifted RMSE')
    old=json.loads((ROOT/'results/dual_imu_6pus_state_estimation/Stage_E_real_20261128_01/experiment_report.json').read_text());summary['pid_unchanged']=old['pid']==report['pid']
    summary['final_axes']=[dict(motor_id=x['motor_id'],mode=x['final_mode'],anchor_confirmed=x['anchor_confirmed'],observation_confirmed=x['observation_confirmed']) for x in report.get('terminal_recovery',{}).get('axes',[])]
    if fault:
        fns=fault['fault_timestamp_ns'];summary['fault']=dict(ns=fns,error=fault['error'],last_command=fault.get('reference'),
            parent_fault=json.loads((c/'parent_fault.json').read_text()),parent_error_after_fault_ms=(json.loads((c/'parent_fault.json').read_text())['ns']-fns)*1e-6)
    sequence=np.array([r['uart_cycle_sequence'] for r in rows]);flat=[]
    for k,r in enumerate(rows):
        d=dict(ns=int(ns[k]),stabilize_s=t[k],mode=mode[k],command_seq=r['command_seq'],uart_cycle=int(sequence[k]),recovered_from_fault_snapshot=r.get('recovered_from_fault_snapshot',False))
        for key,a in [('target_pose',target[k]),('actual_pose',actual[k]),('actual_steps',q[k]),('target_steps',qt[k]),('current_ma',current[k]),('base_rotvec',ba[k]),('platform_rotvec',pa[k]),('world_fk_rotvec',wa[k]),('world_band_error',world_error[k])]:
            d.update({key+'_'+str(i+1):None if not np.isfinite(v) else float(v) for i,v in enumerate(a)})
        flat.append(d)
    write_csv(out/'timeline.csv',flat)
    timing=[dict(command_seq=r['command_seq'],cycle_start_ns=r['cycle_start_ns'],publish_ns=r['reference_publish_ns'],compute_ms=(r['reference_end_ns']-r['reference_start_ns'])*1e-6,
        publish_interval_ms=None if r['publish_interval_ns'] is None else r['publish_interval_ns']*1e-6,thread_cpu_ms=r['thread_cpu_duration_ns']*1e-6) for r in parent]
    write_csv(out/'timing.csv',timing);save(out/'summary.json',summary)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    def finish(f,ax,name,title):
        for a in np.asarray(ax).ravel():a.grid(alpha=.2);a.set_xlabel('s from stabilize start');a.axvline(8,color='k',linestyle='--',alpha=.4)
        f.suptitle(title);f.tight_layout();f.savefig(out/name,dpi=140);plt.close(f)
    f,ax=plt.subplots(3,2,figsize=(13,8),sharex=True)
    for i in range(3):
        ax[i,0].plot(t,target[:,i]*1000,label='accepted reference');ax[i,0].plot(t,actual[:,i]*1000,label='actual FK');ax[i,0].set_ylabel('XYZ'[i]+' relative mm')
        ax[i,1].plot(t,np.rad2deg(target[:,i+3]),label='reference');ax[i,1].plot(t,np.rad2deg(actual[:,i+3]),label='actual FK');ax[i,1].set_ylabel(['Roll','Pitch','Yaw'][i]+' deg')
    ax[0,0].legend();ax[0,1].legend();finish(f,ax,'tracking.png','Actual E1 run: '+report['outcome'])
    f,ax=plt.subplots(3,2,figsize=(13,8),sharex=True)
    for i in range(3):
        for a,label in [(ba,'Base IMU'),(pa,'Platform IMU'),(wa,'Base IMU + FK')]:ax[i,0].plot(t,np.rad2deg(a[:,i]),label=label,linewidth=.8)
        ax[i,0].set_ylabel('rotvec '+str(i)+' deg');ax[i,1].plot(t,base_p[:,i]*1000,label='Base finite band');ax[i,1].plot(t,world_error[:,i]*1000,label='inferred world error');ax[i,1].set_ylabel('XYZ'[i]+' mm, model-dependent')
    ax[0,0].legend(fontsize=8);ax[0,1].legend(fontsize=8);finish(f,ax,'imu_fk_response.png','Orientation response and finite-band translation; no external XYZ truth')
    f,ax=plt.subplots(3,1,figsize=(12,8));pt=(np.array([r['publish_ns'] for r in timing])-epoch)*1e-9
    ax[0].plot(pt,[r['compute_ms'] for r in timing],label='reference calculation');ax[0].axhline(20,color='k',linestyle='--');ax[0].set_ylabel('ms');ax[0].legend()
    ct=(np.array([r['cycle_start_ns'] for r in child])-epoch)*1e-9
    for n in ['base','platform']:
        ax[1].plot(ct,[r['imu_age_ms'][n] for r in child],label=n+' reference source');ax[1].plot(ct,[r['latest_imu_age_ms'][n] for r in child],label=n+' latest',alpha=.6)
    ax[1].axhline(100,color='r',linestyle='--');ax[1].set_ylabel('IMU age ms');ax[1].legend(fontsize=8)
    for n,v in raw.items():
        sn=np.array([r['monotonic_ns'] for r in v],np.int64);ax[2].plot((sn[1:]-epoch)*1e-9,np.diff(sn)*1e-6,label=n,linewidth=.7)
    ax[2].set_ylabel('input interval ms');ax[2].legend(fontsize=8);finish(f,ax,'realtime.png','Actual data chain; fault cause: '+str(report.get('error')))
    calibration=json.loads((session/'request.json').read_text())['calibration'];f,ax=plt.subplots(3,2,figsize=(13,8),sharex=True)
    for stream,key in [('base_imu','B'),('platform_imu','P')]:
        data=raw[stream];it=(np.array([r['monotonic_ns'] for r in data],np.int64)-epoch)*1e-9
        C=np.asarray(calibration['C_B_IB' if key=='B' else 'C_P_IP'])
        gyro=np.array([[r['raw']['angular_velocity'][k] for k in 'xyz'] for r in data]);acc=np.array([[r['raw']['linear_acceleration'][k] for k in 'xyz'] for r in data])
        gv=np.array([r['raw']['angular_velocity_covariance'][0]>=0 for r in data]);av=np.array([r['raw']['linear_acceleration_covariance'][0]>=0 for r in data])
        gyro=(gyro-np.asarray(calibration['biases']['gyro_bias_'+key]))@C.T;acc=(acc-np.asarray(calibration['biases']['accel_bias_'+key]))@C.T
        gyro[~gv]=np.nan;acc[~av]=np.nan # retain gaps, never fill previous data
        for i in range(3):
            ax[i,0].plot(it,gyro[:,i],label=stream,linewidth=.7);ax[i,1].plot(it,acc[:,i],label=stream,linewidth=.7)
            ax[i,0].set_ylabel('gyro '+str(i)+' rad/s');ax[i,1].set_ylabel('specific force '+str(i)+' m/s2')
    ax[0,0].legend();finish(f,ax,'imu_raw_response.png','Fixed mount/bias mapped IMUs in respective B/P frames; specific force still contains gravity')
    return summary

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--session',type=Path,required=True);p.add_argument('--out',type=Path,required=True);a=p.parse_args();s=analyze(a.session,a.out)
    print(json.dumps(serializable({k:s[k] for k in ['native','windows','data']}),indent=2))
