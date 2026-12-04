"""Analyze actual Stage D records. No absolute XYZ truth is fabricated."""
import argparse,collections,json
from live_core import *
from scipy.spatial.transform import Slerp

def read(path):
    return [json.loads(l) for l in path.open() if l.strip()] if path.exists() else []
def stats(x):
    a=np.asarray(x,float)
    if not len(a):return None
    return dict(mean=float(a.mean()),p50=float(np.percentile(a,50)),p95=float(np.percentile(a,95)),p99=float(np.percentile(a,99)),maximum=float(a.max()),
        over20=int(sum(a>20)),over40=int(sum(a>40)),over100=int(sum(a>100)))
def rate(stamps):
    a=np.asarray(stamps,np.int64)
    return dict(samples=len(a),hz=None if len(a)<2 else float((len(a)-1)*1e9/(a[-1]-a[0])),interval_ms=stats(np.diff(a)*1e-6))
def rms_list(x):return np.sqrt(np.mean(np.asarray(x)**2,axis=0)).tolist()
def align_vectors(stamps,values,target):
    return np.column_stack([np.interp(target,stamps,np.array(values)[:,i]) for i in range(3)])
def lag(reference,actual,dt=.02):
    if np.std(reference)<1e-9 or np.std(actual)<1e-9:return None
    candidates=[]
    for k in range(-25,26):
        a=reference[:len(reference)-k] if k>0 else reference[-k:];b=actual[k:] if k>0 else actual[:len(actual)+k]
        if len(a)<10 or np.std(a)<1e-9 or np.std(b)<1e-9:continue
        candidates.append((float(np.corrcoef(a,b)[0,1]),k*dt*1000))
    if not candidates:return None
    c,t=max(candidates);return dict(lag_ms=t,correlation=c,interpretation='positive: actual trails reference; diagnostic only, RMSE never shifted')

def analyze(session,out):
    out.mkdir(parents=True,exist_ok=False);report=json.loads((session/'experiment_report.json').read_text()) if (session/'experiment_report.json').exists() else {}
    rows=read(session/'control/tracking.jsonl');states=read(session/'estimator/estimator_state.jsonl');summary=dict(native=report,
        evidence='REAL_HARDWARE_LOGS; inferred world XYZ uses finite-band IMU base estimate, no independent XYZ truth',
        estimator=dict(outputs=len(states),compute_ms=stats([s['compute_duration_ns']/1e6 for s in states]),quality=dict(collections.Counter(s['quality'] for s in states))))
    rawdirs=list((session/'raw').glob('*/metadata.json'))
    if rawdirs:
        rawdir=rawdirs[0].parent;summary['sensor_rates']={}
        for name in ['base_imu','platform_imu','joint_feedback']:
            data=read(rawdir/(name+'.jsonl'));summary['sensor_rates'][name]=rate([r['monotonic_ns'] for r in data])
        summary['collector']=json.loads((rawdir/'summary.json').read_text()) if (rawdir/'summary.json').exists() else None
    serial=read(session/'control/serial_bytes.jsonl');summary['uart_raw_record_count']=dict(collections.Counter(r['direction'] for r in serial))
    summary['actual_write_count']=report.get('hardware_write_count');summary['modes']={}
    for name in ['parent','child']:
        perf=read(session/'control'/(name+'_perf_cycles.jsonl'))
        if not perf:continue
        stamps=[r['cycle_start_ns'] for r in perf]
        summary[name+'_performance']=dict(rate=rate(stamps),work_ms=stats([(r.get('work_end_ns',r['cycle_end_ns'])-r['cycle_start_ns'])/1e6 for r in perf]))
    if not rows or not states:
        summary['analysis_status']='no complete control/estimator records; do not infer a closed-loop experiment'
        save(out/'summary.json',summary);return summary
    plan=report['plan'];pose0=np.array(plan['initial_pose_m_rad']);R0=Rotation.from_euler('xyz',pose0[3:]).as_matrix()
    stamps=np.array([r['state_stamp_ns'] for r in states],np.int64);origin=int(stamps[0]);tt=(stamps-origin)*1e-9
    rotations=Rotation.from_matrix([r['base']['R_WB'] for r in states]);interp_R=Slerp(tt,rotations)
    useful=[r for r in rows if r.get('actual_pose_m_rad') is not None and stamps[0]<=r['ns']<=stamps[-1]]
    if not useful:
        summary['analysis_status']='no overlapping complete FK and state records';save(out/'summary.json',summary);return summary
    ns=np.array([r['ns'] for r in useful],np.int64);t=(ns-origin)*1e-9
    actual=np.array([r['actual_pose_m_rad'] for r in useful]);target=np.array([r['target_pose_m_rad'] for r in useful]);Rb=interp_R(t).as_matrix()
    pb=align_vectors(stamps,[r['base']['p_WB'] for r in states],ns)
    world_p=pb+np.einsum('nij,nj->ni',Rb,actual[:,:3]);world_R=Rb@Rotation.from_euler('xyz',actual[:,3:]).as_matrix()
    world_error=log_batch(world_R@R0.T);base_rot=log_batch(Rb)
    # Platform manufacturer fused quaternion increment is an IMU response check,
    # separate from FK rotation, but still not an independent external sensor.
    valid_p=[s for s in states if s.get('platform_rotation_increment') is not None]
    pt=np.array([r['state_stamp_ns'] for r in valid_p],np.int64)
    pR=Slerp((pt-origin)*1e-9,Rotation.from_matrix([r['platform_rotation_increment'] for r in valid_p]))(t).as_matrix()
    platform_error=log_batch(R0@pR@R0.T)
    mode=np.array([r.get('attitude',{}).get('stage_d_mode','unknown') for r in useful]);q=np.array([r['actual_positions_steps'] for r in useful]);qt=np.array([r['target_positions_steps'] for r in useful])
    for label in ['legacy_attitude','six_dof']:
        m=mode==label
        if not m.any():summary['modes'][label]=dict(samples=0,executed=False);continue
        g=np.linspace(t[m][0],t[m][-1],max(2,int((t[m][-1]-t[m][0])/.02)))
        cmd=np.column_stack([np.interp(g,t[m],target[m,i]) for i in range(6)]);act=np.column_stack([np.interp(g,t[m],actual[m,i]) for i in range(6)])
        summary['modes'][label]=dict(executed=True,samples=int(sum(m)),duration_s=float(t[m][-1]-t[m][0]),
            base_finite_band_position_peak_to_peak_mm=np.ptp(pb[m],axis=0)*1000,base_rotation_peak_to_peak_deg=np.ptp(base_rot[m],axis=0)*180/np.pi,
            platform_quaternion_rotation_rms_deg=np.array(rms_list(platform_error[m]))*180/np.pi,
            world_fk_rotation_rms_deg=np.array(rms_list(world_error[m]))*180/np.pi,
            relative_fk_position_peak_to_peak_mm=np.ptp(actual[m,:3],axis=0)*1000,
            finite_band_world_position_error_rms_mm=np.array(rms_list(world_p[m]-pose0[:3]))*1000,
            raw_time_relative_tracking_rmse_mm=np.array(rms_list(actual[m,:3]-target[m,:3]))*1000,
            joint_tracking_rmse_steps=rms_list(q[m]-qt[m]),reference_to_fk_lag=[lag(cmd[:,i],act[:,i]) for i in range(6)],
            reference_saturation_count=sum(bool(r.get('attitude',{}).get('reference_saturated',False)) for r,keep in zip(useful,m) if keep),
            current_max_ma=max(max(map(abs,r['currents_ma'])) for r,keep in zip(useful,m) if keep),
            fault_frames=sum(any(r['fault_codes']) for r,keep in zip(useful,m) if keep),
            comparison_limit='different operator inputs in two real segments; not a matched causal effectiveness benchmark; XYZ world estimate is not truth')
    summary['scan_span_ms']=stats([(max(r['feedback_rx_ns'])-min(r['feedback_rx_ns']))/1e6 for r in useful])
    np.savez_compressed(out/'aligned.npz',stamp_ns=ns,mode=mode,actual_pose=actual,target_pose=target,
        base_position_band_m=pb,base_rotation_vector=base_rot,world_position_estimated=world_p,world_rotation_error=world_error,
        platform_quaternion_error=platform_error,actual_steps=q,target_steps=qt)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    def graph(name,left,right,left_labels,right_labels,legend):
        fig,axes=plt.subplots(3,2,figsize=(13,8),sharex=True)
        for i in range(3):
            for y,label in zip(left,legend):axes[i,0].plot(t,y[:,i],label=label,linewidth=.8)
            for y,label in zip(right,legend):axes[i,1].plot(t,y[:,i],label=label,linewidth=.8)
            axes[i,0].set_ylabel(left_labels[i]);axes[i,1].set_ylabel(right_labels[i])
        for ax in axes.ravel():
            for a in np.where(mode[1:]!=mode[:-1])[0]:ax.axvline(t[a],color='grey',linestyle='--')
            ax.grid(alpha=.2)
        axes[0,0].legend(fontsize=8);axes[0,1].legend(fontsize=8);axes[2,0].set_xlabel('host monotonic relative s');axes[2,1].set_xlabel('host monotonic relative s')
        fig.suptitle(name+'; real logs, inferred world XYZ is NOT external truth');fig.tight_layout();fig.savefig(out/(name+'.png'),dpi=140);plt.close(fig)
    graph('six_dof_response',[pb*1000,(world_p-pose0[:3])*1000],[base_rot*180/np.pi,platform_error*180/np.pi],
        ['X finite-band mm','Y finite-band mm','Z finite-band mm'],['rotation x deg','rotation y deg','rotation z deg'],['Base disturbance','Platform response'])
    graph('reference_and_fk',[target[:,:3]*1000,actual[:,:3]*1000],[target[:,3:]*180/np.pi,actual[:,3:]*180/np.pi],
        ['X relative mm','Y relative mm','Z relative mm'],['Roll deg','Pitch deg','Yaw deg'],['Native reference','Measured FK'])
    fig,axes=plt.subplots(3,2,figsize=(13,8),sharex=True)
    for i,ax in enumerate(axes.ravel()):ax.plot(t,qt[:,i],label='target');ax.plot(t,q[:,i],label='actual');ax.set_ylabel('ID'+str(i+1)+' steps')
    axes[0,0].legend();fig.tight_layout();fig.savefig(out/'six_axes.png',dpi=140);plt.close(fig)
    summary['analysis_status']='complete for recorded intervals; no independent absolute XYZ accuracy claim'
    save(out/'summary.json',summary);return summary

def log_batch(R):return Rotation.from_matrix(R).as_rotvec()

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--session',type=Path,required=True);p.add_argument('--out',type=Path,required=True);a=p.parse_args();analyze(a.session,a.out)
