"""Reconstruct the observed Stage D chain without hardware access or time shifts."""
import argparse,csv,json,collections
from live_core import *
from control import desired_relative,TaskPD

def read(p):return [json.loads(l) for l in p.open() if l.strip()]
def write_lines(p,rows):
    with p.open('x') as f:
        for row in rows:f.write(json.dumps(serializable(row),allow_nan=False)+'\n')
def reconstruct(row):
    d=row['attitude'];pose0=None
    base=d.get('base')
    if base is None:return {}
    from control import BaseReference
    base=BaseReference(base['stamp_ns'],np.array(base['R_WB']),np.array(base['p_WB']),np.array(base['v_WB']),np.array(base['omega_B']),'band_limited')
    p,R,v,w=desired_relative(np.array(d['desired_world_p_m']),np.array(d['desired_world_R']),base)
    ep=.25*(p-np.array(d['relative_p_m']));ev=.025*(v-np.array(d['relative_v_m_s']))
    eR=.25*log(R@np.array(d['relative_R']).T);ew=.025*(w-np.array(d['relative_omega_B_rad_s']))
    return dict(p_ff=p,p_P=ep,p_D=ev,R_ff=R,theta_P=eR,theta_D=ew,p_requested=p+ep+ev,R_requested=exp(eR+ew)@R)

def switch_decomposition(prior,row,kin):
    z=reconstruct(row);old=np.array(prior['attitude']['legacy']['desired_pose_m_rad'])
    new=np.r_[z['p_requested'],Rotation.from_matrix(z['R_requested']).as_euler('xyz')]
    ik=lambda p:np.asarray(kin.inverse_kinematics(p))
    return dict(old_requested_pose=old,new_requested_pose=new,delta_position_mm=(new[:3]-old[:3])*1000,
        delta_rpy_deg=np.rad2deg(new[3:]-old[3:]),
        position_change_only_ik_steps=(ik(np.r_[new[:3],old[3:]])-ik(old))/25e-6,
        rotation_change_only_ik_steps=(ik(np.r_[old[:3],new[3:]])-ik(old))/25e-6,
        task_pd_components=z,hardware_write_count=0,
        interpretation='exact first-switch request reconstruction; mixed position/rotation IK effects are nonlinear and need not add')

def run(session,out):
    out.mkdir(parents=True,exist_ok=False);rows=read(session/'control/tracking.jsonl');states=read(session/'estimator/estimator_state.jsonl')
    switch=next(i for i,r in enumerate(rows) if r['attitude'].get('stage_d_mode')=='six_dof');s=rows[switch];t0=s['ns'];start=next(r['ns'] for r in rows if r['phase']=='stabilize')
    selected=rows[max(0,switch-100):switch+200];write_lines(out/'cycles_100_before_200_after.jsonl',selected)
    rawdir=next((session/'raw').glob('*/metadata.json')).parent
    for stream in ['base_imu','platform_imu','joint_feedback']:
        write_lines(out/(stream+'_switch_window.jsonl'),[r for r in read(rawdir/(stream+'.jsonl')) if selected[0]['ns']-50_000_000<=r['monotonic_ns']<=selected[-1]['ns']+50_000_000])
    imu_first={}
    for stream in ['base_imu','platform_imu']:
        for r in read(rawdir/(stream+'.jsonl')):
            gyro=np.array([r['raw']['angular_velocity'][k] for k in 'xyz'])
            if r['monotonic_ns']>=start and np.linalg.norm(gyro)>.02:
                imu_first[stream]=dict(monotonic_ns=r['monotonic_ns'],sequence=r['sequence'],raw_gyro_rad_s=gyro,
                    elapsed_stabilize_s=(r['monotonic_ns']-start)*1e-9,diagnostic_threshold_rad_s=.02)
                break
    write_lines(out/'estimator_switch_window.jsonl',[r for r in states if selected[0]['ns']-50_000_000<=r['state_stamp_ns']<=selected[-1]['ns']+50_000_000])
    kin=Analytical6PusKinematicsBaseline().kin;flat=[];firsts={};initial=np.array(rows[0]['actual_positions_steps']);max_reconstruction=0.
    for index,r in enumerate(rows):
        d=r['attitude'];target=np.array(r['target_positions_steps']);actual=np.array(r['actual_positions_steps'])
        requested=(np.array(d['requested_q_m'])-.05)/25e-6+1000 if 'requested_q_m' in d else target
        row=dict(index=index,ns=r['ns'],relative_switch_s=(r['ns']-t0)*1e-9,elapsed_stabilize_s=(r['ns']-start)*1e-9,
            command_seq=r['command_seq'],uart_cycle_sequence=r['uart_cycle_sequence'],mode=d.get('stage_d_mode'),
            parent_publish_ns=r['reference_timestamp_ns'],pid_start_ns=r['target_timestamp_ns'],state_stamp_ns=d.get('state_stamp_ns'),
            governor_error_max_steps=float(max(abs(target-requested))),position_error_max_steps=float(max(abs(target-actual))),current_max_ma=max(map(abs,r['currents_ma'])))
        arrays=dict(target_steps=target,actual_steps=actual,requested_steps=requested,current_ma=r['currents_ma'],
            pid_error_m=r['pid']['joint_error_m'],pid_P_N=r['pid']['joint_p_n'],pid_I_N=r['pid']['joint_i_n'],pid_D_N=r['pid']['joint_d_n'],
            target_pose=r['target_pose_m_rad'],actual_pose=r['actual_pose_m_rad'])
        if 'base' in d:
            b=d['base'];arrays.update(base_position_m=b['p_WB'],base_velocity_m_s=b['v_WB'],base_rotation_vector=log(np.array(b['R_WB'])),base_omega=b['omega_B'],
                observer_position_m=d['relative_p_m'],observer_velocity_m_s=d['relative_v_m_s'],observer_rotation_vector=log(np.array(d['relative_R'])),reference_velocity_m_s=d['reference_velocity_m_s'])
        if d.get('stage_d_mode')=='six_dof':
            z=reconstruct(r);recon=np.array(kin.inverse_kinematics(np.r_[z['p_requested'],Rotation.from_matrix(z['R_requested']).as_euler('xyz')]))
            max_reconstruction=max(max_reconstruction,float(max(abs(recon-np.array(d['requested_q_m'])))))
            arrays.update({k:v for k,v in z.items() if np.asarray(v).shape==(3,)})
        for name,value in arrays.items():
            for axis,v in enumerate(value):row[name+'_'+str(axis)]=float(v)
        for threshold in [1.,2.,5.,10.,20.,40.]:
            for key,value in [('governor_error',row['governor_error_max_steps']),('target_from_start',max(abs(target-initial))),('actual_from_start',max(abs(actual-initial)))]:
                if value>threshold:firsts.setdefault(key+'_gt_'+str(threshold),dict(index=index,ns=r['ns'],command_seq=r['command_seq'],uart_cycle_sequence=r['uart_cycle_sequence'],t_stabilize_s=(r['ns']-start)*1e-9,t_switch_s=(r['ns']-t0)*1e-9,value=float(value)))
        if row['current_max_ma']>0:firsts.setdefault('current_nonzero',dict(index=index,ns=r['ns'],command_seq=r['command_seq'],uart_cycle_sequence=r['uart_cycle_sequence'],t_stabilize_s=row['elapsed_stabilize_s'],value=row['current_max_ma']))
        flat.append(row)
    with (out/'timeline_all.csv').open('x') as f:
        names=list(dict.fromkeys(k for r in flat for k in r));w=csv.DictWriter(f,fieldnames=names);w.writeheader();w.writerows(flat)
    with (out/'switch_window.csv').open('x') as f:
        w=csv.DictWriter(f,fieldnames=names);w.writeheader();w.writerows(flat[switch-100:switch+200])
    before,after=rows[switch-1],rows[switch];delta_raw=(np.array(after['attitude']['requested_q_m'])-np.array(before['attitude']['requested_q_m']))/25e-6
    save(out/'switch_decomposition.json',switch_decomposition(before,after,kin))
    tail=[r for r in rows if r['phase_elapsed_s']>=10 and r['attitude'].get('stage_d_mode')=='six_dof']
    facts=dict(source=str(session.resolve()),switch_index=switch,switch_ns=t0,switch_command_seq=s['command_seq'],switch_uart_cycle_sequence=s['uart_cycle_sequence'],
        before_count=100,after_count=min(200,len(rows)-switch),first_events=firsts,first_raw_gyro_norm_gt_002=imu_first,raw_ik_jump_steps=delta_raw,
        dispatched_jump_steps=np.array(after['target_positions_steps'])-np.array(before['target_positions_steps']),
        switch_base=after['attitude']['base'],taskpd_to_recorded_ik_max_difference_m=max_reconstruction,
        late_requested_peak_to_peak_steps=np.ptp([np.array(r['attitude']['requested_q_m'])/25e-6 for r in tail],axis=0) if tail else None,
        late_dispatched_peak_to_peak_steps=np.ptp([r['target_positions_steps'] for r in tail],axis=0) if tail else None,
        report=json.loads((session/'experiment_report.json').read_text()),hardware_write_count_this_analysis=0)
    save(out/'evidence.json',facts)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    tx=np.array([r['relative_switch_s'] for r in flat]);f,ax=plt.subplots(3,2,figsize=(14,9),sharex=True)
    for i,a in enumerate(ax.ravel()):
        for label,key in [('raw IK request','requested_steps'),('governor command','target_steps'),('encoder','actual_steps')]:a.plot(tx,[r[key+'_'+str(i)] for r in flat],label=label,linewidth=.8)
        a.axvline(0,color='k',linestyle='--');a.set_ylabel('ID'+str(i+1)+' steps');a.grid(alpha=.2)
    ax[0,0].legend(fontsize=8);f.suptitle('Real Stage D: first movement precedes switch; raw request vs governed reference');f.tight_layout();f.savefig(out/'first_chain.png',dpi=140);plt.close(f)
    window=flat[switch-100:switch+200];tw=np.array([r['relative_switch_s'] for r in window])
    f,ax=plt.subplots(3,2,figsize=(13,9),sharex=True)
    for i in range(3):
        ax[i,0].plot(tw,[1000*r['base_position_m_'+str(i)] for r in window],label='Base finite-band p (mm)')
        ax[i,0].plot(tw,[1000*r['base_velocity_m_s_'+str(i)] for r in window],label='Base v (mm/s)')
        ax[i,1].plot(tw,[1000*r['target_pose_'+str(i)] for r in window],label='governed target mm')
        ax[i,1].plot(tw,[1000*r['actual_pose_'+str(i)] for r in window],label='actual FK mm')
        for k in ['p_ff','p_P','p_D']:
            ax[i,1].plot(tw,[1000*r.get(k+'_'+str(i),np.nan) for r in window],label=k+' mm',alpha=.7)
    for a in ax.ravel():a.axvline(0,color='k',linestyle='--');a.grid(alpha=.2)
    ax[0,0].legend(fontsize=7);ax[0,1].legend(fontsize=7);f.suptitle('100 cycles before / 200 after: raw finite-band state and TaskPD decomposition');f.tight_layout();f.savefig(out/'switch_state_controller.png',dpi=140);plt.close(f)
    f,ax=plt.subplots(3,2,figsize=(13,8),sharex=True)
    for i,a in enumerate(ax.ravel()):
        a.plot(tw,[r['pid_error_m_'+str(i)]/25e-6 for r in window],label='PID position error steps')
        a.plot(tw,[r['current_ma_'+str(i)] for r in window],label='current mA',alpha=.7)
        a.axvline(0,color='k',linestyle='--');a.set_ylabel('ID'+str(i+1));a.grid(alpha=.2)
    ax[0,0].legend(fontsize=8);f.suptitle('Actual PID error/current, original host timeline');f.tight_layout();f.savefig(out/'switch_pid_current.png',dpi=140);plt.close(f)
    f,ax=plt.subplots(2,2,figsize=(13,7),sharex=True)
    for j,stream in enumerate(['base_imu','platform_imu']):
        data=read(out/(stream+'_switch_window.jsonl'));tm=np.array([(r['monotonic_ns']-t0)*1e-9 for r in data])
        for i,k in enumerate('xyz'):
            for h,field in enumerate(['angular_velocity','linear_acceleration']):ax[j,h].plot(tm,[r['raw'][field][k] for r in data],label=k,linewidth=.6)
        ax[j,0].set_ylabel(stream+' rad/s');ax[j,1].set_ylabel(stream+' m/s^2')
    for a in ax.ravel():a.axvline(0,color='k',linestyle='--');a.grid(alpha=.2)
    ax[0,0].legend();f.suptitle('Unmodified raw IMU values around switch; no gravity/bias subtraction');f.tight_layout();f.savefig(out/'switch_raw_imu.png',dpi=140);plt.close(f)
    return facts

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--session',type=Path,required=True);p.add_argument('--out',type=Path,required=True);a=p.parse_args();run(a.session,a.out)
