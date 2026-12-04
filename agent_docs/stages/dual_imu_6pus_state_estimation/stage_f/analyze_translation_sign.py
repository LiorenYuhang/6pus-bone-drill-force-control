"""Offline XYZ sign, timing and runout reconstruction; no ROS/hardware API.

Verbal left/right has no measured external position reference. Distinguish
signs relative to the recorded Base displacement estimate from signs relative
to physical world displacement. The filter illustration is analytical, not
an additional real experiment or proof of this run's unmeasured displacement.
"""
import argparse
import csv
import json
import runpy
import sys
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from scipy.spatial.transform import Rotation

ROOT=Path(__file__).resolve().parents[4]
sys.path.insert(0,str(ROOT/'bone_ws/src/pus6_kinematics'))
from pus6_kinematics.analytical_6pus import Analytical6PusKinematics


def read(p):
    with p.open() as f:return [json.loads(x) for x in f if x.strip()]


def save(p,x):
    with p.open('x') as f:json.dump(x,f,indent=2,ensure_ascii=False)


def csv_write(p,rows):
    with p.open('x',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)


def analyze(session,out):
    out.mkdir(parents=True,exist_ok=False)
    details=read(session/'control/parent_reference_details.jsonl');byseq={r['command_seq']:r for r in details}
    native=read(session/'control/tracking.jsonl');report=json.loads((session/'experiment_report.json').read_text())
    rows=[r for r in native if byseq[r['command_seq']]['attitude'].get('stage_e_mode')=='six_dof']
    full=[r for r in details if r['attitude'].get('stage_e_mode')=='six_dof']
    fit_x=[];fit_y=[]
    for r in full:
        a=r['attitude'];b=a['base'];R=np.array(b['R_WB']);bp=np.array(b['p_WB'])
        rd=R.T@(np.array(a['desired_world_p_m'])-bp)
        vd=-R.T@np.array(b['v_WB'])-np.cross(b['omega_B'],rd)
        fit_x.extend(np.column_stack([rd-a['relative_p_m'],vd-a['relative_v_m_s']]))
        fit_y.extend(np.array(a['task_pd_p_m'])-rd)
    X=np.array(fit_x);Y=np.array(fit_y);coeff=np.linalg.lstsq(X,Y,rcond=None)[0]
    residual=Y-X@coeff
    base=[];requested=[];accepted=[];actual=[];passive_world=[];actual_world=[]
    time=(np.array([r['ns'] for r in rows],np.int64)-rows[0]['ns'])*1e-9
    a0=byseq[rows[0]['command_seq']]['attitude'];target=np.array(a0['desired_world_p_m'])
    p0=np.array(a0['base']['R_WB']).T@(target-a0['base']['p_WB'])
    for r in rows:
        d=byseq[r['command_seq']];a=d['attitude'];b=a['base'];R=np.array(b['R_WB']);bp=np.array(b['p_WB']);attitude_only=R.T@target
        base.append(R.T@bp);requested.append(np.array(d['target_request']['requested_pose_m_rad'][:3])-attitude_only)
        accepted.append(np.array(r['target_pose_m_rad'][:3])-attitude_only);actual.append(np.array(r['actual_pose_m_rad'][:3])-attitude_only)
        passive_world.append(bp+R@p0-target);actual_world.append(bp+R@np.array(r['actual_pose_m_rad'][:3])-target)
    base=np.array(base);requested=np.array(requested);accepted=np.array(accepted);actual=np.array(actual)
    passive_world=np.array(passive_world);actual_world=np.array(actual_world)
    lag=runpy.run_path(str(Path(__file__).parent.parent/'stage_e1/review_run02.py'))['lag']
    axes=[]
    for i,axis in enumerate('XYZ'):
        axes.append(dict(axis=axis,estimated_base_p2p_mm=float(np.ptp(base[:,i])*1000),
            corr_estimated_base_to_request=float(np.corrcoef(base[:,i],requested[:,i])[0,1]),
            corr_estimated_base_to_accepted=float(np.corrcoef(base[:,i],accepted[:,i])[0,1]),
            corr_estimated_base_to_actual_FK=float(np.corrcoef(base[:,i],actual[:,i])[0,1]),
            request_to_accepted_lag=lag(requested[:,i],accepted[:,i],time),
            accepted_to_actual_FK_lag=lag(accepted[:,i],actual[:,i],time),
            estimated_world_residual_rms_mm=float(np.sqrt(np.mean(actual_world[:,i]**2))*1000),
            passive_world_point_prediction_rms_mm=float(np.sqrt(np.mean(passive_world[:,i]**2))*1000)))
    wl=float(a0['base_raw']['filter_low_rad_s']);wh=float(a0['base_raw']['filter_washout_rad_s'])
    frequencies=[.05,.1,.15,.2,.25,.5,1.,2.];phase_rows=[]
    for f in frequencies:
        s=2j*np.pi*f;H=s**3/((s+wh)*(s+wl)**2)
        phase_rows.append(dict(frequency_hz=f,true_position_to_estimated_position_gain=float(abs(H)),
            estimated_position_phase_deg=float(np.rad2deg(np.angle(H))),
            negative_estimate_command_phase_vs_true_position_deg=float(np.rad2deg(np.angle(-H))),
            sinusoid_zero_lag_true_base_to_negative_estimate_correlation=float(np.cos(np.angle(-H))),
            scope='analytical declared filter, not measured true position'))
    v=np.array([r['attitude']['reference_velocity_m_s'] for r in full]);acc=np.array([r['attitude']['reference_acceleration_m_s2'] for r in full])
    summary=dict(session=str(session.resolve()),hardware_write_count_this_analysis=0,
        native={k:report.get(k) for k in ['outcome','error','control_cycles','all_mode0_exit_confirmed','serial_closed']},
        gain_reconstruction=dict(kp=float(coeff[0]),kd_s=float(coeff[1]),max_reference_reconstruction_error_m=float(max(abs(residual))),
            regression_condition_number=float(np.linalg.cond(X)),equation='p_des=R_WB.T@(p_target-p_base); request=p_des+Kp*(p_des-p_actual)+Kd*(v_des-v_actual)'),
        axes=axes,
        translation_frame='R_WB.T p_base in B; compensation terms subtract R_WB.T p_world_target to remove attitude-only reference component',
        physical_left_direction='UNAVAILABLE: no timestamped independent displacement or physical left-to-B-axis identification',
        interpretation='negative recorded estimate-to-request sign is supported; physical true-position sign cannot be proved from its own filtered IMU estimate',
        filter=dict(low_hz=wl/(2*np.pi),washout_hz=wh/(2*np.pi),
            position_estimate_over_acceleration='s/((s+wh)*(s+wl)^2)',
            estimated_over_true_position_under_ideal_a_equals_p_ddot='s^3/((s+wh)*(s+wl)^2)',
            zero_real_part_crossover_hz=float(np.sqrt(wl*wl+2*wl*wh)/(2*np.pi)),
            physical_assumptions='illustration assumes accurate acceleration, known initial reference and ideal frequency response; actual accelerometer/model errors remain unknown'),
        reference_saturated_frames=sum(r['attitude']['reference_saturated'] for r in full),reference_frames=len(full),
        planned_speed_violation_frames=int(sum(np.max(abs(v),axis=1)>.006283+1e-9)),
        planned_acceleration_violation_frames=int(sum(np.max(abs(acc),axis=1)>.019928+1e-7)),
        final_hold='NOT_ENTERED: runout failed before final_hold')
    save(out/'sign_metrics.json',summary);csv_write(out/'filter_phase_diagnostic.csv',phase_rows)
    csv_write(out/'sign_axis_metrics.csv',[{k:v for k,v in a.items() if not isinstance(v,dict)} for a in axes])
    flat=[]
    for k,t in enumerate(time):
        d=dict(six_dof_s=float(t),ns=rows[k]['ns'],command_seq=rows[k]['command_seq'])
        for name,values in [('base_estimated_B',base),('request_translation_B',requested),('accepted_translation_B',accepted),('actual_FK_translation_B',actual),('actual_world_model_residual',actual_world)]:
            for i,axis in enumerate('XYZ'):d[name+'_'+axis+'_mm']=float(values[k,i]*1000)
        flat.append(d)
    csv_write(out/'translation_sign_timeline.csv',flat)
    events=[]
    for i,axis in enumerate('XYZ'):
        mask=(abs(base[:,i])>.001)&(abs(requested[:,i])>.001)&(abs(actual[:,i])>.001)&(base[:,i]*requested[:,i]<0)&(base[:,i]*actual[:,i]>0)
        candidates=np.flatnonzero(mask)
        if len(candidates):
            k=candidates[np.argmax(abs(base[candidates,i]))]
            events.append(dict(axis=axis,six_dof_s=float(time[k]),host_ns=rows[k]['ns'],command_seq=rows[k]['command_seq'],
                base_estimate_mm=float(base[k,i]*1000),requested_compensation_mm=float(requested[k,i]*1000),
                accepted_compensation_mm=float(accepted[k,i]*1000),actual_FK_compensation_mm=float(actual[k,i]*1000),matching_frames=int(sum(mask)),
                scope='illustration only, each quantity above 1mm to avoid zero crossings; estimated Base, not independently measured left/right'))
    save(out/'same_direction_examples.json',events)
    fig,ax=plt.subplots(3,1,figsize=(13,9),sharex=True)
    for i in range(3):
        for name,values in [('estimated Base displacement',base),('requested translation compensation',requested),('accepted compensation',accepted),('actual FK compensation',actual)]:ax[i].plot(time,values[:,i]*1000,label=name,linewidth=.9)
        ax[i].set_ylabel('XYZ'[i]+' B-frame mm');ax[i].grid(alpha=.2)
    ax[0].legend(fontsize=8,ncol=2);ax[-1].set_xlabel('seconds from six-DOF enable');fig.suptitle('Recorded estimate -> negative request -> delayed coordinated reference -> actual FK; original time axis')
    fig.tight_layout();fig.savefig(out/'translation_sign_chain.png',dpi=150);plt.close(fig)
    fig,ax=plt.subplots(3,1,figsize=(12,8),sharex=True)
    for i in range(3):
        ax[i].plot(time,passive_world[:,i]*1000,label='passive point model');ax[i].plot(time,actual_world[:,i]*1000,label='actual FK + same Base model');ax[i].set_ylabel('XYZ'[i]+' model world mm');ax[i].grid(alpha=.2)
    ax[0].legend();ax[-1].set_xlabel('seconds from six-DOF enable');fig.suptitle('World-motion model: partial or late compensation can still move with Base; no external XYZ truth')
    fig.tight_layout();fig.savefig(out/'translation_world_model.png',dpi=150);plt.close(fig)
    frequency=np.geomspace(.02,3,400);s=2j*np.pi*frequency;H=s**3/((s+wh)*(s+wl)**2)
    fig,ax=plt.subplots(2,1,figsize=(11,7),sharex=True);ax[0].semilogx(frequency,abs(H));ax[0].set_ylabel('|estimated / true position|')
    ax[1].semilogx(frequency,np.cos(np.angle(-H)));ax[1].axhline(0,color='k',linestyle='--');ax[1].set_ylabel('zero-lag corr(true p, -estimated p)');ax[1].set_xlabel('Hz')
    for a in ax:a.grid(alpha=.2)
    fig.suptitle('Analytical filter limitation, ideal acceleration assumed; not an identified hardware transfer function');fig.tight_layout();fig.savefig(out/'filter_phase_limitation.png',dpi=150);plt.close(fig)
    f=.15;s=2j*np.pi*f;H=s**3/((s+wh)*(s+wl)**2);t=np.linspace(0,25,1500);truth=5*np.sin(2*np.pi*f*t);estimate=5*abs(H)*np.sin(2*np.pi*f*t+np.angle(H))
    fig,ax=plt.subplots(figsize=(12,5));ax.plot(t,truth,label='known true Base position (synthetic)');ax.plot(t,estimate,label='declared filter estimate');ax.plot(t,-estimate,label='negative-estimate compensation request');ax.grid(alpha=.2);ax.legend();ax.set_xlabel('s');ax.set_ylabel('mm')
    fig.suptitle('Synthetic illustration: correct negative command can correlate positively with true slow displacement');fig.tight_layout();fig.savefig(out/'filter_sign_example_synthetic.png',dpi=150);plt.close(fig)
    reconstruct_runout(session,out,details,report)
    return summary


def reconstruct_runout(session,out,details,report):
    good=next(r for r in reversed(details) if r['target_request']['phase']=='stabilize')
    accepted=[r for r in details if r['target_request']['phase']=='runout']
    if not accepted:return
    first=accepted[0];fault=json.loads((session/'control/parent_fault.json').read_text());stop=report['plan']['runout'];T=stop['duration_s']
    p=np.array(stop['incoming_pose'][:3]);R=Rotation.from_euler('xyz',stop['incoming_pose'][3:]).as_matrix();end=stop['locked_stop_pose_m_rad'];Re=Rotation.from_euler('xyz',end[3:]).as_matrix()
    linear=2*(np.array(end[:3])-p)/T;angular=2*Rotation.from_matrix(Re@R.T).as_rotvec()/T;kin=Analytical6PusKinematics()
    def q_at(t):
        u=np.clip(t/T,0,1);s=T*(u-u**3+.5*u**4);rr=Rotation.from_rotvec(angular*s).as_matrix()@R
        return np.array(kin.inverse_kinematics(np.r_[p+linear*s,Rotation.from_matrix(rr).as_euler('xyz')]))
    t0=good['target_request']['ns'];t1=first['target_request']['ns'];candidates=[]
    for offset in [-1_000_000,-500_000,0]:
        t2=fault['ns']+offset;dt=(t2-t1)*1e-9;v=(q_at((t2-t0)*1e-9)-first['target_m'])/dt;a=(v-first['attitude']['reference_velocity_m_s'])/dt
        candidates.append(dict(clock_proxy_offset_ms=offset*1e-6,second_interval_ms=dt*1000,max_discrete_reference_acceleration_mm_s2=float(max(abs(a))*1000),limiting_axis=int(np.argmax(abs(a))+1)))
    dt=.0001;ts=np.arange(dt,T-dt,dt);ac=[(q_at(t+dt)-2*q_at(t)+q_at(t-dt))/(dt*dt) for t in ts]
    result=dict(error=report['error'],first_interval_ms=(t1-t0)*1e-6,
        first_accepted_stop_reference_reconstruction_error_m=float(max(abs(q_at((t1-t0)*1e-9)-first['target_m']))),
        candidates=candidates,dense_continuous_reference_acceleration_estimate_max_mm_s2=float(np.max(np.abs(ac))*1000),
        reference_acceleration_limit_mm_s2=19.928,
        time_uncertainty='failed update exact clock was not logged; parent fault timestamp minus 0..1ms used as sensitivity range',
        interpretation='unequal-interval finite-difference reference acceleration can exceed limit although dense smooth curve stays below it; this is a runout implementation issue, independent of XYZ gain sign',hardware_write_count_this_analysis=0)
    save(out/'runout_reconstruction.json',result)


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--session',type=Path,required=True);p.add_argument('--out',type=Path,required=True);a=p.parse_args();r=analyze(a.session,a.out)
    print(json.dumps(r,indent=2,ensure_ascii=False))
