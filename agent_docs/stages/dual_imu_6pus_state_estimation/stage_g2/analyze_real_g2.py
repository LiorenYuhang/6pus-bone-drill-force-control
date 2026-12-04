"""Read-only review of recorded G2 hardware data. No ROS or serial interfaces.

Reuse the existing offline frame/field analysis. Resampling for descriptive
correlation/spectra is noncausal offline analysis, not a controller replay.
Original timestamp errors are never shifted to improve tracking metrics.
"""
import argparse
import csv
import importlib.util
from datetime import datetime
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parents[4]
PIPE = ROOT/'results/dual_imu_6pus_state_estimation/Stage_G1_real_20261129_142011/analysis_20261129_143000/run_pipeline.py'


def hold_and_zero(A, d, out):
    rows = [r for r in d['track'] if r['phase'] == 'final_hold']
    cfg = d['report']['plan']['settings']
    start = None; best = 0.; checks = []; streak = []
    for r in rows:
        vel = r['experiment_hold_velocity']; v = vel.get('speed_bound_m_s')
        e = np.abs(r['position_error_steps'])
        z = abs(r['actual_z_m']-r['target_z_m'])
        badp = e > cfg['tolerance_steps']+1e-9
        # Aggregate invalidity cannot be attributed to all six axes. Preserve
        # each axis' own model-invalid reason separately from a measured bound.
        badv = np.array([not a['valid'] or a['speed_bound_m_s'] is None or
                         a['speed_bound_m_s']>cfg['velocity_tolerance_m_s'] for a in vel['axes']])
        good = not (np.any(badp) or np.any(badv) or z>cfg['z_tolerance_m'])
        if r['experiment_hold_settled']:
            if start is None: start = r['ns']
            best = max(best, (r['ns']-start)*1e-9)
        else: start = None
        streak.append(0 if start is None else (r['ns']-start)*1e-9)
        rr = dict(ns=r['ns'], elapsed_s=r['phase_elapsed_s'], settled=r['experiment_hold_settled'],
                  recomputed_settled=good, position_failed=bool(np.any(badp)),
                  velocity_failed=bool(np.any(badv)), height_failed=z>cfg['z_tolerance_m'], z_error_mm=1000*z)
        for i in range(6):
            rr.update({f'ID{i+1}_position_error_steps':float(e[i]), f'ID{i+1}_position_failed':bool(badp[i]),
                       f'ID{i+1}_velocity_failed':bool(badv[i]),
                       f'ID{i+1}_velocity_invalid':not vel['axes'][i]['valid'],
                       f'ID{i+1}_velocity_reason':vel['axes'][i]['reason'],
                       f'ID{i+1}_speed_bound_mm_s':None if vel['axes'][i]['speed_bound_m_s'] is None else 1000*vel['axes'][i]['speed_bound_m_s'],
                       f'ID{i+1}_raw_steps':r['actual_positions_steps'][i]})
        checks.append(rr)
    A.csvsave(out/'hold_criteria.csv', checks)
    initial = np.array(d['report']['plan']['initial_pose_m_rad'])
    final = np.array(rows[-1]['target_pose_m_rad']); actual = np.array(rows[-1]['actual_pose_m_rad'])
    r0 = Rotation.from_euler('xyz', initial[3:]).as_matrix()
    rf = Rotation.from_euler('xyz', final[3:]).as_matrix()
    ra = Rotation.from_euler('xyz', actual[3:]).as_matrix()
    safe = d['report']['terminal_recovery']
    info = dict(outcome=d['report']['outcome'], error=d['report'].get('error'), frames=len(rows),
                timestamp_span_s=(rows[-1]['ns']-rows[0]['ns'])*1e-9,
                longest_continuous_settled_s=best, required_s=cfg['settle_seconds']+cfg['hold_seconds'],
                criteria_mismatch_frames=sum(r['settled']!=r['recomputed_settled'] for r in checks),
                failed_frames={k:sum(r[k+'_failed'] for r in checks) for k in ['position','velocity','height']},
                per_axis_position_failed_frames=[sum(r[f'ID{i+1}_position_failed'] for r in checks) for i in range(6)],
                per_axis_velocity_failed_frames=[sum(r[f'ID{i+1}_velocity_failed'] for r in checks) for i in range(6)],
                per_axis_velocity_invalid_frames=[sum(r[f'ID{i+1}_velocity_invalid'] for r in checks) for i in range(6)],
                initial_pose_m_rad=initial, final_target_pose_m_rad=final, last_FK_pose_m_rad=actual,
                final_target_minus_initial_position_mm=1000*(final[:3]-initial[:3]),
                final_target_minus_initial_rotation_log_deg=np.rad2deg(Rotation.from_matrix(rf@r0.T).as_rotvec()),
                final_target_RPY_deg=np.rad2deg(final[3:]),last_FK_RPY_deg=np.rad2deg(actual[3:]),
                last_FK_minus_final_target_position_mm=1000*(actual[:3]-final[:3]),
                last_FK_minus_final_target_rotation_log_deg=np.rad2deg(Rotation.from_matrix(ra@rf.T).as_rotvec()),
                last_joint_error_steps=rows[-1]['position_error_steps'],
                final_target_raw_steps=rows[-1]['target_positions_steps'],last_actual_raw_steps=rows[-1]['actual_positions_steps'],
                terminal_status=safe['status'], all_mode0=d['report']['all_mode0_exit_confirmed'],
                all_anchors_confirmed=all(a['anchor_confirmed'] and a['observation_confirmed'] for a in safe['axes']),
                serial_closed=d['report']['serial_closed'],hardware_write_count_this_analysis=0)
    fig, ax=plt.subplots(4,1,figsize=(12,10),sharex=True)
    t=[r['elapsed_s'] for r in checks]
    for i in range(6):
        ax[0].plot(t,[r[f'ID{i+1}_position_error_steps'] for r in checks],label=f'ID{i+1}',lw=.8)
        ax[1].plot(t,[r[f'ID{i+1}_speed_bound_mm_s'] for r in checks],lw=.8)
    ax[0].axhline(cfg['tolerance_steps'],c='r',ls='--');ax[0].set_ylabel('absolute error steps');ax[0].legend(ncol=6)
    ax[1].axhline(1000*cfg['velocity_tolerance_m_s'],c='r',ls='--');ax[1].set_ylabel('speed bound mm/s')
    ax[2].plot(t,[r['z_error_mm'] for r in checks]);ax[2].axhline(1000*cfg['z_tolerance_m'],c='r',ls='--');ax[2].set_ylabel('height error mm')
    ax[3].plot(t,streak);ax[3].axhline(info['required_s'],c='r',ls='--');ax[3].set(xlabel='original final_hold seconds',ylabel='continuous settled s')
    for a in ax:a.grid(alpha=.3)
    fig.suptitle('G2 actual final_hold: timeout is distinct from confirmed safe exit');fig.tight_layout();fig.savefig(out/'final_hold.png',dpi=160);plt.close(fig)
    return info


def conditioning(A,d,out):
    r=[r for r in d['track'] if r['full'].get('stage_e_mode')=='six_dof']
    t=(np.array([x['ns'] for x in r])-r[0]['ns'])*1e-9
    values={k:[] for k in ['raw','conditioned','accepted','FK','negative_base']};records=[]
    basecenter=[];radius=[];g2=[]
    for x in r:
        a=x['full'];g=a['stage_g2_reference'];g2.append(g)
        rb=np.array(a['base']['R_WB']);center=rb.T@a['desired_world_p_m'];basecenter.append(center)
        values['raw'].append(np.array(g['raw_request_m'])-center)
        values['conditioned'].append(np.array(g['conditioned_request_m'])-center)
        values['accepted'].append(np.array(x['target_pose_m_rad'][:3])-center)
        values['FK'].append(np.array(x['actual_pose_m_rad'][:3])-center)
        values['negative_base'].append(-rb.T@a['base']['p_WB']);radius.append(g['dynamic_radius_m'])
    values={k:np.array(v) for k,v in values.items()};radius=np.array(radius);basecenter=np.array(basecenter)
    metrics=[];fig,ax=plt.subplots(3,1,figsize=(13,9),sharex=True)
    for i,axis in enumerate('XYZ'):
        row=dict(axis=axis,frame='B; attitude-only origin transport subtracted',samples=len(r),
                 radius_min_mm=1000*min(radius[:,i]),radius_max_mm=1000*max(radius[:,i]),
                 raw_request_beyond_radius_fraction=float(np.mean(abs(values['raw'][:,i])>radius[:,i])),
                 attitude_origin_transport_p2p_mm=1000*np.ptp(basecenter[:,i]))
        for key,v in values.items():
            row[key+'_rms_mm']=1000*float(A.rms(v[:,i]));row[key+'_std_mm']=1000*float(np.std(v[:,i]))
            if key!='negative_base':ax[i].plot(t,1000*v[:,i],label=key,lw=.9)
        for source,dest in [('raw','conditioned'),('conditioned','accepted'),('raw','accepted'),('accepted','FK')]:
            row[source+'_to_'+dest+'_lag']=A.lag(t,values[source][:,i],values[dest][:,i])
            row[source+'_to_'+dest+'_unshifted_RMSE_mm']=1000*float(A.rms(values[dest][:,i]-values[source][:,i]))
            row[source+'_to_'+dest+'_std_ratio']=float(np.std(values[dest][:,i])/np.std(values[source][:,i]))
        metrics.append(row);ax[i].set_ylabel(axis+' mm');ax[i].grid(alpha=.3)
    ax[0].legend(ncol=4);ax[-1].set_xlabel('original seconds from six-DOF enable; no error time shifting')
    fig.suptitle('G2 translation chain; model estimates, not independent world-position truth');fig.tight_layout();fig.savefig(out/'XYZ_chain.png',dpi=160);plt.close(fig)
    for k,x in enumerate(r):
        row=dict(ns=x['ns'],six_dof_s=t[k],command_seq=x['command_seq'])
        for key,v in values.items():row.update({key+'_'+axis+'_mm':1000*v[k,i] for i,axis in enumerate('XYZ')})
        records.append(row)
    A.csvsave(out/'conditioned_XYZ_timeline.csv',records);A.csvsave(out/'conditioned_XYZ_metrics.csv',metrics)
    absolute={k:np.array(v)+basecenter for k,v in values.items() if k!='negative_base'}
    absolute_metrics=[];fig,axs=plt.subplots(3,1,figsize=(13,9),sharex=True)
    for i,axis in enumerate('XYZ'):
        row=dict(axis=axis,scope='absolute task coordinate in B, includes required origin translation under Base rotation')
        for key,v in absolute.items():axs[i].plot(t,1000*(v[:,i]-absolute['raw'][0,i]),label=key,lw=.9)
        for source,dest in [('conditioned','accepted'),('raw','accepted'),('accepted','FK')]:
            row[source+'_to_'+dest+'_lag']=A.lag(t,absolute[source][:,i],absolute[dest][:,i])
            row[source+'_to_'+dest+'_unshifted_RMSE_mm']=1000*float(A.rms(absolute[dest][:,i]-absolute[source][:,i]))
        absolute_metrics.append(row);axs[i].set_ylabel(axis+' mm from enable');axs[i].grid(alpha=.3)
    axs[0].legend(ncol=4);axs[-1].set_xlabel('original seconds from six-DOF enable')
    fig.tight_layout();fig.savefig(out/'absolute_task_XYZ_chain.png',dpi=160);plt.close(fig)
    A.csvsave(out/'absolute_task_XYZ_metrics.csv',absolute_metrics)
    # The already-recorded requested_q_m is the conditioned desired target,
    # not an executed command. Its numerical derivatives only describe demand.
    qs=np.array([x['full']['requested_q_m'] for x in r]);dt=np.diff([x['target_timestamp_ns'] for x in r])*1e-9
    vq=np.diff(qs,axis=0)/dt[:,None];aq=np.diff(vq,axis=0)/dt[1:,None]
    desired_demand=dict(conditioned_q_goal_outside_original_stroke_frames=int(np.any((qs<.03)|(qs>.07),axis=1).sum()),
                        conditioned_goal_pair_speed_over_limit_fraction=float(np.mean(np.any(abs(vq)>.006283,axis=1))),
                        conditioned_goal_pair_accel_over_limit_fraction=float(np.mean(np.any(abs(aq)>.019928,axis=1))),
                        interpretation='finite differences of consecutive desired IK targets, not physical motor speed or protection violations')
    return dict(axes=metrics,axis_allocation_frames=sum(x['axis_allocation_used'] for x in g2),
                absolute_task_axes=absolute_metrics,desired_IK_demand=desired_demand,
                full_attitude_requested_reached_frames=sum(x['full_requested_attitude_reached'] for x in g2),
                accepted_R_preserved_from_priority_seed_all=all(x['accepted_R_preserved_from_priority_seed'] for x in g2))


def supplemental(A,d,out):
    capacity=out/'capacity_summary.json'
    if capacity.exists():
        c=A.load(capacity)
        c['G2_field_semantics']='requested_q_m contains the CONDITIONED desired IK target; inherited full_raw_target_feasible and raw_full_goal_outside_stroke names refer to that conditioned target in G2, not the pre-conditioner request'
        c['meaning']='local requested R-only target at current XYZ versus conditioned full target; descriptive feasibility, not a closed-loop ablation'
        A.save(capacity,c)
    rows=[r for r in d['track'] if r['full'].get('stage_e_mode')=='six_dof']
    ang=A.angles(d,'documented_mechanical');pick=np.array([r['full'].get('stage_e_mode')=='six_dof' for r in d['track']])
    rb=ang['RB'][pick];rp=ang['RP'][pick]
    r0=Rotation.from_euler('xyz',d['report']['plan']['initial_pose_m_rad'][3:]).as_matrix()
    error=[]
    for i,r in enumerate(rows):
        req=Rotation.from_euler('xyz',r['request'][3:]).as_matrix()
        ref=Rotation.from_euler('xyz',r['target_pose_m_rad'][3:]).as_matrix()
        fk=Rotation.from_euler('xyz',r['actual_pose_m_rad'][3:]).as_matrix()
        error.append([np.rad2deg(Rotation.from_matrix(z).as_rotvec()) for z in
                      [rb[i]@req@r0.T,rb[i]@ref@req.T@rb[i].T,rb[i]@fk@ref.T@rb[i].T,rp[i]@(rb[i]@fk@r0.T).T]])
    error=np.array(error);metrics=[];t=(np.array([r['ns'] for r in rows])-rows[0]['ns'])*1e-9
    fig,axs=plt.subplots(3,1,figsize=(12,8),sharex=True)
    for i,axis in enumerate(A.AXES):
        row=dict(axis=axis)
        for k,key in enumerate(['world_controller_request','reference_shape','execution','IMU_vs_worldFK']):
            row[key+'_rms_deg']=float(A.rms(error[:,k,i]));axs[i].plot(t,error[:,k,i],label=key,lw=.8)
        metrics.append(row);axs[i].set_ylabel(axis+' deg');axs[i].grid(alpha=.3)
    axs[0].legend(ncol=2);axs[-1].set_xlabel('original seconds from six-DOF enable')
    fig.tight_layout();fig.savefig(out/'attitude_error_chain.png',dpi=160);plt.close(fig)
    A.csvsave(out/'attitude_error_chain_metrics.csv',metrics)
    # Historical summaries are read without regenerating or changing them.
    hist=ROOT/'results/dual_imu_6pus_state_estimation/Stage_G1_real_20261129_142011/analysis_codex_20261129_151200/historical_core_metrics.csv'
    history=[]
    for r in csv.DictReader(hist.open()):
        if r['frame']=='documented_mechanical' and r['window']=='full_actual':
            history.append(dict(run=r['run'],axis=r['axis'],Base_rms_deg=float(r['Base_rms_deg']),Platform_rms_deg=float(r['Platform_rms_deg']),
                                raw_attenuation_percent=float(r['raw_attenuation_percent']),demeaned_attenuation_percent=float(r['demeaned_attenuation_percent']),
                                matched_input=False))
    for i,axis in enumerate(A.AXES):
        b=ang['B'][pick,i];p=ang['P'][pick,i]
        history.append(dict(run='G2',axis=axis,Base_rms_deg=float(A.rms(b)),Platform_rms_deg=float(A.rms(p)),
                            raw_attenuation_percent=float(100*(1-A.rms(p)/A.rms(b))),
                            demeaned_attenuation_percent=float(100*(1-np.std(p)/np.std(b))),matched_input=False))
    A.csvsave(out/'history_descriptive_comparison.csv',history)
    # Original full-window measured PSD, with no assumed manual frequency.
    fig,axs=plt.subplots(3,2,figsize=(13,9),sharex=True)
    freqrows=[]
    for i,axis in enumerate(A.AXES):
        _,curve=A.spectrum(t,ang['B'][pick,i],ang['P'][pick,i])
        axs[i,0].semilogy(curve['f'],curve['input_psd'],label='Base');axs[i,0].semilogy(curve['f'],curve['output_psd'],label='Platform')
        axs[i,1].plot(curve['f'],np.sqrt(curve['output_psd']/np.maximum(curve['input_psd'],1e-20)),label='sqrt PSD ratio')
        axs[i,1].axhline(1,c='k',ls='--');axs[i,0].set_ylabel(axis+' deg2/Hz');axs[i,1].set_ylabel('descriptive output/input')
        for a in axs[i]:a.set_xlim(0,3);a.grid(alpha=.3)
        for k,f in enumerate(curve['f']):freqrows.append(dict(axis=axis,frequency_Hz=f,Base_PSD=curve['input_psd'][k],Platform_PSD=curve['output_psd'][k],coherence=curve['coherence'][k],cross_phase_deg=curve['cross_phase_deg'][k]))
    axs[0,0].legend();axs[-1,0].set_xlabel('Hz; measured random input');axs[-1,1].set_xlabel('Hz; not a calibrated SISO FRF')
    fig.tight_layout();fig.savefig(out/'attitude_spectra.png',dpi=160);plt.close(fig);A.csvsave(out/'attitude_spectra.csv',freqrows)
    # Analytic model checks, not identified transfer functions or hardware tests.
    f=np.logspace(-2,.5,600);s=2j*np.pi*f;H=(s/(s+2*np.pi*.08))**3
    fig,axs=plt.subplots(2,1,figsize=(10,7),sharex=True)
    axs[0].semilogx(f,abs(H));axs[0].set_ylabel('|estimated position / true position|')
    axs[1].semilogx(f,np.unwrap(np.angle(H))*180/np.pi);axs[1].set_ylabel('continuous phase deg');axs[1].set_xlabel('hypothetical sinusoid Hz, not manual input frequency')
    for a in axs:a.grid(alpha=.3)
    fig.suptitle('Retained G1/G2 ideal matched-filter position response H(s)=(s/(s+w))^3, fc=.08 Hz')
    fig.tight_layout();fig.savefig(out/'translation_filter_model.png',dpi=160);plt.close(fig)
    A.csvsave(out/'filter_model_points.csv',[dict(frequency_Hz=v,amplitude=(v/np.sqrt(v*v+.08**2))**3,
                continuous_phase_lead_deg=3*np.rad2deg(np.arctan(.08/v))) for v in [.05,.1,.125,.2,.35,.5,1.,2.]])
    # Check the actual single-step stop using native exact IK and real dt.
    details=d['details'];stop=[]
    for k,r in enumerate(details):
        if r['target_request']['phase']!='runout':continue
        prev=details[k-1];dt=(r['target_request']['ns']-prev['target_request']['ns'])*1e-9
        q=np.array(r['target_m']);v=(q-prev['target_m'])/dt
        a=(v-prev['attitude']['reference_velocity_m_s'])/dt
        iq=np.array(A.Analytical6PusKinematics().inverse_kinematics(r['target_pose_m_rad']))
        stop.append(dict(command_seq=r['command_seq'],dt_ms=dt*1000,max_speed_mm_s=1000*max(abs(v)),
                         max_accel_mm_s2=1000*max(abs(a)),IK_closure_m=max(abs(iq-q)),
                         qmin_m=min(q),qmax_m=max(q),runout_complete=r['attitude']['runout_complete']))
    A.csvsave(out/'exact_stop.csv',stop)
    A.save(out/'supplemental_metrics.json',dict(attitude_error_chain=metrics,stop=stop,hardware_write_count_this_analysis=0))


def main():
    p=argparse.ArgumentParser();p.add_argument('--session',type=Path,required=True);p.add_argument('--out',type=Path,required=True);args=p.parse_args()
    args.out.mkdir(parents=True,exist_ok=False)
    spec=importlib.util.spec_from_file_location('g1_pure_offline_analysis',PIPE);A=importlib.util.module_from_spec(spec);spec.loader.exec_module(A)
    d=A.get_data('G2',args.session)
    attitudes=A.attitude(d,args.out);A.csvsave(args.out/'attitude_metrics.csv',attitudes)
    A.by_dict=d['by']
    raw_orientation=A.slerp_raw_check(d,args.out)
    trans,coord=A.translation(d,args.out);A.csvsave(args.out/'translation_metrics.csv',trans)
    axes,exe=A.execution(d,args.out);A.csvsave(args.out/'actuator_metrics.csv',axes)
    perf,raw=A.timing_and_raw(d,args.out)
    A.capacity_attribution(d,args.out)
    acc=A.mechanical_acceleration(d,args.out)
    states=A.read(args.session/'estimator/estimator_state.jsonl')
    perf['estimator']['full_G2_compute_ms']=A.stat([s['stage_g2_full_compute_ns']*1e-6 for s in states if 'stage_g2_full_compute_ns' in s])
    perf['estimator']['full_G_estimator_compute_duration']='legacy compute_duration_ns excludes extra translation work; current G2 full duration is separately recorded in full_G2_compute_ms'
    parents={r['command_seq']:r for r in A.read(d['control']/'parent_cycles.jsonl')}
    phase_times={}
    for phase in ['initial_hold','stabilize','runout','final_hold']:
        refs=[r for r in d['details'] if r['target_request']['phase']==phase]
        rr=[parents[r['command_seq']] for r in refs if r['command_seq'] in parents]
        phase_times[phase]=dict(references=len(refs),recorded_perf=len(rr),compute_ms=A.stat([(r['reference_end_ns']-r['reference_start_ns'])*1e-6 for r in rr]))
    zero=hold_and_zero(A,d,args.out);condition=conditioning(A,d,args.out)
    summary=dict(source=str(args.session),generated_at=datetime.now().isoformat(),
                 execution=exe,hold_and_origin=zero,translation=trans,coordination=coord,raw_orientation=raw_orientation,
                 conditioning=condition,timing=perf,phase_timing=phase_times,acceleration=acc,
                 hardware_write_count_this_analysis=0,
                 methodology='saved fixed mounts, SO(3) Log orientation increments, same reference; host monotonic timestamps; descriptive offline resampling only; no independent XYZ truth')
    A.save(args.out/'summary.json',summary)
    supplemental(A,d,args.out)
    print(args.out)
    print('hold:',zero['failed_frames'],'longest_s:',zero['longest_continuous_settled_s'])


if __name__=='__main__':main()
