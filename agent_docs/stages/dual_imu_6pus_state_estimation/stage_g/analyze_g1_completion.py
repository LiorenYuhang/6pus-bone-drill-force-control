"""Complete an existing G1 offline analysis without changing its artifacts.

Reads the saved pure offline pipeline for field/frame conversion. No ROS nodes,
serial APIs, controller execution, or future sensor data in a control replay.
Resampling below is explicitly an offline spectral calculation.
"""
import argparse
import csv
import importlib.util
import json
from pathlib import Path
import sys
import numpy as np
from scipy.spatial.transform import Rotation
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT=Path(__file__).resolve().parents[4]
SESSION=ROOT/'results/dual_imu_6pus_state_estimation/Stage_G1_real_20261129_142011'
PARTIAL=SESSION/'analysis_20261129_143000'
AXES=['Roll','Pitch','Yaw']


def longest_true(rows):
    start=None;best=(0.,None,None)
    for r in rows:
        if r['experiment_hold_settled']:
            if start is None:start=r['ns']
            dt=(r['ns']-start)*1e-9
            if dt>best[0]:best=(dt,start,r['ns'])
        else:start=None
    return best


def verify_stop(A,data,out):
    details=data['details'];kin=A.Analytical6PusKinematics()
    runout=[r for r in details if r['target_request']['phase']=='runout']
    before=next(r for r in reversed(details) if r['target_request']['phase']=='stabilize')
    meta=runout[0]['attitude']['runout'];pose=np.array(meta['incoming_pose'])
    p0=pose[:3];R0=Rotation.from_euler('xyz',pose[3:]).as_matrix()
    qprev=np.array(before['target_m']);vprev=np.array(meta['incoming_reference_velocity_m_s'])
    anchors=np.array(kin.platform_anchors_body)@R0.T
    ell=p0+anchors-np.array(kin.base_anchors);ell[:,2]-=qprev
    g=ell/ell[:,2,None];J=np.c_[g,np.cross(anchors,g)]
    twist=np.linalg.solve(J,vprev);s0=0.;prevns=before['target_request']['ns'];rows=[]
    for r in runout:
        q=np.array(r['target_m']);ns=r['target_request']['ns'];dt=(ns-prevns)*1e-9
        v=(q-qprev)/dt;a=(v-vprev)/dt
        p=np.array(r['target_pose_m_rad'][:3]);s1=float((p-p0)@twist[:3]/(twist[:3]@twist[:3]))
        def path(s):
            R=Rotation.from_rotvec(twist[3:]*s).as_matrix()@R0
            return np.array(kin.inverse_kinematics(np.r_[p0+twist[:3]*s,Rotation.from_matrix(R).as_euler('xyz')]))
        qq0=path(s0);mid=path(s0+dt*.5);end=path(s0+dt)
        outside=np.maximum(np.minimum(qq0,end)-mid,mid-np.maximum(qq0,end))
        row=dict(command_seq=r['command_seq'],ns=ns,dt_ms=dt*1000,path_s=s1,
                 max_speed_mm_s=max(abs(v))*1000,max_acceleration_mm_s2=max(abs(a))*1000,
                 q_min_m=min(q),q_max_m=max(q),old_ID5_nonmonotone=bool(outside[4]>1e-10),
                 old_ID5_mid_outside_nm=max(0.,outside[4])*1e9,
                 original_bounds_ok=bool(max(abs(v))<=.006283+1e-9 and max(abs(a))<=.019928+1e-7 and min(q)>=.03 and max(q)<=.07),
                 exact_IK_error_m=float(max(abs(np.array(kin.inverse_kinematics(r['target_pose_m_rad']))-q))),
                 common_path_IK_error_m=float(max(abs(path(s1)-q))))
        assert row['original_bounds_ok'] and row['exact_IK_error_m']<1e-12 and row['common_path_IK_error_m']<1e-10
        for i in range(6):row[f'v_ID{i+1}_mm_s']=v[i]*1000;row[f'a_ID{i+1}_mm_s2']=a[i]*1000
        rows.append(row);qprev=q;vprev=v;prevns=ns;s0=s1
    A.csvsave(out/'runout_exact_timeline.csv',rows)
    hold=[r for r in data['track'] if r['phase']=='final_hold'];longest,start,end=longest_true(hold)
    settings=data['report']['plan']['settings'];tail=[r for r in hold if start<=r['ns']<=end]
    fails=dict(position=0,height=0,velocity=0)
    for r in hold:
        fails['position']+=max(abs(np.array(r['position_error_steps'])))>settings['tolerance_steps']
        fails['height']+=abs(r['actual_z_m']-r['target_z_m'])>settings['z_tolerance_m']
        vv=r['experiment_hold_velocity'];bound=vv.get('speed_bound_m_s')
        fails['velocity']+=not vv['valid'] or bound is None or max(bound)>settings['velocity_tolerance_m_s']
    parent=A.read(data['control']/'parent_cycles.jsonl');by={r['command_seq']:r for r in parent}
    for row in rows:
        p=by[row['command_seq']];row.update(compute_ms=(p['reference_end_ns']-p['reference_start_ns'])*1e-6,
                                           thread_CPU_ms=p['thread_cpu_duration_ns']*1e-6)
    A.csvsave(out/'runout_exact_timeline.csv',rows)
    summary=dict(outcome=data['report']['outcome'],runout_native_stage_s=next(s['elapsed_s'] for s in data['report']['stages'] if s['phase']=='runout'),
                 runout_reference_count=len(rows),runout_constraints_passed=all(r['original_bounds_ok'] for r in rows),
                 runout_final_max_ref_speed_mm_s=rows[-1]['max_speed_mm_s'],
                 same_original_ID5_extremum_exercised=any(r['old_ID5_nonmonotone'] for r in rows),
                 original_failure_state_unit_replay='Stage_G1_offline_20261129_135537: separate historical-state software evidence',
                 hold_longest_contiguous_timestamp_span_s=longest,hold_settled_start_ns=start,hold_settled_end_ns=end,
                 hold_required_s=settings['settle_seconds']+settings['hold_seconds'],hold_timeout_s=settings['settle_timeout_s'],
                 hold_passed=longest>=settings['settle_seconds']+settings['hold_seconds'],hold_false_criteria_counts=fails,
                 hold_stable_frames=len(tail),hold_stable_max_position_error_steps=max(max(abs(np.array(r['position_error_steps']))) for r in tail),
                 hold_stable_max_z_error_mm=max(abs(r['actual_z_m']-r['target_z_m'])*1000 for r in tail),
                 hold_stable_max_velocity_bound_mm_s=max(max(r['experiment_hold_velocity']['speed_bound_m_s'])*1000 for r in tail),
                 mode0_all=data['report']['all_mode0_exit_confirmed'],anchors_all=all(a['anchor_confirmed'] and a['observation_confirmed'] for a in data['report']['terminal_recovery']['axes']),
                 serial_closed=data['report']['serial_closed'],historical_hardware_write_count=data['report']['hardware_write_count'],analysis_hardware_write_count=0)
    assert summary['hold_passed'] and summary['mode0_all'] and summary['anchors_all'] and summary['serial_closed']
    A.save(out/'verified_stop_hold.json',summary)
    A.csvsave(out/'hold_original_criteria.csv',[dict(ns=r['ns'],phase_s=r['phase_elapsed_s'],settled=r['experiment_hold_settled'],
        position_max_steps=max(abs(np.array(r['position_error_steps']))),z_error_mm=abs(r['actual_z_m']-r['target_z_m'])*1000,
        velocity_valid=r['experiment_hold_velocity']['valid'],speed_bound_mm_s=None if r['experiment_hold_velocity']['speed_bound_m_s'] is None else max(r['experiment_hold_velocity']['speed_bound_m_s'])*1000) for r in hold])
    fig,axs=plt.subplots(3,1,figsize=(11,8))
    for i in range(6):axs[0].plot(np.cumsum([r['dt_ms'] for r in rows]),[r[f'v_ID{i+1}_mm_s'] for r in rows],'.-',label=f'ID{i+1}')
    axs[0].set(xlabel='actual accumulated runout interval ms',ylabel='reference mm/s');axs[0].legend(ncol=6)
    tt=(np.array([r['ns'] for r in hold])-hold[0]['ns'])*1e-9
    axs[1].plot(tt,[max(abs(np.array(r['position_error_steps']))) for r in hold]);axs[1].axhline(2,color='r',ls='--');axs[1].set(ylabel='max error steps')
    axs[2].plot(tt,[r['experiment_hold_settled'] for r in hold]);axs[2].axvspan((start-hold[0]['ns'])*1e-9,(end-hold[0]['ns'])*1e-9,alpha=.2,color='g');axs[2].set(xlabel='original host seconds from first final_hold frame',ylabel='original settled flag',title=f'Actual continuous hold = {longest:.6f} s')
    for ax in axs:ax.grid(alpha=.3)
    fig.tight_layout();fig.savefig(out/'verified_stop_hold.png',dpi=150);plt.close(fig)
    return summary


def error_chain(A,data,out):
    a=A.angles(data,'documented_mechanical');rows=data['track'];R0=Rotation.from_euler('xyz',data['report']['plan']['initial_pose_m_rad'][3:]).as_matrix()
    picked=[i for i,r in enumerate(rows) if r['phase']=='stabilize' and (data['old'] or r['full'].get('stage_e_mode')=='six_dof')]
    values=[];sat=[];terms=[]
    for i in picked:
        r=rows[i];RB=a['RB'][i];RP=a['RP'][i];d=r['full'];legacy=d if data['old'] else d['legacy']
        req=Rotation.from_euler('xyz',r['request'][3:]).as_matrix();ref=Rotation.from_euler('xyz',r['target_pose_m_rad'][3:]).as_matrix();fk=Rotation.from_euler('xyz',r['actual_pose_m_rad'][3:]).as_matrix()
        rots=[RB@req@R0.T,RB@ref@req.T@RB.T,RB@fk@ref.T@RB.T,RP@(RB@fk@R0.T).T]
        vals=[np.rad2deg(Rotation.from_matrix(R).as_rotvec()) for R in rots];terms.append(vals)
        sat.append(legacy.get('ladrc_saturated_axes',[False]*3))
        row=dict(ns=r['ns'],command_seq=r['command_seq'])
        for name,x in zip(['controller_world_request','reference_shape','execution','IMU_minus_worldFK'],vals):row.update({name+'_'+axis+'_deg':x[j] for j,axis in enumerate(AXES)})
        values.append(row)
    A.csvsave(out/(data['name']+'_attitude_error_chain.csv'),values);x=np.array(terms);sat=np.array(sat)
    metrics=[]
    for j,axis in enumerate(AXES):
        row=dict(run=data['name'],axis=axis,samples=len(picked),LADRC_saturated_percent=100*np.mean(sat[:,j]))
        for k,name in enumerate(['controller_world_request','reference_shape','execution','IMU_minus_worldFK']):row.update({name+'_rms_deg':float(A.rms(x[:,k,j])),name+'_mean_deg':float(np.mean(x[:,k,j])),name+'_std_deg':float(np.std(x[:,k,j]))})
        metrics.append(row)
    if data['name']=='G1':
        t=(np.array([rows[i]['ns'] for i in picked])-rows[picked[0]]['ns'])*1e-9
        fig,axs=plt.subplots(3,1,figsize=(12,8),sharex=True)
        for j,ax in enumerate(axs):
            for k,name in enumerate(['world request','request -> accepted','accepted -> FK','IMU vs world FK']):ax.plot(t,x[:,k,j],label=name,lw=.8)
            ax.set_ylabel(AXES[j]+' deg');ax.grid(alpha=.3)
        axs[0].legend(ncol=2);axs[-1].set_xlabel('original seconds from six-DOF enable; errors not time shifted');fig.tight_layout();fig.savefig(out/'G1_attitude_error_chain.png',dpi=150);plt.close(fig)
    return metrics


def window_values(A,t,x,y,run,frame,window):
    rows=[]
    for j,axis in enumerate(AXES):
        spec,_=A.spectrum(t,x[:,j],y[:,j]);bs=np.std(x[:,j]);ps=np.std(y[:,j])
        row=dict(run=run,frame=frame,window=window,axis=axis,start_s=t[0],end_s=t[-1],duration_s=t[-1]-t[0],
          Base_rms_deg=A.rms(x[:,j]),Platform_rms_deg=A.rms(y[:,j]),Base_mean_deg=np.mean(x[:,j]),Platform_mean_deg=np.mean(y[:,j]),
          Base_demeaned_rms_deg=bs,Platform_demeaned_rms_deg=ps,raw_attenuation_percent=100*(1-A.rms(y[:,j])/A.rms(x[:,j])),
          demeaned_attenuation_percent=100*(1-ps/bs),Base_peak_deg=max(abs(x[:,j])),Platform_peak_deg=max(abs(y[:,j])),Base_p2p_deg=np.ptp(x[:,j]),Platform_p2p_deg=np.ptp(y[:,j]),
          dominant_resolved_input_Hz=spec['input_peak_hz'],phase_at_peak_deg=spec['phase_at_input_peak_deg'],coherence_at_peak=spec['coherence_at_input_peak'],matched_input=False)
        for band,energies in spec['bands'].items():
            vin=energies['input_variance'];vout=energies['output_variance']
            row.update({band+'_Base_rms_deg':np.sqrt(vin),band+'_Platform_rms_deg':np.sqrt(vout),band+'_output_input_ratio':np.sqrt(vout/vin) if vin>1e-15 else None})
        rows.append(row)
    return rows


def comparisons(A,datasets,out):
    metrics=[];arrays={};chains=[]
    for d in datasets:
        print('Compare',d['name'],flush=True);ns,t,masks=A.phases(d);mask=masks['full'];arrays[d['name']]={}
        for frame in ['documented_mechanical','common_C90']:
            a=A.angles(d,frame);x=a['B'];y=a['P'];arrays[d['name']][frame]=(t[mask],x[mask],y[mask])
            metrics+=window_values(A,t[mask],x[mask],y[mask],d['name'],frame,'full_actual')
            if not d['old']:
                m=mask & np.array([9<=r['phase_elapsed_s']<30 for r in d['track']]);metrics+=window_values(A,t[m],x[m],y[m],d['name'],frame,'prompted_9_30s')
            else:
                m=mask & (t<t[mask][0]+25);metrics+=window_values(A,t[m],x[m],y[m],d['name'],frame,'first25s')
        chains+=error_chain(A,d,out)
    A.csvsave(out/'historical_core_metrics.csv',metrics);A.csvsave(out/'attitude_error_decomposition.csv',chains)
    matched=[];gt,gx,gy=arrays['G1']['common_C90'];sel=(gt>=9)&(gt<30);targetx=gx[sel];tt=gt[sel];targetstd=targetx.std(axis=0)
    targetpsd=[A.spectrum(tt,targetx[:,j],targetx[:,j])[1]['input_psd'] for j in range(3)]
    for run,frames in arrays.items():
        if run=='G1':continue
        t,x,y=frames['common_C90'];candidates=[]
        for start in np.arange(t[0],t[-1]-20.9,.5):
            m=(t>=start)&(t<start+21)
            if m.sum()<700:continue
            rows=window_values(A,t[m],x[m],y[m],run,'common_C90','input_selected_21s');cost=[]
            for j,row in enumerate(rows):
                curve=A.spectrum(t[m],x[m,j],x[m,j])[1];band=(curve['f']>=.125)&(curve['f']<=3)
                p=curve['input_psd'][band];p=p/p.sum();q=targetpsd[j][band];q=q/q.sum();overlap=np.minimum(p,q).sum()
                ratio=np.std(x[m,j])/targetstd[j];c=abs(np.log(ratio))+1-overlap;cost.append(c);row.update(input_std_ratio_to_G1=ratio,input_PSD_overlap_to_G1=overlap,input_only_selection_cost=c)
            candidates.append((float(np.mean(cost)),rows))
        best=min(candidates,key=lambda c:c[0]);matched += [dict(row,selection='one joint RPY window, input only') for row in best[1]]
        for j in range(3):
            bestj=min(candidates,key=lambda c:c[1][j]['input_only_selection_cost'])[1][j]
            matched.append(dict(bestj,selection='axis-specific window, input only; not one common 3-axis trial'))
    A.csvsave(out/'input_matched_window_comparison.csv',matched)
    fig,axs=plt.subplots(3,2,figsize=(13,9))
    names=list(arrays)
    for j,axis in enumerate(AXES):
        rows=[next(r for r in metrics if r['run']==n and r['frame']=='common_C90' and r['window']=='full_actual' and r['axis']==axis) for n in names]
        k=np.arange(len(names));axs[j,0].bar(k-.18,[r['Base_demeaned_rms_deg'] for r in rows],.36,label='Base');axs[j,0].bar(k+.18,[r['Platform_demeaned_rms_deg'] for r in rows],.36,label='Platform')
        axs[j,0].set(ylabel=axis+' std deg',xticks=k,xticklabels=names)
        for run,frames in arrays.items():
            t,x,y=frames['common_C90'];_,spec=A.spectrum(t,x[:,j],y[:,j]);axs[j,1].semilogy(spec['f'],spec['output_psd'],label=run)
        axs[j,1].set(xlim=(.125,3),xlabel='Hz, random input; no imposed 1 Hz',ylabel=axis+' Platform PSD deg2/Hz')
    axs[0,0].legend();axs[0,1].legend(ncol=3)
    for ax in axs.flat:ax.grid(alpha=.3)
    fig.suptitle('Same C90 axis expression sensitivity comparison; manual inputs remain unequal');fig.tight_layout();fig.savefig(out/'history_common_axes.png',dpi=150);plt.close(fig)
    return metrics,matched,chains


def main():
    p=argparse.ArgumentParser();p.add_argument('--out',type=Path,required=True);args=p.parse_args();out=args.out.resolve();out.mkdir(parents=True,exist_ok=False)
    spec=importlib.util.spec_from_file_location('retained_g1_offline',PARTIAL/'run_pipeline.py');A=importlib.util.module_from_spec(spec);spec.loader.exec_module(A)
    source=A.load(PARTIAL/'computed/source_index.json');datasets=[A.get_data(r['name'],Path(r['path']),r['historical_original_force']) for r in source['runs']]
    stop=verify_stop(A,datasets[-1],out);metrics,matched,chains=comparisons(A,datasets,out)
    parent=A.read(SESSION/'control/parent_cycles.jsonl');details={r['command_seq']:r for r in datasets[-1]['details']}
    slow=[dict(command_seq=r['command_seq'],phase=details[r['command_seq']]['target_request']['phase'],compute_ms=(r['reference_end_ns']-r['reference_start_ns'])*1e-6,thread_CPU_ms=r['thread_cpu_duration_ns']*1e-6,publish_interval_ms=None if r['publish_interval_ns'] is None else r['publish_interval_ns']*1e-6) for r in parent if r['reference_end_ns']-r['reference_start_ns']>20e6]
    A.csvsave(out/'parent_long_frames.csv',slow)
    times=dict(rows=0,imu_future=0,joint_future=0,actuation_future=0,translation_input_after_state_stamp=0,translation_input_after_translation_stamp=0);offset=[]
    for s in A.read(SESSION/'estimator/estimator_state.jsonl'):
        stamp=s['state_stamp_ns'];times['rows']+=1
        times['imu_future']+=any(v>stamp for v in s['imu_source_ns'].values() if v is not None)
        for field,key in [('joint','joint_future'),('actuation','actuation_future')]:times[key]+=any(v>stamp for v in (s.get(field) or {}).get('axis_rx_ns',[]) if v is not None)
        g=s['base'].get('stage_g_translation')
        if g:
            sources=[v for v in g['input_source_ns'].values() if isinstance(v,int)]
            times['translation_input_after_state_stamp']+=any(v>stamp for v in sources);times['translation_input_after_translation_stamp']+=any(v>g['stamp_ns'] for v in sources);offset.append((g['stamp_ns']-stamp)*1e-6)
    times['translation_minus_state_stamp_ms']=dict(min=min(offset),max=max(offset));A.save(out/'source_time_check.json',times)
    params=[d['report']['plan']['attitude_parameters'] for d in datasets]
    A.save(out/'completion_summary.json',dict(stop=stop,run_count=len(datasets),metric_rows=len(metrics),historical_source_index=source,
       attitude_parameters_equal_all=all(p==params[0] for p in params),parent_long_frames=slow,controller_modified=False,
       raw_data_modified=False,analysis_hardware_write_count=0,prior_artifacts_preserved=str(PARTIAL),
       caveats=['primary no-shift errors; spectral/window resampling offline only','C90 is common expression, not re-calibration of historical hardware','FK not external pose truth','No closed-loop pure-attitude matched experiment is reconstructed']))
    print('COMPLETED',out,flush=True)


if __name__=='__main__':main()
