"""Exploratory system comparison on recorded A, A-repeat, and B using common input PSD."""
from argparse import ArgumentParser
import json
from pathlib import Path

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial.transform import Rotation

import evaluate_formal_disturbance as v1
import evaluate_formal_disturbance_v2 as v2
from evaluate_fk_anchor_ablation import native_recovery

KEYS=v2.KEYS


def system_inputs(trial,context,mounts,bins):
    plan=context['plan']
    captures=plan['imu_reference']['sample']
    times=v1.time_grid(0.,context['duration'],v1.P.rotation_grid_hz)
    worlds=[]
    r0=Rotation.from_euler('xyz',plan['initial_pose_m_rad'][3:])
    for side,birth in (('base',Rotation.identity()),('platform',r0)):
        t,g,_=v1.stream(context['raw'][side],'gyro_rad_s','angular_velocity_covariance',context['epoch'])
        quiet=(t>=2.)&(t<4.)
        rate=np.rad2deg(g-np.median(g[quiet],axis=0))
        q0=Rotation.from_quat(captures[side+'_q_xyzw'])
        w=v1.world_rate(times,t,rate,*v2.orientation(context,side),birth*mounts[side],q0)
        worlds.append(v1.anti_alias(w))
    start,end=trial['disturbance_s']
    stride=v1.P.rotation_grid_hz//v1.P.analysis_hz
    t=times[::stride]
    mask=(t>=start)&(t<=end)
    rates=np.column_stack(worlds)[::stride][mask]
    t=t[mask]
    observed=np.isfinite(rates).all(axis=1)
    s,count,_=v1.welch_matrix(rates)
    old=np.array([r['input_psd'] for r in bins])
    np.testing.assert_allclose(np.diagonal(s[v2.BAND_ROWS,:3,:3].real,axis1=1,axis2=2),old)
    bt,bq=v2.orientation(context,'base')
    q=Rotation.from_quat(bq)
    pre=q[(bt>=start-5)&(bt<start-1)].mean()
    c=mounts['base']
    q0=Rotation.from_quat(captures['base_q_xyzw'])
    world_pre=c*q0.inv()*pre*c.inv()
    angle=v1.resampler(bt,bq,lambda r:(c*q0.inv()*r*c.inv()*world_pre.inv()).as_rotvec(degrees=True))
    v=angle(t)
    keep=np.isfinite(v).all(axis=1)&observed
    return dict(duration_s=end-start,world_base_angle_rms_deg=v1.rms(v[keep]),
        world_base_angle_peak_deg=np.max(abs(v[keep]),axis=0),
        world_base_rate_rms_deg_s=v1.rms(rates[observed,:3]),
        world_base_rate_peak_deg_s=np.max(abs(rates[observed,:3]),axis=0),
        rate_psd_hz=v1.FREQUENCIES,input_psd=np.diagonal(s[:,:3,:3].real,axis1=1,axis2=2),
        full_valid_rate_samples=int(observed.sum()),welch_segments=count), (t,rates)


def strata(context,trace,quiet_psd):
    t,rates=trace
    raw=[r for r in v1.read_rows(context['folder']/'tracking.jsonl') if r['phase']=='stabilize']
    saturated=np.array([any(r['absolute_force_limited_axes']) for r in raw])
    clipped=np.array([any(context['active'].get(r['command_seq'],{}).get('attitude',{}).get('ladrc_saturated_axes',[])) for r in raw])
    times=np.array([r['target_timestamp_ns']-context['epoch'] for r in raw])*1e-9
    n=v1.P.welch_segment_samples
    half=v1.P.welch_overlap_samples
    groups={}
    for j in range(0,len(t)-n+1,n-half):
        x=rates[j:j+n]
        if not np.isfinite(x).all():
            continue
        selected=(times>=t[j])&(times<=t[j+n-1])
        if not selected.any():
            continue
        rms=np.sqrt(np.mean(np.sum(x[:,:3]**2,axis=1)))
        band='<5' if rms<5 else '5–15' if rms<15 else '>=15'
        key=band+('_force_clipped' if saturated[selected].any() else '_force_unclipped')
        info=groups.setdefault(key,dict(segments=0,with_ladrc_clip=0,segment_spectra=[]))
        info['segments']+=1
        info['with_ladrc_clip']+=int(clipped[selected].any())
        info['segment_spectra'].append(v1.welch_matrix(x)[0][v2.BAND_ROWS])
    for info in groups.values():
        m=np.mean(info.pop('segment_spectra'),axis=0)
        sx=np.diagonal(m[:,:3,:3].real,axis1=1,axis2=2)
        sy=np.diagonal(m[:,3:,3:].real,axis1=1,axis2=2)
        cross=np.diagonal(m[:,3:,:3],axis1=1,axis2=2)
        with np.errstate(invalid='ignore',divide='ignore'):
            coh=abs(cross)**2/(sx*sy)
            h=abs(cross/sx)
        floor=np.maximum(v1.P.minimum_input_noise_ratio*quiet_psd,v1.P.minimum_input_peak_fraction*sx.max(axis=0))
        ok=(coh>=v1.P.minimum_squared_coherence)&(sx>=floor)&(sx>0)&(info['segments']>=v1.P.minimum_siso_segments)
        info.update(status='available' if ok.any() else 'INSUFFICIENT_SHARED_EVIDENCE',
                    h1_gain=np.where(ok,h,np.nan),valid=ok)
    return dict(force_target_clipped_cycles=int(saturated.sum()),ladrc_clipped_cycles=int(clipped.sum()),
                stabilization_cycles=len(raw),
                by_base_vector_rms_deg_s=groups,
                scope='Overlapping Welch windows and very few trials; inspect coverage and keep clipping strata separate. No between-trial inference from strata.')


def standardize(v2_data,v1_data,keys):
    rows=[v2_data['cross_spectra'][key] for key in keys]
    hz=np.array([r['hz'] for r in rows[0]])
    valid=np.all([[r['valid'] for r in trial] for trial in rows],axis=0)
    reference=np.mean([[r['input_psd'] for r in trial] for trial in rows],axis=0)
    siso={}
    for key,trial in zip(keys,rows):
        h=np.array([r['h1_gain'] for r in trial])
        axis=[]
        for k in range(3):
            use=valid[:,k]
            axis.append(float(np.sqrt(np.dot(h[use,k]**2,reference[use,k])/reference[use,k].sum()))
                        if use.sum()>=v1.P.minimum_axis_summary_bins else None)
        aggregate=(float(np.sqrt(np.sum(h[valid]**2*reference[valid])/reference[valid].sum())) if valid.any() else None)
        siso[key]=dict(axis_standardized_gain=axis,pooled_available_cells=aggregate,
                       all_axes_meet_minimum_support=all(value is not None for value in axis))
    matrices=[v1_data['trials'][key]['frequency']['mimo_output_rows_input_columns'] for key in keys]
    shared=[i for i,m in enumerate(zip(*matrices)) if all(x['status']=='identified' for x in m)]
    mimo={}
    for key,trial in zip(keys,matrices):
        if not shared:
            mimo[key]=None
            continue
        df=v1.FREQUENCIES[1]-v1.FREQUENCIES[0]
        power=np.array([np.asarray(trial[i]['gain'])**2@reference[i] for i in shared]).sum(0)*df
        input_power=reference[shared].sum(0)*df
        mimo[key]=dict(output_power_by_axis=power,input_power_by_axis=input_power,
                       total_gain=float(np.sqrt(power.sum()/input_power.sum())))
    return dict(common_hz_by_axis={n:hz[valid[:,k]] for k,n in enumerate(v1.AXES)},
                frequency_hz=hz,reference_input_psd_by_axis=reference,
                standardized_h1=siso,common_mimo_hz=hz[shared],standardized_mimo=mimo,
                convention='Same arithmetic mean input PSD and support for every trial in comparison. MIMO uses diagonal common PSD (uncorrelated reference axes); pooled SISO is labeled partial if any axis lacks two bins.')


def common_strata(trials):
    summary={}
    for a in KEYS[:2]:
        left=trials[a]['stratification']['by_base_vector_rms_deg_s']
        right=trials['B']['stratification']['by_base_vector_rms_deg_s']
        joint={}
        for key in sorted(left.keys()&right.keys()):
            valid=left[key]['valid']&right[key]['valid']
            joint[key]=dict(common_hz_by_axis={n:v1.FREQUENCIES[v2.BAND_ROWS][valid[:,i]]
                for i,n in enumerate(v1.AXES)},status='available' if valid.any() else 'INSUFFICIENT_SHARED_EVIDENCE')
        summary[a]=joint
    return summary


def compare_to_b(measurements):
    def change(a,b):
        if a is None or b is None or min(a,b)<=0:
            return None
        return dict(gain_change_percent=100*(b/a-1),gain_change_db=20*np.log10(b/a))

    return {key:[change(a,b) for a,b in zip(score['axis_standardized_gain'],
                                           measurements['B']['axis_standardized_gain'])]
            for key,score in measurements.items() if key!='B'}


def plot_common_h1(out, cross_spectra, common):
    fig,axs=plt.subplots(2,3,figsize=(12,6),layout='constrained',sharex=True)
    for axis,name in enumerate(v1.AXES):
        shared=common['common_hz_by_axis'][name]
        for key in KEYS:
            rows=cross_spectra[key]
            freq=np.array([r['hz'] for r in rows])
            use=np.isin(freq,shared)
            for row,field in enumerate(('h1_gain','h1_principal_phase_deg')):
                value=np.array([r[field][axis] for r in rows],dtype=float)
                axs[row,axis].plot(freq,np.where(use,value,np.nan),'.-',ms=5,
                                   color=v2.COLORS[key],label=key)
                if row==1:
                    axs[row,axis].set_xlabel('Frequency (Hz)')
        axs[0,axis].set_title(name.capitalize())
        axs[0,axis].set_xlim(.4,5.1)
        axs[1,axis].set_ylim(-185,185)
        if len(shared)<v1.P.minimum_axis_summary_bins:
            axs[0,axis].text(.05,.95,f'Shared bins: {len(shared)}',transform=axs[0,axis].transAxes,va='top')
        for ax in axs[:,axis]:
            ax.grid(alpha=.25)
    axs[0,0].set_ylabel('H1 gain')
    axs[1,0].set_ylabel('Principal phase (°)')
    axs[0,1].legend()
    fig.savefig(out/'common_h1_gain_phase.png',dpi=155)
    plt.close(fig)


def main():
    p=ArgumentParser(description=__doc__)
    p.add_argument('--v1',type=Path,required=True)
    p.add_argument('--v2',type=Path,required=True)
    p.add_argument('--out',type=Path,required=True)
    a=p.parse_args()
    r1=v1.read_json(a.v1);r2=v1.read_json(a.v2)
    mounts={s:Rotation.from_matrix(r1['calibration_rotations'][s]) for s in v1.SENSORS}
    data={};curves={}
    for key in KEYS:
        trial=r2['trials'][key]
        context=v2.read_trial(trial)
        inputs,trace=system_inputs(trial,context,mounts,r2['cross_spectra'][key])
        rec,(t,error)=native_recovery(trial)
        norm=np.linalg.norm(inputs['world_base_angle_rms_deg'])
        error_norm=np.linalg.norm(error,axis=1)
        normalized=error_norm/norm
        covered=np.isfinite(error).all()
        rec.update(absolute_error_integral_deg_s=np.trapz(abs(error),t,axis=0) if covered else None,
                   squared_error_integral_deg2_s=np.trapz(error**2,t,axis=0) if covered else None,
                   so3_error_integral_deg_s=np.trapz(error_norm,t) if covered else None,
                   normalized_so3_error_integral_s=np.trapz(normalized,t) if covered else None)
        q=dict(elapsed_s=t,native_platform_error_norm_deg=error_norm,
               normalized_error_by_event_base_vector_rms=normalized)
        bins=r1['trials'][key]['frequency']['frequency_bins']
        quiet=np.array([row['quiet_input_psd'] for row in bins],dtype=float)
        data[key]=dict(inputs=inputs,native_platform_recovery=rec,
                       stratification=strata(context,trace,quiet),recovery_curve=q,
                       cross_spectra=r2['cross_spectra'][key],
                       mimo=r1['trials'][key]['frequency']['mimo_output_rows_input_columns'])
        curves[key]=q
    combined=dict(hardware_write_count=0,feedback_used={key:r1['trials'][key]['active_feedback_selected'] for key in KEYS},
        scope='Physical runs exploratory only; measured output is native Platform in every trial. V4 not run in any physical run.',
        trials=data,common_amplitude_and_force_clip_strata=common_strata(data),common_reference={
            'three_trials':standardize(r2,r1,KEYS),
            'original_A_vs_B':standardize(r2,r1,('A_original','B')),
            'repeat_A_vs_B':standardize(r2,r1,('A_repeat','B'))})
    for subset in combined['common_reference'].values():
        subset['axis_gain_change_B_relative_to_each_A']=compare_to_b(subset['standardized_h1'])
    a.out.mkdir(parents=True,exist_ok=False)
    (a.out/'system_metrics.json').write_text(json.dumps(v1.clean(combined),allow_nan=False,indent=2)+'\n')
    plot_common_h1(a.out,r2['cross_spectra'],combined['common_reference']['three_trials'])
    fig,axs=plt.subplots(1,2,figsize=(11,4.3),layout='constrained')
    for key,trace in curves.items():
        for ax,field in zip(axs,('native_platform_error_norm_deg','normalized_error_by_event_base_vector_rms')):
            ax.plot(trace['elapsed_s'],trace[field],label=key,color=v2.COLORS[key],lw=1)
            ax.set_xlabel('Time since actual disturbance stop (s)')
            ax.grid(alpha=.25)
    axs[0].set_ylabel('Native Platform error norm (deg)')
    axs[1].set_ylabel('Platform error / Base event RMS')
    axs[0].legend()
    fig.savefig(a.out/'native_recovery_normalized.png',dpi=155)
    plt.close(fig)
    print(json.dumps(v1.clean({key:{'siso':obj['standardized_h1'],'mimo':obj['standardized_mimo']}
         for key,obj in combined['common_reference'].items()}),indent=2))


if __name__=='__main__':
    main()
