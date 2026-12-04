"""Offline H1 evaluation and event-by-event diagnostic replay of a recorded Dual Gyro trial."""
from argparse import ArgumentParser
from collections import Counter
import json
from pathlib import Path

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from scipy.signal import welch
from scipy.spatial.transform import Rotation, Slerp

import evaluate_formal_disturbance as v1


ROOT = Path(__file__).resolve().parents[4]
Z90 = Rotation.from_euler('z', 90, degrees=True)
BAND_ROWS = np.flatnonzero(v1.IN_BAND)
KEYS = ('A_original', 'A_repeat', 'B')
COLORS = dict(zip(KEYS, ('#7794ad', '#275a83', '#ad4736')))


def resolve(path):
    return (ROOT / path).resolve()


def matrices(rows, value):
    return Rotation.from_matrix(np.asarray([value(row) for row in rows]))


def read_trial(trial):
    folder = resolve(trial['directory'])
    active = {r['command_seq']:r for r in v1.read_rows(folder/'parent_reference_details.jsonl')
              if r['target_request']['phase']=='stabilize'}
    raw = {sensor:[] for sensor in v1.SENSORS}
    for r in v1.read_rows(folder/'raw_imu.jsonl'):
        raw[r['sensor']].append(r)
    first = next(iter(active.values()), None)
    if first is None:
        raise ValueError(f'{folder}: no active reference')
    epoch = first['target_request']['ns']
    return dict(folder=folder, active=active, raw=raw, epoch=epoch,
                plan=v1.read_json(folder/'motion_parent_configuration.json')['plan'],
                duration=v1.read_json(folder/'dual_imu_report.json')['stages'][-1]['elapsed_s'])


def orientation(context, sensor):
    t,q,_ = v1.stream(context['raw'][sensor], 'orientation_xyzw', 'orientation_covariance', context['epoch'])
    return t,q


def spectral_matrix(context, trial, mounts):
    """Rebuild the V1 rate grid. Cross spectra use the identical filtered samples."""
    grid = v1.time_grid(0., context['duration'], v1.P.rotation_grid_hz)
    plan = context['plan']
    capture = plan['imu_reference']['sample']
    r0 = Rotation.from_euler('xyz', plan['initial_pose_m_rad'][3:])
    w = []
    for sensor, frame in (('base', Rotation.identity()), ('platform', r0)):
        t,g,_ = v1.stream(context['raw'][sensor], 'gyro_rad_s', 'angular_velocity_covariance', context['epoch'])
        quiet = (t>=v1.P.bias_window_s[0]) & (t<v1.P.bias_window_s[1])
        bias = np.median(g[quiet], axis=0)
        world = v1.world_rate(grid, t, np.rad2deg(g-bias), *orientation(context,sensor),
                              frame*mounts[sensor], Rotation.from_quat(capture[sensor+'_q_xyzw']))
        w.append(v1.anti_alias(world))
    step = v1.P.rotation_grid_hz//v1.P.analysis_hz
    times, both = grid[::step],np.column_stack(w)[::step]
    start,end=trial['disturbance_s']
    s,count,_ = v1.welch_matrix(both[(times>=start)&(times<=end)])
    old = trial['frequency']['frequency_bins']
    # Reproduce the V1 spectra instead of silently introducing a different gate.
    np.testing.assert_equal(count,trial['frequency']['event_welch_segments'])
    np.testing.assert_allclose(np.diagonal(s[BAND_ROWS,:3,:3],axis1=1,axis2=2).real,[b['input_psd'] for b in old])
    np.testing.assert_allclose(np.diagonal(s[BAND_ROWS,3:,3:],axis1=1,axis2=2).real,[b['output_psd'] for b in old])
    return s


def frequency(s, trial):
    rows=[]
    for i, old in zip(BAND_ROWS,trial['frequency']['frequency_bins']):
        x = np.diag(s[i,:3,:3]).real
        y = np.diag(s[i,3:,3:]).real
        syx = s[i,3:,:3]
        with np.errstate(divide='ignore',invalid='ignore'):
            h = np.diag(syx)/x
            c2 = abs(syx)**2 / (y[:,None]*x[None,:])
        np.testing.assert_allclose(np.diag(c2),old['squared_coherence'],atol=1e-12)
        rows.append(dict(hz=old['hz'], valid=old['valid'], input_excited=old['excited'],
                         exclusions=old['exclusions'], input_psd=old['input_psd'], output_psd=old['output_psd'],
                         cross_spectrum_yy_xx_real=syx.real, cross_spectrum_yy_xx_imag=syx.imag,
                         pairwise_squared_coherence=np.clip(c2,0,1),
                         h1_real=h.real, h1_imag=h.imag, h1_gain=abs(h),
                         h1_principal_phase_deg=np.angle(h,deg=True), transmissibility=old['transmissibility']))
    return rows


def circular_difference(b, a):
    return float((b-a+180.)%360.-180.)


def compare_frequency(trials, spectra, a_key):
    rows=[]
    for a,b in zip(spectra[a_key],spectra['B']):
        pair=[]
        for k in range(3):
            if not a['valid'][k] or not b['valid'][k]:
                pair.append(None)
                continue
            pair.append(dict(
                h1=v1.improvement(a['h1_gain'][k],b['h1_gain'][k]),
                transmissibility=v1.improvement(a['transmissibility'][k],b['transmissibility'][k]),
                phase_A_deg=a['h1_principal_phase_deg'][k], phase_B_deg=b['h1_principal_phase_deg'][k],
                phase_B_minus_A_deg=circular_difference(b['h1_principal_phase_deg'][k],a['h1_principal_phase_deg'][k]),
                base_psd_B_over_A=b['input_psd'][k]/a['input_psd'][k]))
        rows.append(dict(hz=a['hz'],axis_comparisons=pair))
    ma=trials[a_key]['frequency']['mimo_output_rows_input_columns']
    mb=trials['B']['frequency']['mimo_output_rows_input_columns']
    shared=[]
    for a,b in zip(ma,mb):
        if a['status']==b['status']=='identified':
            shared.append(dict(hz=a['hz'],gain_A=a['gain'],gain_B=b['gain'],
                               phase_A_deg=a['phase_deg'],phase_B_deg=b['phase_deg'],
                               condition_A=a['condition'],condition_B=b['condition']))
    return dict(frequency_bins=rows,common_mimo=shared)


def feed_recorded_imu(estimate, row, stamp_from_ros):
    side = 'B' if row['sensor']=='base' else 'P'
    gyro = row['gyro_rad_s'] if row['angular_velocity_covariance'][0]>=0 else None
    q = row['orientation_xyzw'] if side=='B' and row['orientation_covariance'][0]>=0 else None
    if gyro is None and q is None:
        return
    now = row['receipt_ns']
    header = row['header_ns']
    try:
        source=stamp_from_ros(header,row['receiver_ros_ns'],now)
        estimate.imu(side,now,header,source,gyro,q)
    except ValueError:
        estimate.invalidate_imu(side,'invalid_imu_measurement_or_stamp')


def replay_b(context, rows):
    # Import the real estimator, never its ROS node or its execution entry point.
    from feedback import DualGyro, stamp_from_ros
    meta=v1.read_json(context['folder']/'ab_meta.json')
    estimate=DualGyro(meta['dual_gyro_calibration'],meta['dual_gyro_geometry'])
    times = [(r['receipt_ns'],'imu',r) for sensor in context['raw'].values() for r in sensor]
    times += [(r['now_ns'],'joint',r) for r in v1.read_rows(context['folder']/'dual_gyro_joint_input.jsonl')]
    times.sort(key=lambda item:item[0])
    qb0=context['plan']['imu_reference']['sample']['base_q_xyzw']
    anchors=[]
    base_unpredicted=[]
    replay_error=[]
    index=0
    for row in rows:
        recorded=row['attitude']['attitude_feedback']['estimate']
        now=recorded['consume_ns']
        while index<len(times) and times[index][0]<=now:
            stamp,kind,event=times[index]
            index+=1
            if kind=='imu':
                feed_recorded_imu(estimate,event,stamp_from_ros)
            else:
                estimate.joint(stamp,event['uart_cycle_sequence'],event['actual_positions_steps'],
                               event['per_axis_rx_done_monotonic_ns'],event['fault_codes'])
        again=estimate.estimate(now,qb0)
        if not again['valid'] or again['anchor_cycle']!=recorded['anchor_cycle'] or again['anchor_ns']!=recorded['anchor_ns']:
            raise ValueError(f'B replay disagrees on anchor at command {row["command_seq"]}')
        distance = (Rotation.from_matrix(again['r_wp'])*Rotation.from_matrix(recorded['r_wp']).inv()).magnitude()
        replay_error.append(np.rad2deg(distance))
        anchors.append(estimate.anchor['R'])
        mount=Rotation.from_matrix(estimate.mount['B'])
        base_unpredicted.append((mount*Rotation.from_quat(qb0).inv()*Rotation.from_quat(estimate.base_q[1])*mount.inv()).as_matrix())
    maximum = float(max(replay_error))
    if maximum > 1e-5:
        raise ValueError(f'B replay diverged by {maximum:.8f} deg')
    return Rotation.from_matrix(anchors),Rotation.from_matrix(base_unpredicted),dict(
        queries=len(rows),max_attitude_difference_deg=maximum,consumed_imu_and_joint_events=index)


def so3_error(reference, value):
    return (reference*value.inv()).as_rotvec(degrees=True)


def relative_angle(left, right):
    return (left*right.inv()).as_rotvec(degrees=True)


def interpolate(t, values, at):
    keep=np.r_[True,np.diff(t)>0]
    assert np.all(np.diff(t[keep])>0)
    t,values=t[keep],values[keep]
    good=v1.bracket_valid(t,at)
    out=np.full((len(at),values.shape[1]),np.nan)
    for i in range(values.shape[1]):
        out[good,i]=np.interp(at[good],t,values[:,i])
    return out


def stats(array):
    mask=np.isfinite(array).all(axis=1)
    v=array[mask]
    if len(v)==0:
        return dict(samples=0,mean_deg=None,rms_deg=None)
    return dict(samples=len(v),mean_deg=np.mean(v,axis=0),rms_deg=v1.rms(v),max_abs_deg=np.max(abs(v),axis=0))


def low_frequency(times, values, start, end):
    grid=v1.time_grid(start,end)
    y=interpolate(times,values,grid)
    result=stats(y)
    if len(y)<2*v1.P.analysis_hz or not np.isfinite(y).all():
        result['power_below_0_5_hz_deg2']=None
    else:
        f,psd=welch(y,fs=v1.P.analysis_hz,nperseg=len(y),axis=0,window='hann',detrend='constant')
        mask=(f>0)&(f<.5)
        result['power_below_0_5_hz_deg2']=psd[mask].sum(axis=0)*(f[1]-f[0])
    return result


def recovery_dwell(times, values, stop):
    grid=v1.time_grid(stop,stop+v1.P.recovery_horizon_s)
    samples=interpolate(times,values,grid)
    good=np.isfinite(samples).all(axis=1) & (np.linalg.norm(samples,axis=1)<=v1.P.recovery_threshold_deg)
    first=next((float(grid[i]-stop) for i,j in v1.consecutive(good)
                if (j-i-1)/v1.P.analysis_hz>=v1.P.recovery_dwell_s),None)
    return dict(first_dwell_s=first,observed_horizon_s=v1.P.recovery_horizon_s)


def attribution(context, trial):
    active=[r for r in context['active'].values() if r['attitude']['attitude_feedback']['used']=='dual_gyro']
    if not active:
        raise ValueError('B contains no active Dual Gyro references')
    anchors, base_unpredicted, validation=replay_b(context,active)
    plan=context['plan']
    cap=plan['imu_reference']['sample']
    qb0,qp0=(Rotation.from_quat(cap[f'{s}_q_xyzw']) for s in v1.SENSORS)
    r0=Rotation.from_euler('xyz',plan['initial_pose_m_rad'][3:])
    now=(np.array([r['target_request']['ns'] for r in active],dtype=np.int64)-context['epoch'])*1e-9
    qt,qb=orientation(context,'base')
    pt,qp=orientation(context,'platform')
    valid=v1.bracket_valid(qt,now)&v1.bracket_valid(pt,now)
    sample=now[valid]
    rows=[r for r,ok in zip(active,valid) if ok]
    nbase=Z90*qb0.inv()*Slerp(qt,Rotation.from_quat(qb))(sample)*Z90.inv()
    nplatform=r0*Z90*qp0.inv()*Slerp(pt,Rotation.from_quat(qp))(sample)*Z90.inv()
    def af(row):
        return row['attitude']['attitude_feedback']
    bbase=matrices(rows,lambda r:af(r)['estimate']['r_wb'])
    relative=matrices(rows,lambda r:af(r)['estimate']['r_bp'])
    wp=matrices(rows,lambda r:af(r)['used_r_wp'])
    if np.max((wp*(bbase*relative).inv()).magnitude())>1e-8:
        raise ValueError('used B platform attitude lost its shared Base/relative factorization')
    native=so3_error(r0,nplatform)
    anchor=so3_error(r0,nbase*anchors[valid])
    propagated=so3_error(r0,nbase*relative)
    fused=so3_error(r0,wp)
    ff=matrices(rows,lambda r:r['attitude']['feedforward_rotation_base'])
    np.testing.assert_allclose((ff*(bbase.inv()*r0).inv()).magnitude(),0.,atol=1e-8)
    original_base=(Z90*qb0.inv()*Rotation.from_quat([af(r)['legacy_imu']['base_q_xyzw'] for r in rows])*Z90.inv())
    original_ff=original_base.inv()*r0
    same_epoch_native_ff=nbase.inv()*r0
    err_parts=dict(anchor_relative_error_delta=anchor-native,
        gyro_propagation_error_delta=propagated-anchor,base_estimate_error_delta=fused-propagated)
    np.testing.assert_allclose(sum(err_parts.values()),fused-native,atol=1e-9)
    data=dict(native_platform_error=native,fused_platform_error=fused,fused_minus_native_error=fused-native,
        **err_parts,base_prediction_rotation=relative_angle(bbase,base_unpredicted[valid]),
        base_ff_relative_to_original=relative_angle(ff,original_ff),
        base_ff_relative_to_aligned_native=relative_angle(ff,same_epoch_native_ff),
        ladrc_residual=np.rad2deg([r['attitude']['ladrc_residual_rad'] for r in rows]))
    anchor_age=np.array([r['target_request']['ns']-af(r)['estimate']['anchor_ns'] for r in rows])*1e-6
    lag=np.array([r['target_request']['ns']-af(r)['legacy_imu']['sample_ns'] for r in rows])*1e-6
    start,end=trial['disturbance_s']
    bounds=dict(pre_event=(start-12,start-2),disturbance=(start,end),
                recovery_first_5s=(end,end+5),recovery_5_to_30s=(end+5,end+30),
                recovery_0_to_30s=(end,end+30))
    windows={}
    for key,(left,right) in bounds.items():
        windows[key]={term:low_frequency(sample,arr,left,right) for term,arr in data.items()}
    return dict(replay=validation, native_now_bracketed_samples=int(valid.sum()), missing_native_now_samples=int((~valid).sum()),
        native_legacy_lag_ms_p50_p95_max=np.percentile(lag,[50,95,100]),
        encoder_anchor_age_ms_p50_p95_max=np.percentile(anchor_age,[50,95,100]),
        same_time_recovery_dwell={key:recovery_dwell(sample,data[key],end)
                                  for key in ('native_platform_error','fused_platform_error')},
        windows_s=bounds,windows=windows,error_decomposition_axis_order=v1.AXES), (sample,data)


def plant_diagnostics(context, trial):
    plan=context['plan']
    r0=Rotation.from_euler('xyz',plan['initial_pose_m_rad'][3:])
    active=context['active']
    rows=[r for r in v1.read_rows(context['folder']/'tracking.jsonl')
          if r['phase']=='stabilize' and r['actual_pose_m_rad'] is not None]
    refs=[r for r in active.values() if r['attitude']['observer_updated']]
    cmd_time=(np.array([r['target_request']['ns'] for r in refs],dtype=np.int64)-context['epoch'])*1e-9
    fk_time=(np.array([max(r['feedback_rx_ns']) for r in rows],dtype=np.int64)-context['epoch'])*1e-9
    cmd=relative_angle(matrices(refs,lambda r:r['attitude']['command_rotation_base']),r0)
    ff=relative_angle(matrices(refs,lambda r:r['attitude']['feedforward_rotation_base']),r0)
    fk=relative_angle(Rotation.from_euler('xyz',[r['actual_pose_m_rad'][3:] for r in rows]),r0)
    start,end=trial['disturbance_s']
    grid=v1.time_grid(start,end)
    spectra,n,_=v1.welch_matrix(np.c_[interpolate(cmd_time,cmd,grid),interpolate(fk_time,fk,grid)])
    response=[]
    for i in BAND_ROWS:
        x=spectra[i,0,0].real
        y=spectra[i,3,3].real
        cross=spectra[i,3,0]
        coherent=abs(cross)**2/(x*y) if x*y>0 else np.nan
        response.append(dict(hz=v1.FREQUENCIES[i],command_to_fk_roll_h1_gain=abs(cross/x) if x>0 else None,
                        phase_deg=np.angle(cross,deg=True) if x>0 else None,squared_coherence=coherent))
    m=(cmd_time>=start)&(cmd_time<=end)
    sr=np.array([r['attitude']['ladrc_saturated_axes'] for r in refs])
    qt, qp = orientation(context,'platform')
    qp0 = Rotation.from_quat(plan['imu_reference']['sample']['platform_q_xyzw'])
    native = so3_error(r0,r0*Z90*qp0.inv()*Rotation.from_quat(qp)*Z90.inv())
    low_power = {label:low_frequency(qt,native,left,right) for label,(left,right) in
        dict(event=(start,end), recovery_first_5s=(end,end+5), recovery_0_to_30s=(end,end+30)).items()}
    tracking_error = so3_error(
        Rotation.from_euler('xyz',[r['target_pose_m_rad'][3:] for r in rows]),
        Rotation.from_euler('xyz',[r['actual_pose_m_rad'][3:] for r in rows]))
    fk_recovery=(fk_time>=end+5)&(fk_time<=end+30)
    return dict(roll_command_to_fk_event_only=response,event_welch_segments=n, event_ladrc_saturation_counts=sr[m].sum(axis=0),
        event_roll_target_deg=stats(cmd[m])['rms_deg'][0],event_roll_feedforward_deg=stats(ff[m])['rms_deg'][0],
        recovery_5_to_30s_target_fk_error=stats(tracking_error[fk_recovery]),
        native_platform_low_frequency=low_power,
        roll_limit_hits=int(sr[m,0].sum()), scope='command and FK are closed-loop signals; diagnostic association, not independent plant identification')


def plot_frequency(out, spectra, support):
    fig, axs=plt.subplots(3,3,figsize=(13,8),sharex=True,layout='constrained')
    names=('H1 gain (dB)','Principal phase (deg)','Squared coherence')
    for axis,name in enumerate(v1.AXES):
        for key in KEYS:
            rows=spectra[key]
            hz=np.array([r['hz'] for r in rows])
            gain=np.array([r['h1_gain'][axis] for r in rows])
            phase=np.array([r['h1_principal_phase_deg'][axis] for r in rows])
            c=np.array([r['pairwise_squared_coherence'][axis,axis] for r in rows])
            all_three=np.array([r['all_three_valid'][axis] for r in support])
            own=np.array([r['valid'][axis] for r in rows])
            with np.errstate(divide='ignore',invalid='ignore'):
                axs[axis,0].plot(hz,20*np.log10(gain),':',color=COLORS[key],alpha=.4)
                axs[axis,0].plot(hz[own],20*np.log10(gain[own]),'.',color=COLORS[key])
                axs[axis,0].plot(hz[all_three],20*np.log10(gain[all_three]),'o',mfc='none',color=COLORS[key])
            axs[axis,1].plot(hz[own],phase[own],'.',color=COLORS[key])
            axs[axis,1].plot(hz[all_three],phase[all_three],'o',mfc='none',color=COLORS[key])
            axs[axis,2].plot(hz,c,color=COLORS[key],label=key)
        axs[axis,0].set_ylabel(name.capitalize())
        axs[axis,1].set_ylim(-185,185)
        axs[axis,2].set_ylim(-.03,1.05)
        axs[axis,2].axhline(v1.P.minimum_squared_coherence,color='.5',ls='--',lw=.8)
        for ax in axs[axis]: ax.grid(alpha=.25)
    for k,name in enumerate(names): axs[0,k].set_title(name)
    for ax in axs[-1]: ax.set_xlabel('Frequency (Hz)')
    axs[0,2].legend(fontsize=8)
    fig.suptitle('Native gyro response | dot: valid within trial · open circle: valid in all three')
    fig.savefig(out/'h1_gain_phase_coherence.png',dpi=155)
    plt.close(fig)


def plot_attribution(out, series, trial):
    time,data=series
    start,end=trial['disturbance_s']
    fig,axs=plt.subplots(3,1,figsize=(11,8),sharex=True,layout='constrained')
    for field,label in [('native_platform_error','Native Platform'),('fused_platform_error','B fused feedback')]:
        axs[0].plot(time-end,data[field][:,2],label=label,lw=1)
    for field,label in [('anchor_relative_error_delta','FK anchor substitution'),
                        ('gyro_propagation_error_delta','Relative gyro propagation'),
                        ('base_estimate_error_delta','Base estimate substitution')]:
        axs[1].plot(time-end,data[field][:,2],label=label,lw=1)
    for field,label in [('base_ff_relative_to_original','B FF relative to native legacy FF'),
                        ('base_ff_relative_to_aligned_native','B FF relative to aligned native FF')]:
        axs[2].plot(time-end,data[field][:,0],label=label,lw=1)
    for ax,y in zip(axs,('Platform yaw error (°)','Yaw error contribution (°)','Roll feedforward difference (°)')):
        ax.set_ylabel(y)
        ax.axvspan(start-end,0,color='.75',alpha=.25)
        ax.set_xlim(start-end-6,30)
        ax.grid(alpha=.25)
        ax.legend(loc='upper right',fontsize=8)
    axs[-1].set_xlabel('Time from end of B disturbance (s)')
    axs[0].set_title('B measurement-space decomposition | no plant simulation')
    fig.savefig(out/'yaw_recovery_roll_feedforward.png',dpi=155)
    plt.close(fig)


def main():
    parser=ArgumentParser(description=__doc__)
    parser.add_argument('--v1',type=Path,required=True)
    parser.add_argument('--out',type=Path,required=True)
    args=parser.parse_args()
    previous=v1.read_json(args.v1)
    if previous['protocol']['version']!=v1.P.version:
        parser.error('expected unchanged V1 result')
    trials=previous['trials']
    if any(args.out.resolve().is_relative_to(resolve(t['directory'])) for t in trials.values()):
        parser.error('output must be outside the raw trial directories')
    mounts={s:Rotation.from_matrix(previous['calibration_rotations'][s]) for s in v1.SENSORS}
    spectra={}
    plant={}
    for key in KEYS:
        context=read_trial(trials[key])
        spectra[key]=frequency(spectral_matrix(context,trials[key],mounts),trials[key])
        plant[key]=plant_diagnostics(context,trials[key])
        if key=='B':
            root,series=attribution(context,trials[key])
    comparisons={key:compare_frequency(trials,spectra,key) for key in KEYS[:2]}
    support=[dict(hz=rows[0]['hz'],all_three_valid=np.all([v['valid'] for v in rows],axis=0))
             for rows in zip(*(spectra[key] for key in KEYS))]
    preserved={k:{field:trials[k][field] for field in ('directory','disturbance_s','time_domain',
                                                     'legacy_native_z90','active_feedback_selected')}
               for k in KEYS}
    mimo={k:{field:trials[k]['frequency'][field] for field in
            ('event_welch_segments','mimo_output_rows_input_columns')} for k in KEYS}
    result=dict(version='manual-disturbance-v2',source_v1=str(args.v1.resolve()),hardware_write_count=0,
        cross_spectrum_convention='row output Y, column input X; mean Y times conj(X); H1 diagonal := Syx / Sxx',
        phase_convention='principal degrees; positive is lead under SciPy csd(x,y) convention; not an equivalent delay',
        trials=preserved,cross_spectra=spectra,comparisons=comparisons,all_three_support=support,mimo_by_trial=mimo,
        b_attribution=root,closed_loop_command_fk_diagnostics=plant)
    args.out.mkdir(parents=True,exist_ok=False)
    with (args.out/'metrics.json').open('x') as f:
        json.dump(v1.clean(result),f,indent=2,allow_nan=False)
        f.write('\n')
    plot_frequency(args.out,spectra,support)
    plot_attribution(args.out,series,trials['B'])
    print(json.dumps(v1.clean(dict(replay=root['replay'],all_three={
        axis:[v['hz'] for v in support if v['all_three_valid'][k]] for k,axis in enumerate(v1.AXES)},
        output_dir=str(args.out.resolve()),hardware_write_count=0)),indent=2))


if __name__=='__main__':
    main()
