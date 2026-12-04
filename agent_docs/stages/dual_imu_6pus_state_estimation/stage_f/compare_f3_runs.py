"""Read-only F3 comparison after the retained E1/review analyzers have run.

No ROS imports, no hardware API. All metrics retain the original time axis.
Common-axis angles are recorded mechanical-frame SO(3) increments from E1,
not untransformed manufacturer Euler angles. Spectra are descriptive for
correlated manual inputs, not identified independent-axis transfer functions.
"""
import argparse
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from scipy.signal import periodogram, welch, csd, lombscargle
from scipy.spatial.transform import Rotation

AXES = ['Roll', 'Pitch', 'Yaw']
BANDS = [(0.1, 0.5), (0.5, 0.8), (0.8, 1.2), (1.2, 2.), (2., 5.)]


def read(path):
    with Path(path).open() as f:
        return [json.loads(line) for line in f if line.strip()]


def load(path):
    return json.loads(Path(path).read_text())


def clean(x):
    if isinstance(x, dict): return {k: clean(v) for k, v in x.items()}
    if isinstance(x, (list, tuple, np.ndarray)): return [clean(v) for v in x]
    if isinstance(x, np.generic): return clean(x.item())
    if isinstance(x, float) and not np.isfinite(x): return None
    return x


def save(path, value):
    with Path(path).open('x') as f: json.dump(clean(value), f, indent=2, ensure_ascii=False, allow_nan=False)


def csv_save(path, rows):
    with Path(path).open('x', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(dict.fromkeys(k for r in rows for k in r)))
        w.writeheader(); w.writerows([clean(r) for r in rows])


def rms(x): return np.sqrt(np.mean(np.asarray(x)**2, axis=0))


def power(f, p, low, high):
    return float(np.sum(p[(f >= low)&(f < high)])*(f[1]-f[0]))


def spectral(t, x, y, baseline_t, baseline):
    # 50Hz offline interpolation; do not interpolate through an unrecorded gap.
    if max(np.diff(t)) > .04: raise ValueError('spectral interval has >40ms gap; cannot silently fill')
    grid = np.arange(t[0], t[-1], .02)
    xx, yy = np.interp(grid, t, x), np.interp(grid, t, y)
    f, px = periodogram(xx, fs=50, window='hann', detrend='constant')
    _, py = periodogram(yy, fs=50, window='hann', detrend='constant')
    bg = np.arange(baseline_t[0], baseline_t[-1], .02)
    fb, pb = periodogram(np.interp(bg, baseline_t, baseline), fs=50, window='hann', detrend='constant')
    band_x, band_y, band_b = power(f, px, .8, 1.2), power(f, py, .8, 1.2), power(fb, pb, .8, 1.2)
    fw, pxx = welch(xx, fs=50, window='hann', nperseg=400, noverlap=200, detrend='constant')
    _, pyy = welch(yy, fs=50, window='hann', nperseg=400, noverlap=200, detrend='constant')
    _, pxy = csd(xx, yy, fs=50, window='hann', nperseg=400, noverlap=200, detrend='constant')
    j = np.argmin(abs(fw-1.)); h = pxy[j]/pxx[j]
    coh = float(np.clip(abs(pxy[j])**2/(pxx[j]*pyy[j]), 0, 1))
    peak = np.flatnonzero((f >= .1)&(f <= 5.))
    result = dict(input_pose_peak_hz=float(f[peak[np.argmax(px[peak])]]),
        output_pose_peak_hz=float(f[peak[np.argmax(py[peak])]]),
        periodogram_resolution_hz=float(f[1]-f[0]),
        input_08_12Hz_rms_deg=np.sqrt(band_x), output_08_12Hz_rms_deg=np.sqrt(band_y),
        gain_08_12Hz_rms=np.sqrt(band_y/band_x),
        input_08_12Hz_fraction_of_01_5Hz=band_x/max(power(f, px, .1, 5.), 1e-30),
        input_08_12Hz_to_baseline_power=band_x/max(band_b, 1e-30),
        apparent_H1_1Hz_gain=float(abs(h)), phase_output_minus_input_1Hz_deg=float(np.rad2deg(np.angle(h))),
        coherence_1Hz=coh, cross_spectral_frequency_hz=float(fw[j]),
        welch_resolution_hz=float(fw[1]-fw[0]), welch_segments=1+(len(xx)-400)//200,
        phase_reliability='limited coherence: do not interpret phase as delay' if coh < .6 else 'apparent mixed-input phase only; not identified delay')
    return result, (f, px, py), grid


def integrity(rawdir, epoch, calibration):
    result = {}; gyro_t = []; gyro = []
    for name in ['base_imu', 'platform_imu', 'joint_feedback']:
        stamps=[];seq=[];headers=[];norms=[];cycles=[];channel={k:0 for k in ['orientation','angular_velocity','linear_acceleration']}
        force_invalid=0;fault_rows=0;n=0
        with (rawdir/(name+'.jsonl')).open() as f:
            for line in f:
                r=json.loads(line);n+=1;stamps.append(r['monotonic_ns']);seq.append(r['sequence']);headers.append(r['ros_header_ns'])
                if name.endswith('imu'):
                    for key in channel:
                        channel[key]+=bool(r['derived']['channels'][key]['valid'])
                    q=np.array([r['raw']['orientation'][k] for k in 'xyzw']);norms.append(float(np.linalg.norm(q)))
                    if name=='base_imu' and r['derived']['channels']['angular_velocity']['valid']:
                        tt=(r['monotonic_ns']-epoch)*1e-9
                        if 9. <= tt <= 30.:
                            gyro_t.append(tt);gyro.append([r['raw']['angular_velocity'][k] for k in 'xyz'])
                else:
                    force_invalid+=not all(r['raw']['force_valid']);fault_rows+=any(r['raw']['fault_codes'])
                    cycles.append(r['raw']['uart_cycle_sequence'])
        s=np.array(stamps, np.int64);ds=np.diff(s)*1e-6
        active=(s[:-1] >= epoch+8_000_000_000)&(s[1:] <= epoch+33_000_000_000)
        result[name]=dict(rows=n, sequence_discontinuities=int(np.sum(np.diff(seq)!=1)),
            nonincreasing_callback_stamps=int(np.sum(np.diff(s)<=0)),
            nonincreasing_header_stamps=int(np.sum(np.diff(headers)<=0)),
            callback_span_s=float((s[-1]-s[0])*1e-9), observed_callback_hz=float((n-1)*1e9/(s[-1]-s[0])),
            active_max_callback_gap_ms=float(max(ds[active])), active_callback_gaps_over40ms=int(sum(ds[active]>40)),
            valid_channels=channel if name.endswith('imu') else None,
            quaternion_norm_range=[min(norms),max(norms)] if norms else None,
            force_invalid_rows=force_invalid if name=='joint_feedback' else None,
            motor_fault_rows=fault_rows if name=='joint_feedback' else None,
            position_validity='UNAVAILABLE: publisher has no position_valid field' if name=='joint_feedback' else None)
        if cycles:
            result[name].update(source_UART_cycle_first=cycles[0],source_UART_cycle_last=cycles[-1],
                source_UART_cycle_discontinuities=int(sum(np.diff(cycles)!=1)),
                active_source_UART_cycle_discontinuities=int(sum(np.diff(cycles)[active]!=1)))
    gt=np.array(gyro_t);C=np.array(calibration['C_B_IB']);bias=np.array(calibration['biases']['gyro_bias_B'])
    gg=(np.array(gyro)-bias)@C.T
    freq=np.arange(1/(gt[-1]-gt[0]),5.,1/(gt[-1]-gt[0]));freq=freq[freq>=.1]
    ps=np.array([lombscargle(gt-gt[0],gg[:,i]-np.mean(gg[:,i]),2*np.pi*freq) for i in range(3)])
    result['base_gyro_measured_spectrum']=dict(vector_power_peak_hz=float(freq[np.argmax(ps.sum(axis=0))]),
        axis_peak_hz=[float(freq[np.argmax(x)]) for x in ps],
        window_s=[float(gt[0]),float(gt[-1])], method='Lomb-Scargle on irregular local RX timestamps, calibrated B gyro; search 0.1..5Hz')
    return result, (freq, ps)


def frame_check(calibration, R0):
    Cb=np.array(calibration['C_B_IB']);Cp=np.array(calibration['C_P_IP'])
    known=Rotation.from_euler('xyz',[.13,-.21,.17]).as_matrix()
    qb0=Rotation.from_euler('xyz',[.22,.11,-.33]).as_matrix();qp0=Rotation.from_euler('xyz',[-.1,.2,.4]).as_matrix()
    qb=qb0@Cb.T@known@Cb
    qp=qp0@Cp.T@R0.T@known@R0@Cp
    rb=Cb@qb0.T@qb@Cb.T;rp=R0@Cp@qp0.T@qp@Cp.T@R0.T
    assert np.allclose(rb,known,atol=1e-12) and np.allclose(rp,known,atol=1e-12)
    return dict(C_B_IB=Cb,C_P_IP=Cp,l_B_m=calibration['l_B_m'],l_P_m=calibration['l_P_m'],
        C_B_IB_det=np.linalg.det(Cb),C_P_IP_det=np.linalg.det(Cp),
        mount_rotation_orthogonal_max_error=max(np.max(abs(Cb@Cb.T-np.eye(3))),np.max(abs(Cp@Cp.T-np.eye(3)))),
        common_rigid_rotation_synthetic_max_error=max(np.max(abs(rb-known)),np.max(abs(rp-known))),
        convention='T_A_C maps C into A; W is each run initial B; R0=initial mechanical R_BP',
        base_increment='C_B_IB Q_B0^T Q_B(t) C_B_IB^T',
        platform_world_increment='R0 C_P_IP Q_P0^T Q_P(t) C_P_IP^T R0^T',
        note='verifies existing mathematical convention, not a new physical calibration; no optimized time shift')


def acceleration_spectrum(session, epoch, label):
    tt=[];aa=[];quality={};world_valid=0
    with (session/'estimator/estimator_state.jsonl').open() as f:
        for line in f:
            r=json.loads(line);t=(r['state_stamp_ns']-epoch)*1e-9
            if 8.<=t<=33.:
                quality[r['quality']]=quality.get(r['quality'],0)+1
                world_valid+=bool(r['world_translation_valid'])
            if 9.<=t<=30.:tt.append(t);aa.append(r['base']['a_W'])
    t=np.array(tt);a=np.array(aa);grid=np.arange(t[0],t[-1],.005)
    fs,p=periodogram(np.array([np.interp(grid,t,a[:,i]) for i in range(3)]),fs=200,window='hann',detrend='constant',axis=-1)
    mask=(fs>=.1)&(fs<5.);near=(fs>=.8)&(fs<1.2);rows=[]
    for i,axis in enumerate('XYZ'):
        rows.append(dict(run=label,axis=axis,model_acceleration_peak_hz=float(fs[mask][np.argmax(p[i,mask])]),
            fraction_08_12_of_01_5=float(p[i,near].sum()/p[i,mask].sum()),
            source='recorded Base a_W after gravity/lever-arm model; not independent mechanical-origin acceleration truth'))
    meta=dict(quality_six_dof=quality,world_translation_valid_six_dof_frames=world_valid,
        model_acceleration_vector_peak_hz=float(fs[mask][np.argmax(p[:,mask].sum(axis=0))]))
    return rows,meta,(fs,p)


def analyze(out):
    manifest=load(out/'manifest.json');runs=[];axis_rows=[];run_rows=[];execution=[];bands=[];xyz_rows=[];acc_rows=[]
    for item in manifest['runs']:
        label=item['label'];session=Path(item['session']);report=load(session/'experiment_report.json');request=load(session/'request.json')
        generic=load(Path(item['e1_analysis'])/'summary.json');review=load(Path(item['review_analysis'])/'review.json')
        with (Path(item['e1_analysis'])/'timeline.csv').open() as f:timeline=list(csv.DictReader(f))
        native=read(session/'control/tracking.jsonl');details=read(session/'control/parent_reference_details.jsonl');byseq={r['command_seq']:r for r in details}
        epoch=int(next(r['ns'] for r in timeline if r['mode']=='legacy_attitude'))
        full=[r for r in timeline if r['mode']=='six_dof'];baseline=[r for r in timeline if r['mode']=='legacy_attitude']
        t=np.array([float(r['stabilize_s']) for r in full]);bt=np.array([float(r['stabilize_s']) for r in baseline])
        x=np.array([[float(r['base_rotvec_'+str(i+1)])*180/np.pi for i in range(3)] for r in full])
        y=np.array([[float(r['platform_rotvec_'+str(i+1)])*180/np.pi for i in range(3)] for r in full])
        xe=Rotation.from_rotvec(np.deg2rad(x)).as_euler('xyz',degrees=True)
        ye=Rotation.from_rotvec(np.deg2rad(y)).as_euler('xyz',degrees=True)
        bx=np.array([[float(r['base_rotvec_'+str(i+1)])*180/np.pi for i in range(3)] for r in baseline])
        assert np.allclose(rms(x),generic['windows']['six_dof']['base_rotation_rms_deg'])
        assert np.allclose(rms(y),generic['windows']['six_dof']['platform_rotation_rms_deg'])
        active=(t>=9.)&(t<=30.);curves=[];arows=[]
        for i,axis in enumerate(AXES):
            sp,curve,grid=spectral(t[active],x[active,i],y[active,i],bt,bx[:,i]);curves.append(curve)
            row=dict(run=label,axis=axis,base_rms_deg=float(rms(x[:,i])),platform_rms_deg=float(rms(y[:,i])),
                attenuation_percent=float(100*(1-rms(y[:,i])/rms(x[:,i]))),
                base_peak_to_peak_deg=float(np.ptp(x[:,i])),platform_peak_to_peak_deg=float(np.ptp(y[:,i])),
                base_max_abs_deg=float(max(abs(x[:,i]))),platform_max_abs_deg=float(max(abs(y[:,i]))),
                base_mean_deg=float(np.mean(x[:,i])),platform_mean_deg=float(np.mean(y[:,i])),
                base_AC_std_deg=float(np.std(x[:,i])),platform_AC_std_deg=float(np.std(y[:,i])),
                AC_attenuation_percent=float(100*(1-np.std(y[:,i])/np.std(x[:,i]))),
                base_common_frame_Euler_RMS_deg=float(rms(xe[:,i])),
                platform_common_frame_Euler_RMS_deg=float(rms(ye[:,i])),
                common_frame_Euler_attenuation_percent=float(100*(1-rms(ye[:,i])/rms(xe[:,i]))),
                baseline_base_std_deg=float(np.std(bx[:,i])),**sp)
            axis_rows.append(row);arows.append(row)
            f,px,py=curve
            for lo,hi in BANDS:
                bands.append(dict(run=label,axis=axis,low_hz=lo,high_hz=hi,
                    input_power_deg2=power(f,px,lo,hi),output_power_deg2=power(f,py,lo,hi),
                    input_fraction_of_01_5Hz=power(f,px,lo,hi)/max(power(f,px,.1,5),1e-30)))
        rawdir=next((session/'raw').glob('*/metadata.json')).parent
        audit,gyrocurve=integrity(rawdir,epoch,request['calibration'])
        acc,ameta,acurve=acceleration_spectrum(session,epoch,label);acc_rows.extend(acc);audit['base_acceleration_model_spectrum']=ameta
        raw_summary=load(rawdir/'summary.json')
        assert all(raw_summary['received'][name]==audit[name]['rows'] for name in ['base_imu','platform_imu','joint_feedback'])
        native_full=[r for r in native if byseq[r['command_seq']]['attitude'].get('stage_e_mode')=='six_dof']
        att=[byseq[r['command_seq']]['attitude'] for r in native_full]
        anchor=att[0];b0=anchor['base'];world_target=np.array(anchor['desired_world_p_m']);p0=np.array(b0['R_WB']).T@(world_target-np.array(b0['p_WB']))
        passive=[];actual=[]
        for r,a in zip(native_full,att):
            b=a['base'];R=np.array(b['R_WB']);p=np.array(b['p_WB'])
            passive.append((p+R@p0-world_target)*1000)
            actual.append((p+R@np.array(r['actual_pose_m_rad'][:3])-world_target)*1000)
        passive=np.array(passive);actual=np.array(actual)
        for i,axis in enumerate('XYZ'):
            xyz_rows.append(dict(run=label,axis=axis,model_passive_rms_mm=float(rms(passive[:,i])),
                model_active_world_residual_rms_mm=float(rms(actual[:,i])),
                model_attenuation_percent=float(100*(1-rms(actual[:,i])/rms(passive[:,i]))),
                actual_FK_relative_p2p_mm=generic['windows']['six_dof']['actual_relative_xyz_p2p_mm'][i],
                relative_FK_tracking_rms_mm=generic['windows']['six_dof']['position_tracking_rms_mm'][i],
                world_position_ground_truth='UNAVAILABLE; shared finite-band IMU model, not absolute XYZ accuracy'))
        h=review['final_hold'];final_axes={a['motor_id']:a for a in report['terminal_recovery']['axes']}
        for i in range(6):
            aa=final_axes[i+1];q=np.array([r['actual_positions_steps'][i] for r in native_full])
            execution.append(dict(run=label,motor_id=i+1,min_actual_steps=int(min(q)),max_actual_steps=int(max(q)),
                actual_p2p_steps=int(np.ptp(q)),tracking_RMS_steps=float(rms([r['position_error_steps'][i] for r in native_full])),
                tracking_max_abs_steps=max(abs(r['position_error_steps'][i]) for r in native_full),
                current_max_ma=max(abs(r['currents_ma'][i]) for r in native_full),
                reference_max_speed_mm_s=max(abs(a['reference_velocity_m_s'][i]) for a in att)*1000,
                reference_max_acceleration_mm_s2=max(abs(a['reference_acceleration_m_s2'][i]) for a in att)*1000,
                actual_PID_velocity_estimate_max_mm_s=max(abs(r['pid']['joint_velocity_m_s'][i]) for r in native_full)*1000,
                causal_fit_actual_acceleration_estimate_max_mm_s2=max(abs(a['actual_actuator_state']['qdd_m_s2'][i]) for a in att)*1000,
                hold_position_fail_frames=h['position_fail_frames_by_axis'][i],hold_last_error_steps=h['last_error_steps'][i],
                hold_last5s_span_steps=h['last5s_position_p2p_steps'][i],hold_last5s_invalid_speed_frames=h['last5s_speed_invalid_by_axis'][i],
                hold_longest_all_pass_s=h['longest_all_pass']['duration_s'],hold_pass=False,
                final_mode=aa['final_mode'],anchor_steps=aa['anchor_steps'],anchor_confirmed=aa['anchor_confirmed'],
                observation_confirmed=aa['observation_confirmed'],serial_closed=report['serial_closed']))
        fc=frame_check(request['calibration'],Rotation.from_euler('xyz',report['plan']['initial_pose_m_rad'][3:]).as_matrix())
        pf=generic['performance']['parent'];cf=generic['performance']['child']
        rm=dict(run=label,session=str(session),native_outcome=report['outcome'],native_error=report['error'],
            initial_hold_s=report['stages'][0]['elapsed_s'],stabilize_s=report['stages'][1]['elapsed_s'],
            dynamic_recorded_s=generic['windows']['six_dof']['duration_s'],dynamic_frames=len(full),
            logged_control_span_s=(native[-1]['ns']-native[0]['ns'])*1e-9,PID_cycles=report['control_cycles'],
            base_imu_rows=audit['base_imu']['rows'],platform_imu_rows=audit['platform_imu']['rows'],joint_feedback_rows=audit['joint_feedback']['rows'],
            native_tracking_rows=len(native),native_cycle_gaps=len(generic['data']['remaining_uart_sequence_gaps']),
            base_gyro_vector_peak_hz=audit['base_gyro_measured_spectrum']['vector_power_peak_hz'],
            base_pose_vector_RMS_deg=float(np.linalg.norm(rms(x))),platform_pose_vector_RMS_deg=float(np.linalg.norm(rms(y))),
            parent_rate_hz=pf['cycle_rate']['hz'],child_rate_hz=cf['cycle_rate']['hz'],
            parent_reference_P95_ms=pf['reference_compute_ms']['p95'],parent_reference_max_ms=pf['reference_compute_ms']['maximum'],
            parent_work_max_ms=pf['work_ms']['maximum'],parent_deadline_miss=pf['last_missed_deadline_count'],
            parent_publish_max_ms=pf['publish_intervals_ms']['maximum'],child_work_max_ms=cf['work_ms']['maximum'],
            child_base_imu_age_max_ms=cf['imu_age_ms']['base']['maximum'],child_platform_imu_age_max_ms=cf['imu_age_ms']['platform']['maximum'],
            hold_s=h['duration_s'],hold_longest_all_pass_s=h['longest_all_pass']['duration_s'],
            hold_position_fail_frames=h['position_fail_frames'],hold_height_fail_frames=h['height_fail_frames'],hold_speed_fail_frames=h['speed_fail_frames'],
            all_mode0=report['all_mode0_exit_confirmed'],serial_closed=report['serial_closed'],
            hardware_stop_confirmed=report['terminal_recovery']['hardware_stop_confirmed'],
            original_experiment_hardware_write_count=report['hardware_write_count'],analysis_hardware_write_count=0,
            reference_saturated_frames=review['reference']['saturated_frames'],reference_speed_violation_frames=review['reference']['frames_any_velocity_over_limit'],
            reference_acceleration_violation_frames=review['reference']['frames_any_acceleration_over_limit'])
        run_rows.append(rm)
        audit.update(raw_writer=raw_summary['writer'],native_writer=report['recording'],bridge_writer=report['bridge_recording'],
            estimator_health=load(session/'estimator/health.json'),
            complete_parent_diagnostic_joins=all(r['command_seq'] in byseq for r in native),
            device_TID_and_device_sample_time='UNAVAILABLE; do not infer device loss from subscriber counts')
        save(out/(label+'_integrity.json'),audit)
        runs.append(dict(label=label,session=str(session),request=request,report=report,review=review,generic=generic,
            metrics=rm,axis_metrics=arows,frame_check=fc,curves=curves,t=t,x=x,y=y,passive=passive,actual=actual,
            gyrocurve=gyrocurve,acceleration_curve=acurve,integrity=audit,input_axis_correlation=np.corrcoef(x[active].T)))
    ratios=rms(runs[1]['x'])/rms(runs[0]['x']);overlap=[]
    for i in range(3):
        f,p,_=runs[0]['curves'][i];g,q,_=runs[1]['curves'][i];m=(f>=.1)&(f<5);pp=p[m];qq=np.interp(f[m],g,q)
        pp=pp/pp.sum();qq=qq/qq.sum();overlap.append(float(np.minimum(pp,qq).sum()))
    comparability=dict(calibration_identical=runs[0]['request']['calibration']==runs[1]['request']['calibration'],
        PID_identical=runs[0]['report']['pid']==runs[1]['report']['pid'],
        attitude_parameters_identical=runs[0]['report']['plan']['attitude_parameters']==runs[1]['report']['plan']['attitude_parameters'],
        hold_settings_identical=runs[0]['report']['plan']['settings']==runs[1]['report']['plan']['settings'],
        initial_pose_run01=runs[0]['report']['plan']['initial_pose_m_rad'],initial_pose_run02=runs[1]['report']['plan']['initial_pose_m_rad'],
        run02_to_run01_base_RMS_ratios=ratios,normalized_input_PSD_overlap_01_5Hz=overlap,
        overlap_definition='sum of min of unit-sum PSDs on common 0.1..5Hz bins; descriptive overlap, not statistical equivalence',
        same_operating_point=False,hardware_write_count_this_analysis=0)
    csv_save(out/'run_metrics.csv',run_rows);csv_save(out/'axis_comparison.csv',axis_rows)
    csv_save(out/'execution_comparison.csv',execution);csv_save(out/'frequency_bands.csv',bands);csv_save(out/'xyz_model_comparison.csv',xyz_rows)
    csv_save(out/'base_acceleration_frequency.csv',acc_rows)
    save(out/'input_comparability.json',comparability)
    save(out/'metrics.json',dict(runs=run_rows,axes=axis_rows,execution=execution,xyz=xyz_rows,
        comparability=comparability,frames={r['label']:r['frame_check'] for r in runs},hardware_write_count_this_analysis=0))
    plots(out,runs,axis_rows,execution)
    return runs, comparability, xyz_rows


def plots(out,runs,axis_rows,execution):
    fig,ax=plt.subplots(3,2,figsize=(14,9),sharex=True,sharey='row')
    spec,sa=plt.subplots(3,2,figsize=(14,9),sharex=True,sharey='row')
    xyz,za=plt.subplots(3,2,figsize=(14,9),sharex=True,sharey='row')
    for k,r in enumerate(runs):
        for i in range(3):
            a=ax[i,k];a.plot(r['t']-8,r['x'][:,i],label='Base IMU');a.plot(r['t']-8,r['y'][:,i],label='Platform IMU')
            a.set_ylabel(AXES[i]+' common-W rotvec deg');a.axvspan(0,1,color='gray',alpha=.12);a.axvspan(22,25,color='gray',alpha=.12);a.grid(alpha=.2)
            if i==0:a.set_title(r['label']);a.legend(fontsize=8)
            f,px,py=r['curves'][i];a=sa[i,k];a.semilogy(f,np.maximum(px,1e-12),label='Base');a.semilogy(f,np.maximum(py,1e-12),label='Platform')
            a.axvspan(.8,1.2,color='orange',alpha=.15);a.set_xlim(.05,3.);a.set_ylabel(AXES[i]+' deg²/Hz');a.grid(alpha=.2)
            if i==0:a.set_title(r['label']);a.legend(fontsize=8)
            a=za[i,k];a.plot(r['t']-8,r['passive'][:,i],label='passive rigid-point model');a.plot(r['t']-8,r['actual'][:,i],label='active model + actual FK');a.set_ylabel('XYZ'[i]+' model world mm');a.grid(alpha=.2)
            if i==0:a.legend(fontsize=8);a.set_title(r['label'])
    for f,name,title in [(fig,'imu_attitude_time.png','Common-frame IMU attitudes: complete 25s control window'),(spec,'imu_attitude_spectra.png','Fixed operator window 9..30s; shaded 0.8..1.2Hz; finite sample spectra'),(xyz,'xyz_model_response.png','XYZ is shared finite-band model + FK, without external position truth')]:
        f.suptitle(title);f.supxlabel('Hz' if f is spec else 'Seconds from six-DOF enable');f.tight_layout();f.savefig(out/name,dpi=150);plt.close(f)
    fig,ax=plt.subplots(2,3,figsize=(14,8));pos=np.arange(3);width=.36
    for k,r in enumerate(runs):
        rows=r['axis_metrics'];offset=(k-.5)*width
        for a,key,ylabel in [(ax[0,0],'base_rms_deg','Base RMS deg'),(ax[0,1],'platform_rms_deg','Platform RMS deg'),(ax[0,2],'attenuation_percent','RMS attenuation %'),(ax[1,0],'gain_08_12Hz_rms','0.8..1.2Hz output/input RMS'),(ax[1,1],'coherence_1Hz','1Hz apparent coherence')]:
            a.bar(pos+offset,[x[key] for x in rows],width,label=r['label']);a.set_xticks(pos,AXES);a.set_ylabel(ylabel);a.grid(axis='y',alpha=.2);a.legend(fontsize=8)
    ax[1,0].axhline(1,color='k',linestyle='--');ax[1,2].bar([r['label'] for r in runs],[r['metrics']['hold_longest_all_pass_s'] for r in runs]);ax[1,2].axhline(4,color='r',linestyle='--',label='required 4s');ax[1,2].set_ylabel('longest valid final_hold seconds');ax[1,2].legend()
    fig.suptitle('Input strength must precede output comparison; both final_hold attempts timed out');fig.tight_layout();fig.savefig(out/'performance_comparison.png',dpi=150);plt.close(fig)
    fig,ax=plt.subplots(3,1,figsize=(12,8),sharex=True)
    for r in runs:
        f,p=r['gyrocurve']
        for i in range(3):ax[i].plot(f,p[i],label=r['label']);ax[i].set_ylabel('Base gyro '+AXES[i]+' LS power');ax[i].grid(alpha=.2);ax[i].legend()
    ax[-1].set_xlabel('Hz');fig.suptitle('Raw calibrated Base gyro in B, irregular RX timestamps, no assumed 1Hz input');fig.tight_layout();fig.savefig(out/'base_gyro_spectra.png',dpi=150);plt.close(fig)


def supplementary_tables(out):
    """Keep the original pair intact; append differently designed XYZ run separately."""
    manifest=load(out/'manifest.json');metrics=load(out/'metrics.json');allrows=metrics['runs'];tables={};audits={}
    for r in allrows:r['experiment_kind']='original random 6DOF comparison';r['final_hold_status']='TIMEOUT'
    for item in manifest.get('supplementary_runs',[]):
        session=Path(item['session']);report=load(session/'experiment_report.json');g=load(Path(item['e1_analysis'])/'summary.json');request=load(session/'request.json')
        with (Path(item['e1_analysis'])/'timeline.csv').open() as f:epoch=int(next(r['ns'] for r in csv.DictReader(f) if r['mode']=='legacy_attitude'))
        rawdir=next((session/'raw').glob('*/metadata.json')).parent;audit,_=integrity(rawdir,epoch,request['calibration'])
        audit['raw_writer']=load(rawdir/'summary.json')['writer'];audit['calibration_same_as_primary_runs']=request['calibration']==load(Path(manifest['runs'][0]['session'])/'request.json')['calibration'];audits[item['label']+'/integrity.json']=audit
        native=read(session/'control/tracking.jsonl');by={r['command_seq']:r for r in read(session/'control/parent_reference_details.jsonl')};full=[r for r in native if by[r['command_seq']]['attitude'].get('stage_e_mode')=='six_dof'];a=[by[r['command_seq']]['attitude'] for r in full]
        pf=g['performance']['parent'];cf=g['performance']['child'];w=g['windows']['six_dof'];sign=load(out/item['label']/'sign/sign_metrics.json')
        row={k:None for k in allrows[0]};row.update(run=item['label'],session=str(session),native_outcome=report['outcome'],native_error=report['error'],
            initial_hold_s=report['stages'][0]['elapsed_s'],stabilize_s=report['stages'][1]['elapsed_s'],dynamic_recorded_s=w['duration_s'],dynamic_frames=len(full),
            logged_control_span_s=(native[-1]['ns']-native[0]['ns'])*1e-9,PID_cycles=report['control_cycles'],
            base_imu_rows=audit['base_imu']['rows'],platform_imu_rows=audit['platform_imu']['rows'],joint_feedback_rows=audit['joint_feedback']['rows'],native_tracking_rows=len(native),native_cycle_gaps=len(g['data']['remaining_uart_sequence_gaps']),
            base_gyro_vector_peak_hz=audit['base_gyro_measured_spectrum']['vector_power_peak_hz'],base_pose_vector_RMS_deg=float(np.linalg.norm(w['base_rotation_rms_deg'])),platform_pose_vector_RMS_deg=float(np.linalg.norm(w['platform_rotation_rms_deg'])),
            parent_rate_hz=pf['cycle_rate']['hz'],child_rate_hz=cf['cycle_rate']['hz'],parent_reference_P95_ms=pf['reference_compute_ms']['p95'],parent_reference_max_ms=pf['reference_compute_ms']['maximum'],parent_work_max_ms=pf['work_ms']['maximum'],parent_deadline_miss=pf['last_missed_deadline_count'],parent_publish_max_ms=pf['publish_intervals_ms']['maximum'],child_work_max_ms=cf['work_ms']['maximum'],child_base_imu_age_max_ms=cf['imu_age_ms']['base']['maximum'],child_platform_imu_age_max_ms=cf['imu_age_ms']['platform']['maximum'],
            all_mode0=report['all_mode0_exit_confirmed'],serial_closed=report['serial_closed'],hardware_stop_confirmed=report['terminal_recovery']['hardware_stop_confirmed'],original_experiment_hardware_write_count=report['hardware_write_count'],analysis_hardware_write_count=0,
            reference_saturated_frames=sign['reference_saturated_frames'],reference_speed_violation_frames=sign['planned_speed_violation_frames'],reference_acceleration_violation_frames=sign['planned_acceleration_violation_frames'],experiment_kind='additional primarily XYZ random disturbance',final_hold_status='NOT_ENTERED')
        allrows.append(row);exe=[];last={r['motor_id']:r for r in report['terminal_recovery']['axes']}
        for i in range(6):
            q=[r['actual_positions_steps'][i] for r in full];e=[r['position_error_steps'][i] for r in full];f=last[i+1]
            exe.append(dict(run=item['label'],motor_id=i+1,min_actual_steps=min(q),max_actual_steps=max(q),tracking_RMS_steps=float(rms(e)),tracking_max_abs_steps=max(abs(np.array(e))),current_max_ma=max(abs(r['currents_ma'][i]) for r in full),reference_max_speed_mm_s=max(abs(x['reference_velocity_m_s'][i]) for x in a)*1000,reference_max_acceleration_mm_s2=max(abs(x['reference_acceleration_m_s2'][i]) for x in a)*1000,actual_PID_velocity_estimate_max_mm_s=max(abs(r['pid']['joint_velocity_m_s'][i]) for r in full)*1000,final_mode=f['final_mode'],anchor_confirmed=f['anchor_confirmed'],observation_confirmed=f['observation_confirmed'],serial_closed=report['serial_closed'],final_hold_status='NOT_ENTERED'))
        tables[item['label']+'/execution_comparison.csv']=exe
        tables[item['label']+'/axis_summary.csv']=[dict(run=item['label'],axis=axis,base_RMS_deg=w['base_rotation_rms_deg'][i],platform_RMS_deg=w['platform_rotation_rms_deg'][i],attenuation_percent=100*(1-w['platform_rotation_rms_deg'][i]/w['base_rotation_rms_deg'][i]),scope='supplementary primarily XYZ input; not matched to original pair') for i,axis in enumerate(AXES)]
    tables['all_run_metrics.csv']=allrows
    return tables,audits


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--analysis-root',type=Path,required=True);a=p.parse_args()
    runs,comparability,xyz=analyze(a.analysis_root)
    if load(a.analysis_root/'manifest.json').get('supplementary_runs'):
        tables,audits=supplementary_tables(a.analysis_root)
        for name,rows in tables.items():csv_save(a.analysis_root/name,rows)
        for name,data in audits.items():save(a.analysis_root/name,data)
    print(json.dumps(clean(dict(comparability=comparability,axes=[r['axis_metrics'] for r in runs],xyz=xyz)),indent=2))
