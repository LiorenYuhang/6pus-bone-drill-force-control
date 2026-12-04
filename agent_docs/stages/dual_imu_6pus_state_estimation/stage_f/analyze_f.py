"""Stage F comparison of existing E1 real logs; no ROS or hardware API.

Run the retained E1 analyzer first for each executed session. Full-window RMS
uses every logged full-control row. Spectral fits use the explicitly reported
operator-prompt interval, never a performance-selected interval. Mixed manual
inputs yield apparent per-axis responses, not independently identified FRFs.
"""
import argparse
import csv
import json
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from scipy.signal import periodogram, lombscargle


def read(path):
    with path.open() as f:
        return [json.loads(line) for line in f if line.strip()]


def rms(x):
    return np.sqrt(np.mean(np.asarray(x)**2, axis=0))


def harmonic(t, x, frequency):
    t = np.asarray(t)-t[0]
    X = np.column_stack([np.ones(len(t)), t-t.mean(),
                         np.sin(2*np.pi*frequency*t), np.cos(2*np.pi*frequency*t)])
    c = np.linalg.lstsq(X, x, rcond=None)[0]
    return c[3]-1j*c[2]


def spectral(t, x, y, baseline_std):
    grid = np.arange(t[0], t[-1], .02)
    xx, yy = np.interp(grid, t, x), np.interp(grid, t, y)
    f, px = periodogram(xx, fs=50., window='hann', detrend='linear')
    _, py = periodogram(yy, fs=50., window='hann', detrend='linear')
    band = np.flatnonzero((f >= .1)&(f <= 2.5))
    j = band[np.argmax(px[band])]
    ci, co = harmonic(grid, xx, f[j]), harmonic(grid, yy, f[j])
    phase = float(np.rad2deg(np.angle(co/ci))) if abs(ci) > 1e-12 else None
    valid = abs(ci) > max(3*baseline_std, 1e-8)
    return dict(measured_input_peak_hz=float(f[j]), spectral_resolution_hz=float(f[1]-f[0]),
        input_harmonic_peak=float(abs(ci)), output_harmonic_peak=float(abs(co)),
        harmonic_gain=None if not valid else float(abs(co/ci)),
        phase_deg_output_minus_input=None if not valid else phase,
        wrapped_equivalent_lag_ms=None if not valid else -phase/360/f[j]*1000,
        cycles_at_input_peak=float(f[j]*(grid[-1]-grid[0])),
        phase_interpretation='principal phase of mixed manual input/output; not an identified pure delay; positive phase is apparent lead',
        excitation_above_3_baseline_std=bool(valid)), (f, px, py)


def response_plots(groups, out):
    gain_fig,gain_ax=plt.subplots(2,3,figsize=(13,7))
    phase_fig,phase_ax=plt.subplots(2,3,figsize=(13,7))
    for j,label in enumerate(['X','Y','Z','Roll','Pitch','Yaw']):
        a,b=gain_ax.ravel()[j],phase_ax.ravel()[j]
        for group in groups:
            m=next((m for m in group.get('metrics',[]) if m['axis']==label),None)
            if m and m.get('harmonic_gain') is not None:
                a.scatter(m['measured_input_peak_hz'],m['harmonic_gain'],label=group['name'])
                b.scatter(m['measured_input_peak_hz'],m['phase_deg_output_minus_input'],label=group['name'])
        a.axhline(1,color='k',linestyle='--');b.axhline(0,color='k',linestyle='--')
        for ax in [a,b]:ax.grid(alpha=.2);ax.set_xlabel('Measured input peak Hz');ax.set_title(label+(' (model-based)' if j<3 else ''));ax.legend(fontsize=8)
        a.set_ylabel('apparent amplitude ratio');b.set_ylabel('output-input phase deg')
    gain_fig.suptitle('Stage F available random trials; F3 not executed; not an identified FRF')
    phase_fig.suptitle('Principal phase of mixed random input/output, not pure time delay')
    for fig,name in [(gain_fig,'frequency_response.png'),(phase_fig,'phase_response.png')]:
        fig.tight_layout();fig.savefig(out/name,dpi=150);plt.close(fig)


def analyze(index_path, out):
    index = json.loads(index_path.read_text())
    out.mkdir(parents=True, exist_ok=False)
    groups, comparison, motors, gyro_curves = [], [], [], []
    for group in index['groups']:
        if not group.get('session') or not (Path(group['session'])/'experiment_report.json').exists():
            groups.append(dict(**group, analysis='NOT_EXECUTED'))
            comparison.extend(dict(group=group['name'],execution_status=group['status'],axis=label,
                initial_nominal_target_hz=group['target_hz'],interpretation='NOT_EXECUTED; no invented measurements')
                for label in ['X','Y','Z','Roll','Pitch','Yaw'])
            continue
        session = Path(group['session'])
        analysis = Path(group['analysis'])
        summary = json.loads((analysis/'summary.json').read_text())
        with (analysis/'timeline.csv').open() as f:
            timeline = list(csv.DictReader(f))
        full = [r for r in timeline if r['mode'] == 'six_dof']
        if len(full) < 10:
            groups.append(dict(**group, analysis='INSUFFICIENT_DYNAMIC_DATA', native=summary['native']))
            continue
        detail = {r['command_seq']:r for r in read(session/'control/parent_reference_details.jsonl')}
        native_full = [r for r in read(session/'control/tracking.jsonl')
                       if detail[r['command_seq']]['attitude'].get('stage_e_mode') == 'six_dof']
        for motor in range(6):
            a = [detail[r['command_seq']]['attitude'] for r in native_full]
            motors.append(dict(group=group['name'], motor_id=motor+1,
                tracking_rms_steps=float(rms([r['position_error_steps'][motor] for r in native_full])),
                tracking_max_abs_steps=max(abs(r['position_error_steps'][motor]) for r in native_full),
                current_max_abs_ma=max(abs(r['currents_ma'][motor]) for r in native_full),
                reference_speed_max_mm_s=1000*max(abs(r['reference_velocity_m_s'][motor]) for r in a),
                reference_acceleration_max_mm_s2=1000*max(abs(r['reference_acceleration_m_s2'][motor]) for r in a),
                actual_PID_velocity_estimate_max_mm_s=1000*max(abs(r['pid']['joint_velocity_m_s'][motor]) for r in native_full),
                actual_causal_fit_acceleration_estimate_max_mm_s2=1000*max(abs(r['actual_actuator_state']['qdd_m_s2'][motor]) for r in a)))
        t = np.array([float(r['stabilize_s']) for r in full])
        first = detail[int(full[0]['command_seq'])]['attitude']
        b0 = first['base'];target = np.asarray(first['desired_world_p_m'])
        passive_p0 = np.asarray(b0['R_WB']).T@(target-np.asarray(b0['p_WB']))
        base, platform, passive, active = [], [], [], []
        for row in full:
            base.append([float(row['base_rotvec_'+str(j+1)])*180/np.pi for j in range(3)])
            platform.append([float(row['platform_rotvec_'+str(j+1)])*180/np.pi for j in range(3)])
            a = detail[int(row['command_seq'])]['attitude'];b = a['base']
            p = np.array([float(row['actual_pose_'+str(j+1)]) for j in range(3)])
            R = np.asarray(b['R_WB']);bp = np.asarray(b['p_WB'])
            passive.append((bp+R@passive_p0-target)*1000)
            active.append((bp+R@p-target)*1000)
        inputs = np.column_stack([passive, base]);outputs = np.column_stack([active, platform])
        # Use the PLANNED prompt interval even for an aborted run. Subtracting
        # 3s from an early fault would silently omit its last valid data.
        request = json.loads((session/'request.json').read_text())
        prompt_start = request['baseline_s']+1.
        prompt_stop = request['baseline_s']+request['duration_s']-3.
        spectral_mask = (t >= prompt_start)&(t <= prompt_stop)
        epoch = int(next(r['ns'] for r in timeline if r['mode']=='legacy_attitude'))
        rawfile = next((session/'raw').glob('*/base_imu.jsonl'))
        raw = [r for r in read(rawfile) if r['raw']['angular_velocity_covariance'][0] >= 0
               and prompt_start <= (r['monotonic_ns']-epoch)*1e-9 <= prompt_stop]
        gyro_peak = None
        if len(raw)>100:
            gt = (np.array([r['monotonic_ns'] for r in raw], np.int64)-epoch)*1e-9
            C = np.asarray(request['calibration']['C_B_IB'])
            bias = np.asarray(request['calibration']['biases']['gyro_bias_B'])
            gyro = (np.array([[r['raw']['angular_velocity'][k] for k in 'xyz'] for r in raw])-bias)@C.T
            freq = np.arange(1/(gt[-1]-gt[0]),2.5,1/(gt[-1]-gt[0]));freq=freq[freq>=.1]
            power = np.array([lombscargle(gt-gt[0],gyro[:,i]-np.mean(gyro[:,i]),2*np.pi*freq) for i in range(3)])
            gyro_peak = dict(vector_power_peak_hz=float(freq[np.argmax(np.sum(power,axis=0))]),
                axis_peak_hz=[float(freq[np.argmax(x)]) for x in power], duration_s=float(gt[-1]-gt[0]),
                source='raw calibrated Base gyro in B; irregular local callback monotonic stamps, Lomb-Scargle; not device sampling times')
            gyro_curves.append((group['name'],freq,power))
        baseline = [r for r in timeline if r['mode'] == 'legacy_attitude']
        baseline_noise = np.std([[float(r['base_rotvec_'+str(j+1)])*180/np.pi for j in range(3)] for r in baseline], axis=0)
        metrics = []
        fplot, axs = plt.subplots(3, 2, figsize=(13, 9), sharex=True)
        fspec, axes = plt.subplots(3, 2, figsize=(13, 9), sharex=True)
        labels = ['X','Y','Z','Roll','Pitch','Yaw']
        for i, label in enumerate(labels):
            rin, rout = float(rms(inputs[:, i])), float(rms(outputs[:, i]))
            m = dict(group=group['name'], execution_status=group['status'],initial_nominal_target_hz=group['target_hz'], axis=label,
                units='mm_model_based' if i < 3 else 'deg', full_frames=len(full),
                full_duration_s=float(t[-1]-t[0]), input_rms=rin, output_rms=rout,
                output_input_rms_ratio=None if rin < 1e-12 else rout/rin,
                rms_attenuation_percent=None if rin < 1e-12 else 100*(1-rout/rin),
                spectral_window_start_s=float(t[spectral_mask][0]),
                spectral_window_end_s=float(t[spectral_mask][-1]),
                interpretation='model-derived passive point versus model+FK world output; not independent XYZ truth' if i < 3 else 'IMU world rotation increments; correlated six-axis manual inputs, apparent response')
            if np.sum(spectral_mask) >= 400:
                sp, curve = spectral(t[spectral_mask],inputs[spectral_mask,i],outputs[spectral_mask,i],
                                     baseline_noise[i-3] if i >= 3 else 0.)
                m.update(sp)
                f, px, py = curve
                axes[i % 3, i//3].semilogy(f, np.maximum(px,1e-15), label='input')
                axes[i % 3, i//3].semilogy(f, np.maximum(py,1e-15), label='output')
            else:
                m['spectral_status'] = 'insufficient prompt-window duration'
            ax=axs[i % 3,i//3];ax.plot(t,inputs[:,i],label='input / passive prediction');ax.plot(t,outputs[:,i],label='output / active response')
            ax.set_ylabel(label+(' model mm' if i < 3 else ' deg'));ax.grid(alpha=.2)
            axes[i % 3,i//3].set_ylabel(label+' PSD');axes[i % 3,i//3].set_xlim(.08,2.5);axes[i % 3,i//3].grid(alpha=.2)
            metrics.append(m);comparison.append(m)
        axs[0,0].legend(fontsize=8);axes[0,0].legend(fontsize=8)
        fplot.suptitle(group['name']+': IMU orientation and model-dependent XYZ response')
        fplot.supxlabel('s from stabilize start');fplot.tight_layout();fplot.savefig(out/(group['name']+'_response.png'),dpi=140);plt.close(fplot)
        fspec.suptitle(group['name']+': measured spectra, no assumed target-frequency match')
        fspec.supxlabel('Hz');fspec.tight_layout();fspec.savefig(out/(group['name']+'_spectra.png'),dpi=140);plt.close(fspec)
        groups.append(dict(**group, native=summary['native'], metrics=metrics,base_gyro_spectrum=gyro_peak,
                           performance=summary['performance'], data=summary['data']))
    with (out/'comparison.csv').open('x', newline='') as f:
        columns=list(dict.fromkeys(k for r in comparison for k in r))
        w=csv.DictWriter(f,fieldnames=columns or ['group','status']);w.writeheader();w.writerows(comparison)
    with (out/'motor_comparison.csv').open('x', newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(motors[0]) if motors else ['group','status']);w.writeheader();w.writerows(motors)
    response_plots(groups,out)
    fig,ax=plt.subplots(3,1,figsize=(11,8),sharex=True)
    for name,freq,power in gyro_curves:
        for i in range(3):ax[i].plot(freq,power[i],label=name)
    for i,a in enumerate(ax):a.grid(alpha=.2);a.legend();a.set_ylabel('Base gyro '+str(i)+' LS power')
    ax[-1].set_xlabel('Measured Hz');fig.suptitle('Actual random Base IMU angular-rate spectra, no assumed period')
    fig.tight_layout();fig.savefig(out/'base_gyro_spectra.png',dpi=140);plt.close(fig)
    result=dict(index=str(index_path.resolve()),hardware_write_count_this_analysis=0,groups=groups,
                interpretation='full RMS unshifted; fixed prompt spectral interval; wrapped phase; mixed manual excitation; no independent XYZ truth')
    (out/'summary.json').write_text(json.dumps(result,indent=2)+'\n')
    return result


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--index',type=Path,required=True);p.add_argument('--out',type=Path,required=True)
    args=p.parse_args();result=analyze(args.index,args.out)
    print(json.dumps([dict(name=g['name'],status=g['status'],analysis=g.get('analysis'),native=g.get('native')) for g in result['groups']],indent=2))
