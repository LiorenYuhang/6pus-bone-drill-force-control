"""Offline evaluation of native IMU disturbance rejection in formal Force Mode 3 trials."""
from argparse import ArgumentParser
from collections import Counter
from dataclasses import asdict, dataclass
import json
from pathlib import Path

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from scipy.signal import butter, sosfiltfilt, welch, windows
from scipy.spatial.transform import Rotation, Slerp


AXES = ('roll', 'pitch', 'yaw')
SENSORS = ('base', 'platform')


@dataclass(frozen=True)
class Protocol:
    version: str = 'manual-disturbance-v1'
    analysis_hz: int = 50
    rotation_grid_hz: int = 100
    lowpass_hz: float = 15.
    lowpass_order: int = 4
    header_max_age_s: float = .025
    bracket_max_s: float = .04
    bias_window_s: tuple = (2., 4.)
    quiet_zone_relative_s: tuple = (-12., -2.)
    offset_zone_relative_s: tuple = (-5., -1.)
    motion_rms_window_s: float = .20
    motion_threshold_deg_s: float = 1.
    motion_min_segment_s: float = .15
    motion_merge_gap_s: float = 2.
    welch_segment_samples: int = 100
    welch_overlap_samples: int = 50
    band_hz: tuple = (.5, 5.)
    minimum_siso_segments: int = 5
    minimum_mimo_segments: int = 6
    minimum_axis_summary_bins: int = 2
    minimum_input_noise_ratio: float = 10.
    minimum_input_peak_fraction: float = .01
    minimum_squared_coherence: float = .6
    maximum_mimo_condition: float = 100.
    recovery_threshold_deg: float = .5
    recovery_dwell_s: float = 1.
    recovery_horizon_s: float = 30.


P = Protocol()
FREQUENCIES = np.fft.rfftfreq(P.welch_segment_samples, 1 / P.analysis_hz)
IN_BAND = (FREQUENCIES >= P.band_hz[0]) & (FREQUENCIES <= P.band_hz[1])


def read_json(path):
    return json.loads(path.read_text())


def read_rows(path):
    with path.open() as handle:
        for line in handle:
            yield json.loads(line)


def consecutive(mask):
    return np.flatnonzero(np.diff(np.r_[False, mask, False])).reshape(-1, 2)


def time_grid(start, end, hz=P.analysis_hz):
    return start + np.arange(int(np.floor((end-start)*hz+1e-8)) + 1) / hz


def stream(rows, field, validity, epoch):
    values = []
    stamps = []
    rejected = dict(missing=0, timestamp=0, nonfinite=0)
    for row in rows:
        age = row['receiver_ros_ns'] - row['header_ns']
        stamp = row['receipt_ns'] - age - epoch
        if row[validity][0] < 0:
            rejected['missing'] += 1
            continue
        if row['header_ns'] <= 0 or not 0 <= age <= P.header_max_age_s*1e9 or (stamps and stamp <= stamps[-1]):
            rejected['timestamp'] += 1
            continue
        value = row[field]
        if not np.isfinite(value).all() or (field == 'orientation_xyzw' and np.linalg.norm(value) < 1e-9):
            rejected['nonfinite'] += 1
            continue
        stamps.append(stamp)
        values.append(value)
    if len(stamps) < 2:
        raise ValueError(f'insufficient valid samples for {field}')
    return np.asarray(stamps)*1e-9, np.asarray(values), dict(accepted=len(stamps), **rejected)


def bracket_valid(t, at):
    k = np.searchsorted(t, at, side='right')
    right = np.clip(k, 1, len(t)-1)
    return (k > 0) & (k < len(t)) & (t[right]-t[right-1] <= P.bracket_max_s)


def resampler(t, values, transform=None):
    rotation = Slerp(t, Rotation.from_quat(values)) if transform is not None else None

    def at(query):
        valid = bracket_valid(t, query)
        result = np.full((len(query), 3), np.nan)
        if valid.any():
            x = query[valid]
            if rotation is None:
                result[valid] = np.column_stack([np.interp(x, t, column) for column in values.T])
            else:
                result[valid] = transform(rotation(x))
        return result

    return at


def disturbance(t, gyro):
    """Select the principal manual episode and retain every other detected cluster."""
    span = t >= 0
    grid = time_grid(t[span][0], t[-1], P.rotation_grid_hz)
    w = resampler(t, gyro)(grid)
    size = round(P.motion_rms_window_s * P.rotation_grid_hz)
    # A full centered window is required. Missing data do not appear as silence.
    energy = np.convolve(np.sum(w*w, axis=1), np.ones(size)/size, mode='same')
    energy[:size//2] = energy[-size//2:] = np.nan
    clusters = []
    for left, right in consecutive(energy >= P.motion_threshold_deg_s**2):
        start, end = grid[left], grid[right-1]
        if end-start >= P.motion_min_segment_s:
            if clusters and start-clusters[-1][-1] <= P.motion_merge_gap_s:
                clusters[-1][-1] = end
            else:
                clusters.append([start, end])
    if not clusters:
        raise ValueError('no Base motion cluster meets the fixed detector')

    def integrated_energy(interval):
        start, end = interval
        mask = (grid >= start) & (grid <= end)
        return np.nansum(energy[mask]) / P.rotation_grid_hz

    main = max(clusters, key=integrated_energy)
    return main, [c for c in clusters if c is not main]


def world_rate(sample_times, rate_times, rate, qt, q, initial_sensor_to_world, q0):
    rate_grid = resampler(rate_times, rate)(sample_times)
    attitude = Slerp(qt, Rotation.from_quat(q))
    valid = np.isfinite(rate_grid).all(axis=1) & bracket_valid(qt, sample_times)
    output = np.full_like(rate_grid, np.nan)
    output[valid] = ((initial_sensor_to_world*q0.inv()*attitude(sample_times[valid]))
                     .apply(rate_grid[valid]))
    return output


def anti_alias(rate):
    sections = butter(P.lowpass_order, P.lowpass_hz, fs=P.rotation_grid_hz, output='sos')
    result = np.full_like(rate, np.nan)
    for start, end in consecutive(np.isfinite(rate).all(axis=1)):
        if end-start >= P.rotation_grid_hz:
            result[start:end] = sosfiltfilt(sections, rate[start:end], axis=0)
    return result


def welch_matrix(samples):
    """One-sided CSD matrix E[z z*]. Rows are non-conjugated signals."""
    n = P.welch_segment_samples
    hop = n-P.welch_overlap_samples
    starts = range(0, len(samples)-n+1, hop)
    blocks = [samples[i:i+n] for i in starts if np.isfinite(samples[i:i+n]).all()]
    if not blocks:
        empty = np.full((len(FREQUENCIES), samples.shape[1], samples.shape[1]), np.nan+0j)
        return empty, 0, len(starts)
    window = windows.hann(n, sym=False)
    blocks = np.asarray(blocks)
    fft = np.fft.rfft((blocks-blocks.mean(axis=1, keepdims=True))*window[None, :, None], axis=1)
    spectrum = np.einsum('kfi,kfj->fij', fft, fft.conj()) / (len(blocks)*P.analysis_hz*(window@window))
    spectrum[1:-1] *= 2
    return spectrum, len(blocks), len(starts)


def spectra(event, quiet):
    matrix, count, planned = welch_matrix(event)
    static, quiet_count, _ = welch_matrix(quiet)
    sxx = matrix[:, :3, :3]
    syx = matrix[:, 3:, :3]
    out = matrix[:, 3:, 3:]
    xx = np.diagonal(sxx, axis1=1, axis2=2).real
    yy = np.diagonal(out, axis1=1, axis2=2).real
    cross = np.diagonal(syx, axis1=1, axis2=2)
    noise = np.diagonal(static[:, :3, :3], axis1=1, axis2=2).real
    floor = np.maximum(P.minimum_input_noise_ratio*noise, P.minimum_input_peak_fraction*np.max(xx[IN_BAND], axis=0))
    with np.errstate(divide='ignore', invalid='ignore'):
        ratio = np.sqrt(yy/xx)
        h1 = abs(cross/xx)
        coherence = np.clip(abs(cross)**2/(xx*yy), 0, 1)
    excited = np.isfinite(xx) & (xx > 0) & (xx >= floor)
    coherent = np.isfinite(coherence) & (coherence >= P.minimum_squared_coherence)
    valid = excited & coherent & IN_BAND[:, None] & (count >= P.minimum_siso_segments)
    bins = []
    mimo = []
    for i in np.flatnonzero(IN_BAND):
        reasons = [list(filter(None, (
            'too_few_welch_segments' if count < P.minimum_siso_segments else '',
            'no_quiet_noise_estimate' if quiet_count == 0 else '',
            'input_below_floor' if not excited[i, axis] else '',
            'low_or_undefined_coherence' if not coherent[i, axis] else '',
        ))) for axis in range(3)]
        bins.append(dict(hz=FREQUENCIES[i], input_psd=xx[i], output_psd=yy[i],
            quiet_input_psd=noise[i], input_floor=floor[i], transmissibility=ratio[i],
            h1_gain=h1[i], squared_coherence=coherence[i], excited=excited[i], valid=valid[i], exclusions=reasons))
        eigen = np.linalg.eigvalsh(sxx[i]) if np.isfinite(sxx[i]).all() else np.full(3, np.nan)
        noise_max = np.linalg.eigvalsh(static[i, :3, :3])[-1] if quiet_count else np.nan
        cond = eigen[-1]/eigen[0] if eigen[0] > 0 else np.inf
        eigen_floor = max(P.minimum_input_noise_ratio*noise_max, P.minimum_input_peak_fraction*eigen[-1])
        failures = list(filter(None, (
            'too_few_welch_segments' if count < P.minimum_mimo_segments else '',
            'input_matrix_ill_conditioned' if cond > P.maximum_mimo_condition else '',
            'weakest_input_direction_below_floor' if not eigen[0] >= eigen_floor else '',
            'input_axis_below_floor' if not excited[i].all() else '',
        )))
        row = dict(hz=FREQUENCIES[i], input_eigenvalues=eigen, condition=cond,
            minimum_eigenvalue_required=eigen_floor, exclusions=failures, gain=None, phase_deg=None)
        if not failures:
            h = np.linalg.solve(sxx[i], syx[i].conj().T).conj().T
            with np.errstate(divide='ignore', invalid='ignore'):
                multi = np.clip(np.diag(h @ syx[i].conj().T).real/yy[i], 0, 1)
            row['squared_multiple_coherence'] = multi
            if np.isfinite(multi).all() and (multi >= P.minimum_squared_coherence).all():
                row.update(gain=abs(h), phase_deg=np.angle(h, deg=True))
            else:
                failures.append('low_output_multiple_coherence')
        row['status'] = 'identified' if row['gain'] is not None else 'UNIDENTIFIABLE'
        mimo.append(row)
    return dict(event_welch_segments=count, planned_event_welch_segments=planned, quiet_welch_segments=quiet_count,
        psd_units='(deg/s)^2/Hz', frequency_bins=bins, mimo_output_rows_input_columns=mimo)


def rms(v):
    return np.sqrt(np.mean(v*v, axis=0))


def vector_energy(v):
    return float(np.mean(np.sum(v*v, axis=1)))


def time_domain(err, base, quiet, after):
    mask = np.isfinite(np.column_stack((err, base))).all(axis=1)
    complete_after = np.isfinite(after).all()
    mean_error = np.nanmean(quiet, axis=0)
    measured = err[mask]
    adjusted = measured-mean_error
    excitation = base[mask]
    input_energy = vector_energy(excitation)
    condition = np.isfinite(after).all(axis=1) & (np.linalg.norm(after, axis=1) <= P.recovery_threshold_deg)
    recovery = next((i/P.analysis_hz for i,j in consecutive(condition)
                     if (j-i-1)/P.analysis_hz >= P.recovery_dwell_s), None)
    integral = (np.trapz(np.sum(after*after, axis=1), dx=1/P.analysis_hz) if complete_after else None)
    with np.errstate(divide='ignore', invalid='ignore'):
        axis_gain = rms(adjusted)/rms(excitation)
        cost_axis = (np.trapz(after**2, dx=1/P.analysis_hz, axis=0)
                     / np.trapz(excitation**2, dx=1/P.analysis_hz, axis=0) if complete_after and mask.all() else None)
    return dict(samples=int(mask.sum()), requested_samples=len(mask), bias_removed_from_error_deg=mean_error,
        rms_base_rotation_deg=rms(excitation), peak_base_rotation_deg=np.max(abs(excitation),axis=0),
        normalized_so3_axis=axis_gain, normalized_so3_overall=np.sqrt(vector_energy(adjusted)/input_energy),
        normalized_recovery_cost_axis=cost_axis,
        normalized_recovery_cost_overall=(integral/np.trapz(np.sum(excitation**2, axis=1), dx=1/P.analysis_hz)
                                         if integral is not None and mask.all() else None),
        recovery_window_complete=complete_after, recovery_time_s=recovery,
        recovery_status=('recovered' if recovery is not None
                         else 'not_recovered_within_window' if complete_after else 'incomplete_window'))


def legacy_metrics(error, after):
    valid = np.isfinite(error).all(axis=1)
    v = error[valid]
    frequency_power = None
    if valid.all() and len(v) >= P.analysis_hz:
        f, psd = welch(v,fs=P.analysis_hz,axis=0,window='hann',nperseg=len(v))
        df = f[1]-f[0]
        frequency_power = dict(bin_hz=df, below_0_5_hz=np.sum(psd[(f>0)&(f<.5)],axis=0)*df,
                              band_0_5_to_5_hz=np.sum(psd[(f>=.5)&(f<=5.)],axis=0)*df)
    good = np.isfinite(after).all(axis=1) & (np.linalg.norm(after, axis=1) <= P.recovery_threshold_deg)
    first = next((i/P.analysis_hz for i,j in consecutive(good)
                  if (j-i-1)/P.analysis_hz >= P.recovery_dwell_s), None)
    return dict(axis_rmse_deg=rms(v), axis_max_abs_deg=np.max(abs(v),axis=0), axis_std_deg=np.std(v,axis=0),
                band_power_deg2=frequency_power, recovery_time_s=first, window_samples=len(v))


def evaluate(directory, mounts):
    run = read_json(directory/'dual_imu_report.json')
    if run.get('source') != 'REAL_HARDWARE' or run.get('outcome') != 'motion_complete':
        raise ValueError(f'{directory}: expected complete physical trial')
    plan = read_json(directory/'motion_parent_configuration.json')['plan']
    capture = plan['imu_reference']['sample']
    active = {r['command_seq']:r for r in read_rows(directory/'parent_reference_details.jsonl')
              if r['target_request']['phase'] == 'stabilize'}
    epoch = next(iter(active.values()))['target_request']['ns']
    feedback = Counter(active[r['command_seq']]['attitude'].get('attitude_feedback', {}).get('used', 'native')
                       for r in read_rows(directory/'tracking.jsonl') if r['phase'] == 'stabilize')
    by_sensor = {sensor: [] for sensor in SENSORS}
    for row in read_rows(directory/'raw_imu.jsonl'):
        by_sensor[row['sensor']].append(row)
    orientation, rates, quality = {}, {}, {}
    for sensor, rows in by_sensor.items():
        qt, q, q_info = stream(rows, 'orientation_xyzw', 'orientation_covariance', epoch)
        gt, g, g_info = stream(rows, 'gyro_rad_s', 'angular_velocity_covariance', epoch)
        quiet = (gt >= P.bias_window_s[0]) & (gt < P.bias_window_s[1])
        if quiet.sum() < P.analysis_hz:
            raise ValueError(f'{directory}: insufficient quiet gyro samples for {sensor}')
        bias = np.median(g[quiet], axis=0)
        rates[sensor] = (gt, np.rad2deg(g-bias))
        orientation[sensor] = (qt, q)
        quality[sensor] = dict(raw_packets=len(rows), quaternion=q_info, gyro=g_info,
                               bias_gyro_rad_s=bias, gyro_bias_samples=int(quiet.sum()))
    (start, end), other = disturbance(*rates['base'])
    r0 = Rotation.from_euler('xyz', plan['initial_pose_m_rad'][3:])
    cap = {sensor: Rotation.from_quat(capture[sensor+'_q_xyzw']) for sensor in SENSORS}
    birth = {'base': Rotation.identity(), 'platform': r0}
    grid = time_grid(0., run['stages'][-1]['elapsed_s'], P.rotation_grid_hz)
    worlds = []
    for sensor in SENSORS:
        w = world_rate(grid, *rates[sensor], *orientation[sensor], birth[sensor]*mounts[sensor], cap[sensor])
        worlds.append(anti_alias(w))
    step = P.rotation_grid_hz//P.analysis_hz
    t_rate, both = grid[::step], np.column_stack(worlds)[::step]
    event = both[(t_rate >= start)&(t_rate <= end)]
    static = both[(t_rate >= start+P.quiet_zone_relative_s[0])&(t_rate < start+P.quiet_zone_relative_s[1])]
    event_times = time_grid(start, end)
    offsets = time_grid(start+P.offset_zone_relative_s[0], start+P.offset_zone_relative_s[1])
    recovery = time_grid(end, end+P.recovery_horizon_s)
    bt, bq = orientation['base']
    sample = offsets[bracket_valid(bt, offsets)]
    qb_rest = Slerp(bt, Rotation.from_quat(bq))(sample).mean()
    cb = mounts['base']
    cp = mounts['platform']
    base_angle = resampler(*orientation['base'], lambda q: (cb*qb_rest.inv()*q*cb.inv()).as_rotvec(degrees=True))
    error = resampler(*orientation['platform'],
        lambda q: (r0*(r0*cp*cap['platform'].inv()*q*cp.inv()).inv()).as_rotvec(degrees=True))
    z90 = Rotation.from_euler('z', 90, degrees=True)
    legacy = resampler(*orientation['platform'],
        lambda q: (r0*(r0*z90*cap['platform'].inv()*q*z90.inv()).inv()).as_rotvec(degrees=True))
    return dict(directory=str(directory), source=run['source'], raw_recording_complete=run['recording_complete'],
        mode=read_json(directory/'ab_meta.json')['mode'], controller_architecture=run.get('architecture'),
        active_feedback_selected=dict(feedback),
        initial_steps=np.rint(plan['initial_steps']).astype(int),
        sensor_quality=quality, rate_valid_event_samples=int(np.isfinite(event).all(axis=1).sum()),
        rate_event_grid_samples=len(event), disturbance_s=[start,end], other_base_motion_intervals_s=other,
        time_domain=time_domain(error(event_times),base_angle(event_times),error(offsets),error(recovery)),
        legacy_native_z90=legacy_metrics(legacy(event_times),legacy(recovery)),
        frequency=spectra(event,static))


def improvement(a, b, db_factor=20):
    if a is None or b is None or not np.isfinite([a,b]).all() or a <= 0:
        return dict(A=a,B=b,improvement_percent=None,suppression_improvement_db=None)
    return dict(A=a,B=b,improvement_percent=(a-b)/a*100,
                suppression_improvement_db=db_factor*np.log10(a/b) if b > 0 else None)


def band_improvement(a, b):
    row = improvement(a, b)
    for key, value in (('A', a), ('B', b)):
        row[key+'_suppression_percent'] = (1-value)*100 if value is not None else None
        row[key+'_suppression_db'] = -20*np.log10(value) if value is not None and value > 0 else None
    return row


def compare(a, b):
    af = a['frequency']['frequency_bins']
    bf = b['frequency']['frequency_bins']
    table = []
    for i, (fa, fb) in enumerate(zip(af,bf)):
        common_input = np.asarray(fa['excited']) & np.asarray(fb['excited'])
        common = np.asarray(fa['valid']) & np.asarray(fb['valid'])
        table.append(dict(hz=fa['hz'], common_excitation=common_input, common_valid=common,
            axis_improvement=[improvement(fa['transmissibility'][k],fb['transmissibility'][k]) if common[k] else None for k in range(3)]))
    axis_summary = {}
    eligible_a,eligible_b = [],[]
    for k, axis in enumerate(AXES):
        indices = [i for i,row in enumerate(table) if row['common_valid'][k]]
        eligible = len(indices)>=P.minimum_axis_summary_bins
        a_samples = [af[i]['transmissibility'][k] for i in indices]
        b_samples = [bf[i]['transmissibility'][k] for i in indices]
        gains = band_improvement(rms(np.array(a_samples)),rms(np.array(b_samples))) if eligible else band_improvement(None,None)
        if eligible:
            eligible_a.append(gains['A'])
            eligible_b.append(gains['B'])
        axis_summary[axis] = dict(valid_hz=[table[i]['hz'] for i in indices],
            common_excitation_hz=[r['hz'] for r in table if r['common_excitation'][k]],
            status='available' if eligible else 'INSUFFICIENT_COMMON_BINS', **gains)
    all_axes = len(eligible_a)==3
    at, bt = a['time_domain'],b['time_domain']
    joint_mimo = [x['hz'] for x,y in zip(a['frequency']['mimo_output_rows_input_columns'],
                  b['frequency']['mimo_output_rows_input_columns']) if x['status']==y['status']=='identified']
    return dict(frequency_bins=table, band_transmissibility_by_axis=axis_summary,
        band_overall_equal_weight_axes=dict(status='available' if all_axes else 'INCOMPLETE_THREE_AXIS_SUPPORT',
            **(band_improvement(rms(np.array(eligible_a)),rms(np.array(eligible_b))) if all_axes else band_improvement(None,None))),
        common_mimo_identifiable_hz=joint_mimo,
        normalized_so3_overall=improvement(at['normalized_so3_overall'],bt['normalized_so3_overall']),
        normalized_so3_axis={name:improvement(at['normalized_so3_axis'][i],bt['normalized_so3_axis'][i])
                             for i,name in enumerate(AXES)},
        recovery_cost_overall=improvement(at['normalized_recovery_cost_overall'],bt['normalized_recovery_cost_overall'],10),
        recovery_cost_axis={name:improvement(at['normalized_recovery_cost_axis'][i],bt['normalized_recovery_cost_axis'][i],10)
                            for i,name in enumerate(AXES)}
                            if at['normalized_recovery_cost_axis'] is not None and bt['normalized_recovery_cost_axis'] is not None else None,
        recovery_time_improvement_percent=improvement(at['recovery_time_s'],bt['recovery_time_s'])['improvement_percent'],
        recovery_time_s=dict(A=at['recovery_time_s'],B=bt['recovery_time_s']))


def clean(value):
    if isinstance(value, dict):
        return {key:clean(v) for key,v in value.items()}
    if isinstance(value, (np.ndarray, tuple, list)):
        return [clean(v) for v in value]
    if isinstance(value, np.generic):
        return clean(value.item())
    if isinstance(value, float) and not np.isfinite(value):
        return None
    return value


def frequency_plot(out, trials, selection, comparison):
    fig, panel = plt.subplots(3, 2, figsize=(11,8), layout='constrained', sharex=True)
    f = FREQUENCIES[IN_BAND]
    for k, axis in enumerate(AXES):
        common = np.array([row['common_valid'][k] for row in comparison['frequency_bins']])
        for key, label, color in ((selection,'Selected A','#23588a'),('B','B Dual Gyro','#b44935')):
            bins = trials[key]['frequency']['frequency_bins']
            t = np.array([v['transmissibility'][k] for v in bins])
            coh = np.array([v['squared_coherence'][k] for v in bins])
            with np.errstate(divide='ignore', invalid='ignore'):
                gain_db = 20*np.log10(t)
            panel[k,0].plot(f,gain_db,':',color=color,alpha=.40)
            panel[k,0].plot(f[common],gain_db[common],'o',color=color,label=label if k==0 else None)
            panel[k,1].plot(f,coh,color=color,label=label if k==0 else None)
            weak=[i for i,v in enumerate(bins) if not v['excited'][k]]
            panel[k,1].plot(f[weak],coh[weak],'x',color=color,alpha=.55)
        panel[k,0].set_ylabel(f'{axis.capitalize()} (dB)')
        panel[k,1].set_ylabel(f'{axis.capitalize()} coherence')
        panel[k,1].set_ylim(-.03,1.04)
        panel[k,1].axhline(P.minimum_squared_coherence,color='.4',linestyle='--',linewidth=.8)
        if not common.any():
            panel[k,0].text(.04,.92,'No common valid bins',transform=panel[k,0].transAxes,va='top')
        for ax in panel[k]: ax.grid(alpha=.25)
    panel[0,0].set_title('Transmissibility · filled markers are shared valid bins')
    panel[0,1].set_title('Coherence · × marks weak input')
    panel[0,1].legend()
    for ax in panel[-1]: ax.set_xlabel('Frequency (Hz)')
    fig.savefig(out/'frequency_transmissibility.png',dpi=155)
    plt.close(fig)


def metric_plot(out, trials, selection):
    fig, panel = plt.subplots(1,3,figsize=(13,4.6),layout='constrained')
    colors = ('#7396b3','#23588a','#b44935')
    for i, ((key, trial), color) in enumerate(zip(trials.items(),colors)):
        t = trial['time_domain']
        label = key + (' (selected)' if key == selection else '')
        offset = (i-1)*.24
        panel[0].bar(np.arange(4)+offset,np.r_[t['normalized_so3_axis'],t['normalized_so3_overall']],.22,label=label,color=color)
        panel[1].bar(np.arange(3)+offset,trial['legacy_native_z90']['axis_rmse_deg'],.22,color=color)
        recovery = t['normalized_recovery_cost_axis']
        if recovery is not None:
            panel[2].bar(np.arange(4)+offset,np.r_[recovery,t['normalized_recovery_cost_overall']],.22,color=color)
    for ax,title,ylabel in zip(panel,('Normalized SO(3) gain','Native Platform attitude RMSE','Normalized recovery energy'),
                               ('RMS error / Base RMS','Absolute error (deg)','Recovery / input angle energy')):
        ax.set_title(title)
        ax.set_ylabel(ylabel)
        ax.grid(axis='y',alpha=.22)
    for ax in (panel[0],panel[2]): ax.set_xticks(range(4),('Roll','Pitch','Yaw','Overall'))
    panel[1].set_xticks(range(3),('Roll','Pitch','Yaw'))
    panel[0].legend(fontsize=9)
    fig.savefig(out/'axis_metrics.png',dpi=155)
    plt.close(fig)


def main():
    parser = ArgumentParser(description=__doc__)
    for option in ('a-original','a-repeat','b','calibration','out'):
        parser.add_argument('--'+option,type=Path,required=True)
    args = parser.parse_args()
    calibration = read_json(args.calibration)
    mounts = {}
    for sensor, field in (('base','C_B_IB'),('platform','C_P_IP')):
        r = np.array(calibration[field])
        if r.shape != (3,3) or not np.allclose(r.T@r,np.eye(3),atol=1e-6) or not np.isclose(np.linalg.det(r),1.):
            raise ValueError(f'invalid rotation {field}')
        mounts[sensor] = Rotation.from_matrix(r)
    directories = (args.a_original,args.a_repeat,args.b)
    if len({p.resolve() for p in directories}) != 3:
        parser.error('the three trials must be distinct')
    if any(args.out.resolve().is_relative_to(p.resolve()) for p in directories):
        parser.error('write derived files outside every raw trial directory')
    trials = {key:evaluate(path,mounts) for key,path in zip(('A_original','A_repeat','B'),directories)}
    if [trial['mode'] for trial in trials.values()] != ['A','A','B']:
        parser.error('expected two completed A runs and one completed B run')
    selection = max(('A_original','A_repeat'),key=lambda key:trials[key]['time_domain']['normalized_so3_overall'])
    comparisons = {key:compare(trials[key],trials['B']) for key in ('A_original','A_repeat')}
    result = dict(protocol=asdict(P),axis_order=AXES,calibration=str(args.calibration.resolve()),
        calibration_rotations={sensor:rotation.as_matrix() for sensor,rotation in mounts.items()},
        calibration_clock_offsets_applied=False,hardware_write_count=0,
        selection=dict(selected=selection,criterion='largest whole-episode normalized SO(3) overall gain among the two A trials',
                       scope='outcome-selected descriptive contrast; separate comparison against the other A is retained'),
        evaluation_world='each trial initial mechanical Base W, platform registered by captured FK R_WP0',
        case_study_only=True,trials=trials,comparisons=comparisons)
    args.out.mkdir(parents=True,exist_ok=False)
    (args.out/'metrics.json').write_text(json.dumps(clean(result),indent=2,allow_nan=False)+'\n')
    frequency_plot(args.out,trials,selection,comparisons[selection])
    metric_plot(args.out,trials,selection)
    print(json.dumps(clean(dict(selection=selection,
        gain={k:v['time_domain']['normalized_so3_overall'] for k,v in trials.items()},
        common_band=comparisons[selection]['band_transmissibility_by_axis'],
        common_mimo_hz=comparisons[selection]['common_mimo_identifiable_hz'],
        output_dir=str(args.out.resolve()),hardware_write_count=0)),indent=2))


if __name__ == '__main__':
    main()
