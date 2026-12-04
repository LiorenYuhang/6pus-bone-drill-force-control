"""Read-only real M1 regression analysis after collection has stopped.

No serial access. Original JSONL is never modified; all metrics use unshifted time.
"""
import argparse
import csv
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from parent_realtime_diagnosis.analyze_history import harmonic, lag_correlation


def read(path):
    return [json.loads(line) for line in path.open()] if path.exists() else []


def distribution(values):
    a = np.asarray(values, dtype=float)
    a = a[np.isfinite(a)]
    if not len(a):
        return None
    return dict(n=len(a), mean=float(a.mean()), p50=float(np.percentile(a, 50)),
                p95=float(np.percentile(a, 95)), p99=float(np.percentile(a, 99)),
                max=float(a.max()), over20=int((a > 20).sum()),
                over40=int((a > 40).sum()), over100=int((a > 100).sum()))


def tracking(rows, axis):
    stamp = np.array([r['target_timestamp_ns'] for r in rows], np.int64)
    t = (stamp-stamp[0])*1e-9
    elapsed = np.array([r['attitude']['m1_trial_elapsed_s'] for r in rows])
    target = np.array([r['target_pose_m_rad'][axis] for r in rows])
    actual = np.array([r['actual_pose_m_rad'][axis] for r in rows])
    result = dict(samples=len(rows), covered_s=float(elapsed[-1]-elapsed[0]),
                  last_trial_elapsed_s=float(elapsed[-1]),
                  completed_duration=bool(elapsed[-1] >= 59.9),
                  fk_peak_to_peak_mm=float(np.ptp(actual)*1000))
    for name, mask in [('full', np.ones(len(t), bool)),
                       ('steady_5_to_55s', (elapsed >= 5) & (elapsed <= 55))]:
        if mask.sum() < 10:
            result[name] = None
            continue
        hd = harmonic(t[mask], target[mask]); ha = harmonic(t[mask], actual[mask])
        phase = float(np.arctan2(np.sin(hd['phase_rad']-ha['phase_rad']),
                                np.cos(hd['phase_rad']-ha['phase_rad'])))
        result[name] = dict(samples=int(mask.sum()),
            rmse_mm=float(np.sqrt(np.mean((actual[mask]-target[mask])**2))*1000),
            amplitude_ratio=ha['amplitude_m']/hd['amplitude_m'],
            attenuation_percent=100*(1-ha['amplitude_m']/hd['amplitude_m']),
            phase_lag_deg=float(np.rad2deg(phase)), phase_equivalent_lag_ms=phase/np.pi*1000,
            desired=hd, actual=ha,
            diagnostic_cross_correlation=lag_correlation(t[mask], target[mask], actual[mask]))
    return result


def performance(parent, child):
    p = {name: distribution([(r[b]-r[a])/1e6 for r in parent])
         for name, a, b in [('cycle_ms', 'cycle_start_ns', 'cycle_end_ns'),
                            ('work_ms', 'cycle_start_ns', 'work_end_ns'),
                            ('reference_ms', 'reference_start_ns', 'reference_end_ns')]}
    p['process_cpu_ms'] = distribution([r['process_cpu_duration_ns']/1e6 for r in parent])
    p['thread_cpu_ms'] = distribution([r['thread_cpu_duration_ns']/1e6 for r in parent])
    p['publish_interval_ms'] = distribution([r['publish_interval_ns']/1e6 for r in parent
                                            if r['publish_interval_ns'] is not None])
    c = dict(start_interval_ms=distribution(np.diff([r['cycle_start_ns'] for r in child])/1e6),
             callback_work_ms=distribution([r['callback_duration_ms'] for r in child]),
             process_cpu_ms=distribution([r['process_cpu_duration_ns']/1e6 for r in child]),
             publish_to_receive_ms=distribution([(r['child_receive_ns']-r['reference_publish_ns'])/1e6 for r in child]),
             receive_to_cycle_ms=distribution([(r['cycle_start_ns']-r['child_receive_ns'])/1e6 for r in child]))
    return dict(parent=p, child=c,
        parent_imu_age_ms={n: distribution([r['imu_age_ms'][n] for r in parent]) for n in ['base','platform']},
        child_imu_age_ms={n: distribution([r['imu_age_ms'][n] for r in child]) for n in ['base','platform']},
        parent_queue_max=max((r['queue_depth'] for r in parent), default=None),
        child_queue_max=max((r['queue_depth'] for r in child), default=None),
        parent_work_over20_count=sum(r['work_end_ns']-r['cycle_start_ns'] > 20_000_000 for r in parent),
        child_work_over20_count=sum(r['callback_duration_ms'] > 20 for r in child),
        deadline_counter_semantics='Native cumulative counters retained in raw logs; local counts recomputed per trial. Strict >20ms interval includes sleep/scheduling jitter.')


def dynamic_response(path):
    """Per-axis 0.5 Hz AC response; no unmeasured mounting calibration fitted."""
    rows = list(csv.DictReader(path.open()))
    t = (np.array([int(r['state_stamp_ns']) for r in rows], np.int64)-int(rows[0]['state_stamp_ns']))*1e-9
    result = {'semantics': 'Sensor axes are uncalibrated. Harmonics/correlations are diagnostic, not mechanical-frame error or independent accuracy. No fitted lag is applied.'}
    def values(prefix):
        return np.array([[float(r[prefix+str(i)]) if r[prefix+str(i)] else np.nan for i in [1,2,3]] for r in rows])
    def acceleration_harmonic(t, y):
        h=harmonic(t,y)
        return dict(amplitude_m_s2=h['amplitude_m'],phase_rad=h['phase_rad'],residual_rms_m_s2=h['residual_rms_m'])
    fk = values('a_B_m_s2_')
    result['fk_acceleration_harmonics'] = []
    for i in range(3):
        ok = np.isfinite(fk[:,i]); result['fk_acceleration_harmonics'].append(acceleration_harmonic(t[ok],fk[ok,i]) if ok.sum()>10 else None)
    for sensor in ['base','platform']:
        vals = np.array([[float(r[f'{sensor}_linear_acceleration_{axis}']) if r[f'{sensor}_linear_acceleration_{axis}'] else np.nan for axis in 'xyz'] for r in rows])
        result[sensor+'_raw_acceleration_harmonics'] = []
        corr = np.full((3,3),np.nan)
        for i in range(3):
            ok=np.isfinite(vals[:,i]); result[sensor+'_raw_acceleration_harmonics'].append(acceleration_harmonic(t[ok],vals[ok,i]) if ok.sum()>10 else None)
            for j in range(3):
                mask = np.isfinite(vals[:,i]) & np.isfinite(fk[:,j])
                if mask.sum()>10 and np.std(vals[mask,i])>1e-12 and np.std(fk[mask,j])>1e-12:
                    corr[i,j]=np.corrcoef(vals[mask,i],fk[mask,j])[0,1]
        result[sensor+'_unshifted_accel_correlation_sensor_rows_fk_columns']=corr.tolist()
    return result


def feedback_quality(path):
    records=read(path);result={'messages':len(records)}
    for name in ['raw_steps','currents_ma','forces_g_raw','temperatures_c','fault_codes']:
        arrays=[r['raw'][name] for r in records if name in r['raw']]
        values=np.asarray(arrays)
        result[name]=dict(messages_with_field=len(arrays),minimum=values.min(0).tolist(),maximum=values.max(0).tolist()) if len(arrays) else {'messages_with_field':0}
    result['nonzero_fault_messages']=sum(any(r['raw'].get('fault_codes',[])) for r in records)
    result['invalid_force_messages']=sum(not all(r['raw'].get('force_valid',[])) for r in records)
    seq=[r['raw']['uart_cycle_sequence'] for r in records]
    delta=np.diff(seq);result['uart_sequence_gaps']=int(np.sum(np.maximum(delta-1,0)))
    result['uart_sequence_duplicate_or_reordered']=int(np.sum(delta<=0))
    result['rx_scan_span_ms']=distribution([np.ptp(r['raw']['per_axis_rx_done_monotonic_ns'])/1e6 for r in records])
    result['source_values']=sorted({r['raw']['source'] for r in records})
    result['loss_semantics']='UART sequence gaps detect missing feedback groups; local recorder sequence cannot prove absence of IMU driver/DDS loss.'
    return result


def terminal_hold(rows, settings):
    hold=[r for r in rows if r['phase']=='final_hold' and r.get('actual_pose_m_rad') is not None]
    if not hold:return {'samples':0}
    counts=dict(position_ok=0,velocity_ok=0,z_ok=0,all_ok=0);start=None;longest=0.
    for r in hold:
        pos=max(map(abs,r['position_error_steps']))<=settings['tolerance_steps']+1e-9
        vel=max(map(abs,r['pid']['joint_velocity_m_s']))<=settings['velocity_tolerance_m_s']
        z=abs(r['actual_pose_m_rad'][2]-r['target_pose_m_rad'][2])<=settings['z_tolerance_m']
        counts['position_ok']+=pos;counts['velocity_ok']+=vel;counts['z_ok']+=z
        if pos and vel and z:
            counts['all_ok']+=1
            if start is None:start=r['ns']
            longest=max(longest,(r['ns']-start)*1e-9)
        else:start=None
    return dict(samples=len(hold),covered_s=(hold[-1]['ns']-hold[0]['ns'])/1e9,**counts,
        longest_all_conditions_s=longest,required_continuous_s=settings['settle_seconds']+settings['hold_seconds'],
        settings=settings,last_position_error_steps=hold[-1]['position_error_steps'],
        last_z_error_m=hold[-1]['actual_pose_m_rad'][2]-hold[-1]['target_pose_m_rad'][2])


def session_integrity(run):
    control=run/'control';raw=next((run/'raw').glob('*/metadata.json')).parent
    c=read(control/'child_perf_cycles.jsonl');t=read(control/'tracking.jsonl')
    missing=sorted({r['uart_cycle_sequence'] for r in c}-{r['uart_cycle_sequence'] for r in t})
    joint=read(raw/'joint_feedback.jsonl');seq=[r['raw']['uart_cycle_sequence'] for r in joint]
    result=dict(child_normal_cycles=len(c),bridge_tracking_cycles=len(t),
        bridge_missing_uart_sequences=missing,
        missing_child_events=[r for r in c if r['uart_cycle_sequence'] in missing],
        joint_feedback_messages=len(joint),joint_uart_sequence_gaps=int(np.sum(np.maximum(np.diff(seq)-1,0))),imu={})
    for name in ['base_imu','platform_imu']:
        records=read(raw/(name+'.jsonl'));headers=np.array([r['ros_header_ns'] for r in records],np.int64)
        mono=np.array([r['monotonic_ns'] for r in records],np.int64)
        result['imu'][name]=dict(messages=len(records),header_gap_ms=distribution(np.diff(headers)/1e6),
            callback_gap_ms=distribution(np.diff(mono)/1e6),nonincreasing_header_count=int(np.sum(np.diff(headers)<=0)))
    result['loss_semantics']='Writer dropped=0 does not prove end-to-end delivery. No IMU device TID is exposed; source-level missing sample count is unavailable.'
    return result


def main(run, original, out=None):
    out=out or run/'regression_analysis';out.mkdir(exist_ok=False)
    control=run/'control';rows=read(control/'tracking.jsonl')
    parent=read(control/'parent_cycles.jsonl');child=read(control/'child_perf_cycles.jsonl');gc=read(control/'parent_gc.jsonl')
    native=json.loads((run/'experiment_report.json').read_text())
    raw=next((run/'raw').glob('*/summary.json'));summary=json.loads(raw.read_text())
    overall=dict(run=str(run.resolve()),evidence='REAL_HARDWARE',native_outcome=native['outcome'],
        native_error=native.get('error'),parent_error=native.get('parent_error'),
        hardware_write_count=native.get('hardware_write_count'),
        recording={k:native.get(k) for k in ['recording','bridge_recording','recording_complete']},
        parent_performance_recording=json.loads((control/'parent_perf_health.json').read_text()),
        collector_summary=summary,nominal_period_ms=20,trials={})
    settings=json.loads((control/'motion_parent_configuration.json').read_text())['config']['motion_settings']
    overall['terminal_hold']=terminal_hold(rows,settings)
    overall['whole_session_performance']=performance(parent,child)
    overall['whole_session_generation2_gc']=[{**g,'duration_ms':(g['end_ns']-g['start_ns'])/1e6} for g in gc if g['generation']==2]
    k=max(range(1,len(parent)),key=lambda i:parent[i]['publish_interval_ns'])
    longest=parent[k];previous=parent[k-1]
    overall['longest_publish_gap']=dict(previous_cycle=previous,current_cycle=longest,
        overlapping_gc=[g for g in gc if g['start_ns']<longest['reference_publish_ns'] and g['end_ns']>previous['reference_publish_ns']])
    broad=json.loads((run/'analysis/summary.json').read_text())
    for axis in range(3):
        ident='M1-B-'+'XYZ'[axis];trial=[r for r in rows if r.get('attitude',{}).get('m1_trial')==ident and r.get('actual_pose_m_rad') is not None]
        if not trial:
            overall['trials'][ident]={'status':'NOT_EXECUTED'};continue
        lo=min(r['reference_timestamp_ns'] for r in trial);hi=max(r['target_timestamp_ns'] for r in trial)+20_000_000
        pp=[r for r in parent if lo<=r['reference_publish_ns']<hi]
        cc=[r for r in child if lo<=r['cycle_start_ns']<hi]
        stats=tracking(trial,axis);stats['status']='COMPLETED' if stats['completed_duration'] else 'PARTIAL'
        stats['performance']=performance(pp,cc)
        stats['generation2_gc']=[{**g,'duration_ms':(g['end_ns']-g['start_ns'])/1e6} for g in gc if g['generation']==2 and lo<=g['start_ns']<hi]
        stats['raw_summary']=broad['trials'][ident]
        stats['feedback_quality']=feedback_quality(run/'trials'/ident/'joint_feedback.jsonl')
        stats['dynamic_response']=dynamic_response(run/'trials'/ident/'analysis/derivatives/dynamic_comparison.csv')
        stats['feedback_timing']=dict(rx_scan_span_ms=distribution([np.ptp(r['feedback_rx_ns'])/1e6 for r in trial]),
            child_minus_parent_reference_ms=distribution([(r['target_timestamp_ns']-r['reference_timestamp_ns'])/1e6 for r in trial]))
        overall['trials'][ident]=stats
    old=[r for r in read(original/'control/tracking.jsonl') if r.get('attitude',{}).get('m1_trial')=='M1-B-X' and r.get('actual_pose_m_rad') is not None]
    overall['original_bx']=tracking(old,0)
    fault=control/'fault_snapshot.json'
    if fault.exists():
        f=json.loads(fault.read_text());imu=f['attitude']['imu'];stamp=f['fault_timestamp_ns']
        overall['fault']=dict(raw=f,imu_age_ms={n:(stamp-imu[n+'_timing']['latest_rx_ns'])/1e6 for n in ['base','platform']},
            gc_overlap=[g for g in gc if g['start_ns']<=stamp<=g['end_ns']])
    overall['m1_B_complete']=native['outcome']=='motion_complete' and all(v['status']=='COMPLETED' for v in overall['trials'].values())
    (out/'summary.json').write_text(json.dumps(overall,indent=2)+'\n')
    (out/'session_integrity.json').write_text(json.dumps(session_integrity(run),indent=2)+'\n')
    with (out/'performance.csv').open('x',newline='') as f:
        w=csv.writer(f);w.writerow(['trial','process','metric','n','mean_ms','p50_ms','p95_ms','p99_ms','max_ms','over20','over40','over100'])
        for ident,trial in overall['trials'].items():
            if 'performance' not in trial:continue
            for process in ['parent','child','parent_imu_age_ms','child_imu_age_ms']:
                for metric,s in trial['performance'][process].items():
                    if s:w.writerow([ident,process,metric,*[s[k] for k in ['n','mean','p50','p95','p99','max','over20','over40','over100']]])
    with (out/'tracking_comparison.csv').open('x',newline='') as f:
        w=csv.writer(f);w.writerow(['trial','window','rmse_mm','attenuation_percent','phase_lag_deg','phase_equivalent_lag_ms'])
        for ident,trial in [('original_BX',overall['original_bx']),*overall['trials'].items()]:
            for window in ['full','steady_5_to_55s']:
                m=trial.get(window)
                if m:w.writerow([ident,window,*[m[k] for k in ['rmse_mm','attenuation_percent','phase_lag_deg','phase_equivalent_lag_ms']]])
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axes=plt.subplots(2,1,figsize=(12,7),sharex=True)
    for label,data in [('original',old),('regression',[r for r in rows if r.get('attitude',{}).get('m1_trial')=='M1-B-X' and r.get('actual_pose_m_rad') is not None])]:
        if not data:continue
        t=np.array([r['attitude']['m1_trial_elapsed_s'] for r in data]);d=np.array([r['target_pose_m_rad'][0] for r in data]);a=np.array([r['actual_pose_m_rad'][0] for r in data])
        axes[0].plot(t,(a-d[0])*1000,label=label+' FK',lw=.8);axes[1].plot(t,(a-d)*1000,label=label+' unshifted error',lw=.8)
        if label=='regression':axes[0].plot(t,(d-d[0])*1000,label='regression Parent reference',ls='--')
    axes[0].set_ylabel('X delta mm');axes[1].set_ylabel('FK-reference mm');axes[1].set_xlabel('Trial elapsed s (no fitted time shift)')
    for ax in axes:ax.legend()
    fig.tight_layout();fig.savefig(out/'bx_before_after.png');plt.close(fig)
    fig,axes=plt.subplots(3,1,figsize=(12,9),sharex=True)
    if parent:
        t0=parent[0]['cycle_start_ns'];tp=np.array([r['reference_publish_ns']-t0 for r in parent])*1e-9;tc=np.array([r['cycle_start_ns']-t0 for r in child])*1e-9
        axes[0].plot(tp,[np.nan if r['publish_interval_ns'] is None else r['publish_interval_ns']/1e6 for r in parent],lw=.7)
        axes[1].plot(tc,[r['callback_duration_ms'] for r in child],lw=.7)
        for n in ['base','platform']:axes[2].plot(tc,[r['imu_age_ms'][n] for r in child],lw=.7,label=n)
        axes[0].axhline(20,color='grey',ls='--');axes[0].axhline(100,color='red',ls='--');axes[2].axhline(100,color='red',ls='--');axes[2].legend()
        axes[0].set_ylabel('Parent publish ms');axes[1].set_ylabel('Child work ms');axes[2].set_ylabel('IMU age ms');axes[2].set_xlabel('Host monotonic elapsed s')
        fig.tight_layout();fig.savefig(out/'realtime.png')
    plt.close(fig)
    print(json.dumps({k:overall[k] for k in ['native_outcome','m1_B_complete','hardware_write_count']},indent=2))
    return overall


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('run',type=Path);p.add_argument('--original',required=True,type=Path);p.add_argument('--out',type=Path);a=p.parse_args();main(a.run,a.original,a.out)
