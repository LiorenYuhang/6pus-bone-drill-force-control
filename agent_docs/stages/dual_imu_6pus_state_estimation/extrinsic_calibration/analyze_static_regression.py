"""Offline summary of the requested zero-reference native regression, no UART/ROS."""
import argparse,csv,json,sys
from pathlib import Path
from collections import Counter
import numpy as np
from common import ROOT,save,json_value
from prepare import prepare


def rows(path):
    return [json.loads(x) for x in Path(path).read_text().splitlines() if x.strip()] if Path(path).exists() else []


def stats(values):
    a=np.asarray(values,float)
    if not len(a):return dict(count=0)
    return dict(count=len(a),mean=float(a.mean()),p50=float(np.percentile(a,50)),
        p95=float(np.percentile(a,95)),p99=float(np.percentile(a,99)),maximum=float(a.max()),
        over20=int(sum(a>20)),over40=int(sum(a>40)),over100=int(sum(a>100)))


def csv_save(path,headers,table):
    with path.open('x') as stream:
        w=csv.writer(stream);w.writerow(headers);w.writerows(table)


def run(session,out):
    session=Path(session).resolve();out=Path(out).resolve();out.mkdir(parents=True,exist_ok=False)
    c=session/'control';report=json.loads((session/'experiment_report.json').read_text())
    track=rows(c/'tracking.jsonl');parent=rows(c/'parent_cycles.jsonl');child=rows(c/'child_perf_cycles.jsonl')
    if not track:raise ValueError('no tracking; inspect original startup failure instead')
    cfg=json.loads((c/'motion_parent_configuration.json').read_text())['config']['motion_settings']
    t=np.array([r['ns'] for r in track],np.int64);origin=int(t[0]);elapsed=(t-origin)*1e-9
    target=np.array([r['target_positions_steps'] for r in track]);actual=np.array([r['actual_positions_steps'] for r in track])
    vel=np.array([r['pid']['joint_velocity_m_s'] for r in track]);error=target-actual
    initial=np.array(report['plan']['initial_steps'])
    final=np.array([r['phase']=='final_hold' for r in track]);z=np.array([abs(r['actual_z_m']-r['target_z_m']) for r in track])
    pos_ok=np.abs(error).max(1)<=cfg['tolerance_steps']+1e-9
    velocity_ok=np.abs(vel).max(1)<=cfg['velocity_tolerance_m_s']
    z_ok=z<=cfg['z_tolerance_m'];settled=pos_ok&velocity_ok&z_ok
    since=None;longest=0.
    for stamp,good,is_final in zip(t,settled,final):
        if good and is_final:
            if since is None:since=stamp
            longest=max(longest,(stamp-since)*1e-9)
        else:since=None
    metrics={}
    metrics['parent_publish_interval_ms']=stats(np.diff([r['reference_publish_ns'] for r in parent])*1e-6)
    metrics['parent_work_ms']=stats([(r['work_end_ns']-r['cycle_start_ns'])*1e-6 for r in parent])
    metrics['child_start_interval_ms']=stats(np.diff([r['cycle_start_ns'] for r in child])*1e-6)
    metrics['child_callback_ms']=stats([r['callback_duration_ms'] for r in child])
    metrics['feedback_rx_interval_ms']=stats(np.diff([max(r['feedback_rx_ns']) for r in track])*1e-6)
    for name in ['base','platform']:metrics[name+'_imu_age_ms']=stats([r['imu_age_ms'][name] for r in child])
    timeline=[]
    for name in ['startup_timing.jsonl','parent_startup.jsonl','parent_lifecycle.jsonl','child_lifecycle.jsonl']:
        for r in rows(c/name):
            stamp=r.get('ns',r.get('end_ns'))
            if stamp is None:continue
            timeline.append(dict(file=name,event=r.get('event'),ns=stamp,
                duration_ms=(r.get('end_ns',stamp)-r['start_ns'])*1e-6 if 'start_ns' in r else None,
                motor_id=r.get('motor_id'),details=r))
    timeline.sort(key=lambda r:r['ns']);save(out/'startup_timeline.json',timeline)
    csv_save(out/'startup_timeline.csv',['file','event','monotonic_ns','relative_to_first_control_s','duration_ms','motor_id'],
        [[r['file'],r['event'],r['ns'],(r['ns']-origin)*1e-9,r['duration_ms'],r['motor_id']] for r in timeline])
    csv_save(out/'timing_metrics.csv',['metric','count','mean_ms','p50_ms','p95_ms','p99_ms','max_ms','over20','over40','over100'],
        [[name,*[v.get(k) for k in ['count','mean','p50','p95','p99','maximum','over20','over40','over100']]] for name,v in metrics.items()])
    csv_save(out/'hold_criteria.csv',['monotonic_ns','phase','max_error_steps','max_velocity_m_s','z_error_m','position_ok','velocity_ok','z_ok','settled'],
        [[int(t[i]),r['phase'],np.abs(error[i]).max(),np.abs(vel[i]).max(),z[i],bool(pos_ok[i]),bool(velocity_ok[i]),bool(z_ok[i]),bool(settled[i])] for i,r in enumerate(track)])
    raw=next((session/'raw').glob('*/metadata.json')).parent
    raw_summary=json.loads((raw/'summary.json').read_text());streams={}
    for name in ['base_imu','platform_imu','joint_feedback','control_tracking']:
        records=rows(raw/(name+'.jsonl'));stamps=np.array([r['monotonic_ns'] for r in records],np.int64)
        seq=[r['raw']['uart_cycle_sequence'] for r in records] if name=='joint_feedback' else []
        streams[name]=dict(count=len(records),duration_s=float((stamps[-1]-stamps[0])*1e-9) if len(stamps)>1 else 0,
            receipt_rate_hz=float((len(stamps)-1)*1e9/(stamps[-1]-stamps[0])) if len(stamps)>1 else None,
            first_uart_sequence=seq[0] if seq else None,last_uart_sequence=seq[-1] if seq else None,
            internal_sequence_missing=int(sum(max(0,b-a-1) for a,b in zip(seq,seq[1:]))) if seq else None)
    sys.path.insert(0,str(ROOT/'bone_ws/src/pus6_motor_driver'))
    from pus6_motor_driver.protocol import parse_frame
    writes=Counter()
    for r in rows(c/'serial_bytes.jsonl'):
        if r['direction']!='TX':continue
        f=parse_frame(bytes.fromhex(r['raw_hex']))
        if f.command==0x32:writes[hex(f.register_addr)]+=1
    data,_,spline=prepare(session,out,.15)
    with np.load(out/'fk_continuous.npz') as saved:
        fk={k:saved[k] for k in saved.files}
    pose=np.array([r['actual_pose_m_rad'] for r in track]);scan=np.array([max(r['feedback_rx_ns'])-min(r['feedback_rx_ns']) for r in track])*1e-6
    result=dict(session=str(session),source='REAL_HARDWARE',outcome=report['outcome'],error=report['error'],
        control_cycles=len(track),attempted_control_cycles=report['control_cycles'],native_feedback_rate_hz=(len(t)-1)*1e9/(t[-1]-t[0]),
        all_mode3_confirmed=report['all_mode3_confirmed'],all_mode0_exit_confirmed=report['all_mode0_exit_confirmed'],
        terminal=report['terminal_recovery'],serial_closed=report['serial_closed'],metrics=metrics,
        initial_steps=initial,actual_min_steps=actual.min(0),actual_max_steps=actual.max(0),
        actual_max_delta_from_start_steps=np.abs(actual-initial).max(0),reference_peak_to_peak_steps=np.ptp(target,axis=0),
        static_hold_limit_steps=2.,max_abs_current_ma=np.max(np.abs([r['currents_ma'] for r in track])),
        any_fault=bool(np.any([r['fault_codes'] for r in track])),scan_rx_span_ms=stats(scan),
        hold=dict(final_samples=int(sum(final)),position_failures=int(sum(final&~pos_ok)),
            velocity_failures=int(sum(final&~velocity_ok)),z_failures=int(sum(final&~z_ok)),
            max_abs_velocity_m_s=np.abs(vel[final]).max(0),max_z_error_m=z[final].max(),
            longest_settled_run_s=longest,required_settled_run_s=cfg['hold_seconds']+cfg['settle_seconds']),
        hardware_write_request_frames=sum(writes.values()),write_frames_by_start_register=dict(writes),
        streams=streams,collector_summary=raw_summary,child_recording=report['recording'],
        bridge_recording=report['bridge_recording'],parent_recording=json.loads((c/'parent_perf_health.json').read_text()),
        fk_peak_to_peak_xyz_m=np.ptp(pose[:,:3],axis=0),fk_peak_to_peak_rpy_rad=np.ptp(pose[:,3:],axis=0),
        stage_A_motion_executed=False,calibration=dict(T_P_IP=None,C_P_IP=None,l_P_m=None,
            covariance=None,fisher=None,heldout_validation=None,status='NOT_ESTIMATED_STATIC_ONLY',
            reason='native regression did not complete: '+str(report.get('error'))+'; static data is not Stage A rotational excitation'),
        interpretation='host RX completion proxies; no device sample time. FK derivatives are noncausal smoothed nominal kinematics, not measured accuracy.')
    save(out/'summary.json',result)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,ax=plt.subplots(3,1,figsize=(12,9),sharex=True)
    ax[0].plot(elapsed,actual-initial);ax[0].set_ylabel('encoder delta (steps)');ax[0].axhline(2,c='r',ls='--');ax[0].axhline(-2,c='r',ls='--')
    ax[1].plot(elapsed,vel*1000);ax[1].set_ylabel('PID velocity (mm/s)');ax[1].axhline(.05,c='r',ls='--');ax[1].axhline(-.05,c='r',ls='--')
    ax[2].plot(elapsed,settled.astype(int));ax[2].set_ylabel('settled');ax[2].set_xlabel('seconds from first PID cycle')
    for a in ax:a.grid(alpha=.3);a.axvspan(elapsed[final][0],elapsed[-1],color='orange',alpha=.12)
    fig.suptitle('Static native regression: '+str(report.get('error') or report['outcome']));fig.tight_layout();fig.savefig(out/'static_hold.png',dpi=160);plt.close(fig)
    fig,ax=plt.subplots(2,1,figsize=(12,6))
    ax[0].plot(np.diff([r['reference_publish_ns'] for r in parent])*1e-6,label='Parent publish');ax[0].axhline(20,c='k',ls='--');ax[0].set_ylabel('interval ms');ax[0].legend()
    ax[1].plot([r['callback_duration_ms'] for r in child],label='Child callback');ax[1].set_ylabel('duration ms');ax[1].set_xlabel('cycle');ax[1].legend()
    fig.tight_layout();fig.savefig(out/'realtime.png',dpi=160);plt.close(fig)
    print(json.dumps(json_value({k:result[k] for k in ['outcome','control_cycles','streams','hold','metrics','write_frames_by_start_register']}),indent=2))
    return result


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('session',type=Path);p.add_argument('--out',type=Path,required=True);a=p.parse_args();run(a.session,a.out)
