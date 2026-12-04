"""Offline native RX/calibration run summary; reads original logs unchanged."""
import argparse,csv,json
from collections import Counter
from pathlib import Path
import numpy as np
from common import save


def rows(path):
    return [json.loads(line) for line in Path(path).read_text().splitlines() if line.strip()]


def stats(a):
    a=np.asarray(a,float)
    if not len(a):return dict(count=0)
    return dict(count=len(a),mean=a.mean(),p50=np.percentile(a,50),p95=np.percentile(a,95),
        p99=np.percentile(a,99),maximum=a.max(),over20=int(sum(a>20)),over40=int(sum(a>40)),over100=int(sum(a>100)))


def run(session,out,fit=None):
    out=Path(out);out.mkdir(parents=True,exist_ok=False);session=Path(session);c=session/'control'
    report=json.loads((session/'experiment_report.json').read_text());track=rows(c/'tracking.jsonl')
    parent=rows(c/'parent_cycles.jsonl');child=rows(c/'child_perf_cycles.jsonl')
    raw=next((session/'raw').glob('*/summary.json')).parent;summary=json.loads((raw/'summary.json').read_text())
    metrics={
        'parent_publish_interval_ms':stats(np.diff([r['reference_publish_ns'] for r in parent])*1e-6),
        'parent_work_ms':stats([(r['work_end_ns']-r['cycle_start_ns'])*1e-6 for r in parent]),
        'child_callback_ms':stats([r['callback_duration_ms'] for r in child]),
        'child_start_interval_ms':stats(np.diff([r['cycle_start_ns'] for r in child])*1e-6),
        'per_axis_host_rx_span_ms':stats([(max(r['feedback_rx_ns'])-min(r['feedback_rx_ns']))*1e-6 for r in track]),
        'feedback_interval_ms':stats(np.diff([max(r['feedback_rx_ns']) for r in track])*1e-6),
    }
    for name in ['base','platform']:
        metrics[name+'_imu_age_ms']=stats([r['imu_age_ms'][name] for r in child])
    writes=Counter()
    for r in rows(c/'serial_bytes.jsonl'):
        if r['direction']=='TX':
            b=bytes.fromhex(r['raw_hex'])
            if b[4]==0x32:writes[hex(int.from_bytes(b[5:7],'little'))]+=1
    seq=[r['uart_cycle_sequence'] for r in track]
    streams={}
    for name,n in summary['received'].items():
        elapsed=(summary['last_monotonic_ns'][name]-summary['first_monotonic_ns'][name])*1e-9
        streams[name]=dict(count=n,receipt_rate_hz=(n-1)/elapsed,duration_s=elapsed)
    p=np.array([r['actual_pose_m_rad'] for r in track]);target=np.array([r['target_pose_m_rad'] for r in track]);actual=np.array([r['actual_positions_steps'] for r in track])
    phases=Counter(r['phase'] for r in track);stab=[r['phase_elapsed_s'] for r in track if r['phase']=='stabilize']
    result=dict(session=str(session.resolve()),outcome=report['outcome'],error=report['error'],
        complete_feedback_rows=len(track),sequence_first=seq[0],sequence_last=seq[-1],
        internal_sequence_missing=sum(max(0,b-a-1) for a,b in zip(seq,seq[1:])),phases=phases,
        stabilize_elapsed_range_s=[min(stab),max(stab)],all_mode3_confirmed=report['all_mode3_confirmed'],
        terminal=report['terminal_recovery']['status'],all_mode0_exit_confirmed=report['all_mode0_exit_confirmed'],
        serial_closed=report['serial_closed'],hardware_register_write_frames_by_register=writes,
        hardware_write_count=report['hardware_write_count'],async_recording=report['recording'],
        collector_writer=summary['writer'],streams=streams,metrics=metrics,
        actual_steps_min=actual.min(0),actual_steps_max=actual.max(0),
        actual_fk_peak_to_peak_m_rad=np.ptp(p,axis=0),tracking_rmse_m_rad=np.sqrt(np.mean((p-target)**2,axis=0)),
        current_max_ma=max(max(map(abs,r['currents_ma'])) for r in track),any_motor_fault=any(any(r['fault_codes']) for r in track),
        timestamp_scope='host read-completion; shared read time does not imply simultaneous device sampling',raw_modified=False)
    if (c/'fault_snapshot.json').exists():result['fault_snapshot']=json.loads((c/'fault_snapshot.json').read_text())
    save(out/'summary.json',result)
    with (out/'timing.csv').open('x') as f:
        writer=csv.writer(f);writer.writerow(['metric','count','mean_ms','p50_ms','p95_ms','p99_ms','max_ms','over20','over40','over100'])
        for name,v in metrics.items():writer.writerow([name,*[v.get(k) for k in ['count','mean','p50','p95','p99','maximum','over20','over40','over100']]])
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    t=(np.array([r['ns'] for r in track])-track[0]['ns'])*1e-9
    fig,axes=plt.subplots(3,2,figsize=(13,8),sharex=True)
    for i in range(6):
        ax=axes[i%3,i//3];scale=1000 if i<3 else 180/np.pi
        ax.plot(t,target[:,i]*scale,label='Parent reference');ax.plot(t,p[:,i]*scale,label='actual encoder FK')
        ax.set_ylabel(['X mm','Y mm','Z mm','Roll deg','Pitch deg','Yaw deg'][i]);ax.grid(alpha=.3)
    axes[0,0].legend();axes[-1,0].set_xlabel('host monotonic elapsed s');axes[-1,1].set_xlabel('host monotonic elapsed s')
    fig.suptitle('Measured kinematic consistency; no external truth');fig.tight_layout();fig.savefig(out/'actual_trajectory.png',dpi=150);plt.close(fig)
    if fit:
        with np.load(Path(fit)/'fk_continuous.npz') as z:
            fig,axes=plt.subplots(3,1,figsize=(12,7),sharex=True)
            for ax,key,unit in zip(axes,['omega','alpha','a'],['rad/s','rad/s²','m/s²']):
                ax.plot(z['t_s'],z[key+'_spline']);ax.set_ylabel(unit);ax.grid(alpha=.3)
            axes[-1].set_xlabel('host monotonic elapsed s');fig.suptitle('Actual encoder FK noncausal spline derivatives')
            fig.tight_layout();fig.savefig(out/'fk_derivatives.png',dpi=150);plt.close(fig)
    print(json.dumps({k:result[k] for k in ['outcome','complete_feedback_rows','stabilize_elapsed_range_s','actual_fk_peak_to_peak_m_rad','current_max_ma']},default=lambda x:x.tolist()))
    return result


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('session',type=Path);p.add_argument('--out',type=Path,required=True);p.add_argument('--fit',type=Path);a=p.parse_args();run(a.session,a.out,a.fit)
