"""Summarize measured native Mock timing; never opens hardware."""
import argparse,json,csv
from pathlib import Path
import numpy as np
from analyze_history import stats

def read(path):
    return [json.loads(line) for line in path.open()] if path.exists() else []

def analyze(path):
    control=path/'control';parent=read(control/'parent_cycles.jsonl');child=read(control/'child_perf_cycles.jsonl');gc=read(control/'parent_gc.jsonl')
    result={'evidence':'SOFTWARE_MOCK_ONLY','parent_samples':len(parent),'child_samples':len(child)}
    result['parent']={name:stats([(r[b]-r[a])/1e6 for r in parent]) for name,a,b in [
        ('cycle_ms','cycle_start_ns','cycle_end_ns'),('work_ms','cycle_start_ns','work_end_ns'),
        ('receive_and_pre_reference_ms','cycle_start_ns','receive_done_ns'),
        ('reference_ms','reference_start_ns','reference_end_ns'),
        ('materialize_ms','reference_end_ns','command_ready_ns'),('send_ms','command_ready_ns','send_done_ns')]}
    result['parent']['publish_interval_ms']=stats([r['publish_interval_ns']/1e6 for r in parent if r['publish_interval_ns'] is not None])
    result['child']={'callback_work_ms':stats([r['callback_duration_ms'] for r in child]),'start_interval_ms':stats(np.diff([r['cycle_start_ns'] for r in child])/1e6)}
    result['parent_queue_max']=max(r['queue_depth'] for r in parent)
    result['child_queue_max']=max(r['queue_depth'] for r in child)
    result['parent_imu_age_ms']={name:stats([r['imu_age_ms'][name] for r in parent if r['imu_age_ms'][name] is not None]) for name in ['base','platform']}
    result['child_imu_age_ms']={name:stats([r['imu_age_ms'][name] for r in child]) for name in ['base','platform']}
    result['generation2']=[{**r,'duration_ms':(r['end_ns']-r['start_ns'])/1e6} for r in gc if r['generation']==2]
    longest=max(parent,key=lambda r:r['work_end_ns']-r['cycle_start_ns'])
    result['longest_parent_work_cycle']=longest
    result['overlapping_gc']=[r for r in result['generation2'] if r['start_ns']<longest['work_end_ns'] and r['end_ns']>longest['cycle_start_ns']]
    result['writer_health']=json.loads((control/'parent_perf_health.json').read_text())
    fault_path=control/'fault_snapshot.json'
    if fault_path.exists():
        fault=json.loads(fault_path.read_text());stamp=fault['fault_timestamp_ns'];imu=fault['attitude']['imu']
        result['fault']={'monotonic_ns':stamp,'imu_age_ms':{name:(stamp-imu[name+'_timing']['latest_rx_ns'])/1e6 for name in ['base','platform']},'reference':fault['reference']}
    summary=json.loads((path/'stress_summary.json').read_text())
    result.update(native_outcome=summary['native_report']['outcome'],native_error=summary['native_report'].get('error'),hardware_write_count=summary['hardware_write_count'],imu_publisher_count_per_device=summary['imu_callback_count_per_device'])
    result['measured_parent_span_s']=(parent[-1]['cycle_end_ns']-parent[0]['cycle_start_ns'])/1e9
    (path/'performance_summary.json').write_text(json.dumps(result,indent=2)+'\n')
    with (path/'performance_metrics.csv').open('w',newline='') as f:
        w=csv.writer(f);w.writerow(['process','metric','n','mean_ms','p95_ms','p99_ms','max_ms','over20','over40','over100'])
        for process in ['parent','child']:
            for metric,s in result[process].items():
                if s:w.writerow([process,metric,*[s[k] for k in ['n','mean','p95','p99','max','over20','over40','over100']]])
    return result

def plot(runs):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axes=plt.subplots(len(runs),1,figsize=(11,3.5*len(runs)),squeeze=False)
    for path,axis in zip(runs,axes[:,0]):
        rows=read(path/'control/parent_cycles.jsonl');start=rows[0]['cycle_start_ns']
        axis.plot([(r['reference_publish_ns']-start)/1e9 for r in rows[1:]],[r['publish_interval_ns']/1e6 for r in rows[1:]],lw=.7,label='Parent publish interval')
        for g in read(path/'control/parent_gc.jsonl'):
            if g['generation']==2:axis.axvspan((g['start_ns']-start)/1e9,(g['end_ns']-start)/1e9,color='red',alpha=.6)
        axis.axhline(100,color='orange',ls='--');axis.set_title(path.name+' (red: generation 2 GC)');axis.set_ylabel('ms');axis.set_xlabel('monotonic elapsed s');axis.legend()
    fig.tight_layout();fig.savefig(runs[-1].parent/'timing_comparison.png');plt.close(fig)

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('runs',nargs='+');a=p.parse_args()
    for run in a.runs:
        r=analyze(Path(run));print(run,json.dumps({k:r[k] for k in ['native_outcome','measured_parent_span_s','parent_queue_max','child_queue_max','hardware_write_count']}));print(json.dumps(r['parent']['publish_interval_ms']))
    plot([Path(run) for run in a.runs])
