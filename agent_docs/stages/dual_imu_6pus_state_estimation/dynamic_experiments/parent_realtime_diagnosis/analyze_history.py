"""Immutable historical timeline and unshifted tracking/phase analysis."""
import argparse,csv,json
from pathlib import Path
import numpy as np

def stats(a):
    a=np.asarray(a,float)
    return dict(n=len(a),mean=float(np.mean(a)),p95=float(np.percentile(a,95)),p99=float(np.percentile(a,99)),max=float(np.max(a)),over20=int(np.sum(a>20)),over40=int(np.sum(a>40)),over100=int(np.sum(a>100))) if len(a) else None

def harmonic(t,y):
    X=np.column_stack([np.ones(len(t)),t,np.sin(np.pi*t),np.cos(np.pi*t)]);coef=np.linalg.lstsq(X,y,rcond=None)[0]
    return dict(amplitude_m=float(np.hypot(coef[2],coef[3])),phase_rad=float(np.arctan2(coef[3],coef[2])),residual_rms_m=float(np.sqrt(np.mean((y-X@coef)**2))))
def lag_correlation(t,expected,actual):
    grid=np.arange(t[0],t[-1],.005);e=np.interp(grid,t,expected);a=np.interp(grid,t,actual);lags=np.arange(-.8,.805,.005);values=[]
    for lag in lags:
        # Positive lag means actual(t+lag) resembles expected(t). Diagnostic only.
        valid=(grid+lag>=grid[0])&(grid+lag<=grid[-1]);x=e[valid];y=np.interp(grid[valid]+lag,grid,a)
        values.append(float(np.corrcoef(x,y)[0,1]))
    k=int(np.nanargmax(values));return dict(lag_s=float(lags[k]),correlation=values[k],note='periodic 0.5Hz signal; search bounded +/-0.8s; NO input or RMSE time shift',grid_step_s=.005)
def read(path):return [json.loads(s) for s in Path(path).open()]
def main(run,out):
    run=Path(run);out=Path(out);out.mkdir(parents=True,exist_ok=False);fault=json.loads((run/'control/fault_snapshot.json').read_text());f=fault['fault_timestamp_ns'];ipc=read(run/'control/parent_ipc.jsonl');tracking=read(run/'control/tracking.jsonl');child=read(run/'control/child_cycles.jsonl');events=[]
    def event(t,kind,row):events.append(dict(monotonic_ns=t,relative_fault_ms=(t-f)/1e6,kind=kind,fields=row))
    for r in ipc:
        if f-350_000_000<=r['ns']<=f+150_000_000:
            event(r['ns'],r['event'],r)
    for r in child:
        if f-350_000_000<=r['start_ns']<=f+150_000_000:event(r['start_ns'],'child_cycle_start',r);event(r['end_ns'],'child_cycle_end',r)
    for r in tracking:
        if f-350_000_000<=r['target_timestamp_ns']<=f+150_000_000:
            imu=r['attitude']['imu'];event(r['target_timestamp_ns'],'child_reference_used',dict(seq=r['command_seq'],reference_publish_ns=r['reference_timestamp_ns'],imu_source_stamps={n:imu[n+'_timing']['latest_rx_ns'] for n in ['base','platform']},imu_age_ms={n:(r['target_timestamp_ns']-imu[n+'_timing']['latest_rx_ns'])/1e6 for n in ['base','platform']},cycle_ms=r['cycle_ms'],tx_start_ns=r['tx_start_ns'],tx_end_ns=r['tx_end_ns'],rx_ns=r['feedback_rx_ns']))
    event(f,'native_child_protection',dict(imu=fault['attitude']['imu'],reference=fault['reference']));events.sort(key=lambda r:r['monotonic_ns'])
    (out/'timeline.jsonl').write_text(''.join(json.dumps(x)+'\n' for x in events))
    with (out/'timeline.csv').open('x',newline='') as file:
        w=csv.DictWriter(file,['monotonic_ns','relative_fault_ms','kind','fields']);w.writeheader();w.writerows([{**r,'fields':json.dumps(r['fields'])} for r in events])
    sends=[r for r in ipc if r['event']=='parent_send'];a=next(r for r in sends if r.get('seq')==5806);b=next(r for r in sends if r.get('seq')==5807)
    report=dict(history_missing=['Parent cycle_start/end and function stage durations','historical GC events/stacks','historical per-process CPU utilization sampling','queue depth at event','exact historical Python/GIL/lock waiter stacks'],parent_gap_ms=(b['ns']-a['ns'])/1e6,parent_main_cpu_ms=(b['thread_cpu_ns']-a['thread_cpu_ns'])/1e6,parent_process_cpu_ms=(b['process_cpu_ns']-a['process_cpu_ns'])/1e6,publish_to_send_ms_before=(a['ns']-a['command_publish_ns'])/1e6,publish_to_send_ms_after=(b['ns']-b['command_publish_ns'])/1e6,parent_send_intervals_ms=stats(np.diff([x['ns'] for x in sends])/1e6),native_child_cycles_ms=stats([x['cycle_ms'] for x in tracking]))
    bx=[r for r in tracking if r.get('attitude',{}).get('m1_trial')=='M1-B-X'];t=(np.array([r['target_timestamp_ns'] for r in bx],np.int64)-bx[0]['target_timestamp_ns'])*1e-9;desired=np.array([r['target_pose_m_rad'][0] for r in bx]);actual=np.array([r['actual_pose_m_rad'][0] for r in bx]);elapsed=np.array([r['attitude']['m1_trial_elapsed_s'] for r in bx]);center=bx[0]['target_pose_m_rad'][0]-.005*(10*np.clip(elapsed[0]/5,0,1)**3-15*np.clip(elapsed[0]/5,0,1)**4+6*np.clip(elapsed[0]/5,0,1)**5)*np.sin(np.pi*elapsed[0])
    def smooth(x):x=np.clip(x,0,1);return 10*x**3-15*x**4+6*x**5
    ideal=center+.005*smooth(elapsed/5)*smooth((60-elapsed)/5)*np.sin(np.pi*elapsed)
    metrics={}
    for name,mask in [('full',np.ones(len(t),bool)),('steady_5_to_55s',(elapsed>=5)&(elapsed<=55))]:
        tt=t[mask];d=desired[mask];a_=actual[mask];hd=harmonic(tt,d);ha=harmonic(tt,a_);phase=float(np.arctan2(np.sin(hd['phase_rad']-ha['phase_rad']),np.cos(hd['phase_rad']-ha['phase_rad'])))
        metrics[name]=dict(samples=int(mask.sum()),rmse_m=float(np.sqrt(np.mean((a_-d)**2))),amplitude_ratio=ha['amplitude_m']/hd['amplitude_m'],attenuation_percent=100*(1-ha['amplitude_m']/hd['amplitude_m']),phase_lag_rad=phase,phase_lag_deg=float(np.rad2deg(phase)),phase_equivalent_lag_s=phase/np.pi,desired=hd,actual=ha,cross_correlation=lag_correlation(tt,d,a_))
    rx=np.array([r['feedback_rx_ns'] for r in bx],np.int64);child_t=np.array([r['target_timestamp_ns'] for r in bx],np.int64);ref_t=np.array([r['reference_timestamp_ns'] for r in bx],np.int64);rxcenter=(rx.min(1)+rx.max(1))/2
    metrics['timing']=dict(child_compute_minus_parent_ref_ms=stats((child_t-ref_t)/1e6),feedback_rx_center_minus_child_compute_ms=stats((rxcenter-child_t)/1e6),scan_span_ms=stats(np.ptp(rx,axis=1)/1e6),ideal_vs_accepted_parent_reference_max_error_m=float(np.max(np.abs(ideal-desired))),limitations='Full Parent unaccepted/overwritten references absent; this is Parent reference actually accepted by Child. RX center is a host drain approximation, not hardware sample time.')
    # Evaluate desired reference on RX-center axis to expose feedback timing sensitivity without optimizing a shift.
    desired_rx=np.interp(rxcenter,child_t,desired);metrics['rx_time_reexpression']=dict(rmse_m=float(np.sqrt(np.mean((actual-desired_rx)**2))),note='uses measured RX-center only; no fitted alignment or overwritten original RMSE')
    (out/'historical_diagnosis.json').write_text(json.dumps(report,indent=2));(out/'bx_metrics.json').write_text(json.dumps(metrics,indent=2))
    with (out/'bx_series.csv').open('x',newline='') as file:
        w=csv.writer(file);w.writerow(['child_compute_ns','parent_reference_publish_ns','rx_center_ns','trial_elapsed_s','ideal_x_m','accepted_parent_x_m','native_fk_x_m','unshifted_error_m'])
        w.writerows(zip(child_t,ref_t,rxcenter,elapsed,ideal,desired,actual,actual-desired))
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axes=plt.subplots(2,1,figsize=(11,7),sharex=True);axes[0].plot(t,(desired-center)*1000,label='Accepted Parent reference');axes[0].plot(t,(actual-center)*1000,label='Native FK at unshifted log time');axes[0].legend();axes[0].set_ylabel('X mm');axes[1].plot(t,(actual-desired)*1000);axes[1].set_ylabel('Unshifted error mm');axes[1].set_xlabel('Child monotonic elapsed s');fig.tight_layout();fig.savefig(out/'bx_unshifted.png');plt.close(fig)
    print(json.dumps(metrics,indent=2))
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('run');p.add_argument('--out',required=True);a=p.parse_args();main(a.run,a.out)
