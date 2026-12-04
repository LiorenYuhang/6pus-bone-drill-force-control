"""Offline timing evidence only; no device access."""
import argparse,json,csv
from pathlib import Path
import numpy as np

def stats(v):
    a=np.asarray(v,float);a=a[np.isfinite(a)]
    return None if not len(a) else dict(n=len(a),min=float(a.min()),p50=float(np.median(a)),p95=float(np.percentile(a,95)),max=float(a.max()))
def intervals(ns):
    a=np.array(ns,dtype=np.int64);d=np.diff(a);return dict(effective_hz=float((len(a)-1)*1e9/(a[-1]-a[0])) if len(a)>1 and a[-1]>a[0] else None,interval_ms=stats(d*1e-6),nonincreasing=int(np.sum(d<=0)))
def analyze(path):
    rows=[json.loads(s) for s in Path(path).open()]; rows=[r for r in rows if r.get('source')=='REAL_HARDWARE']
    if not rows:raise ValueError('no REAL_HARDWARE rows')
    rx=np.array([r['feedback_rx_ns'] for r in rows],dtype=np.int64);tx=np.array([r['tx_start_ns'] for r in rows if r.get('tx_start_ns')],dtype=np.int64)
    offsets={k:[] for k in ('base_header_minus_receipt_ms','platform_header_minus_receipt_ms','base_latest_age_ms','platform_latest_age_ms','latest_base_minus_platform_receipt_ms')}
    for r in rows:
        imu=r.get('attitude',{}).get('imu',{});a=imu.get('base_timing',{});b=imu.get('platform_timing',{})
        for name,d in [('base',a),('platform',b)]:
            if d.get('latest_header_ns') and d.get('latest_rx_ns'):offsets[name+'_header_minus_receipt_ms'].append((d['latest_header_ns']-d['latest_rx_ns'])*1e-6)
            if 'latest_age_s' in d:offsets[name+'_latest_age_ms'].append(d['latest_age_s']*1000)
        if a.get('latest_rx_ns') and b.get('latest_rx_ns'):offsets['latest_base_minus_platform_receipt_ms'].append((a['latest_rx_ns']-b['latest_rx_ns'])*1e-6)
    result=dict(path=str(Path(path).resolve()),evidence='historical_real_hardware_not_current_state',rows=len(rows),control=intervals([r['target_timestamp_ns'] for r in rows]),complete_feedback=intervals(rx.max(axis=1)),per_axis=[intervals(rx[:,i]) for i in range(6)],rx_first_to_last_ms=stats(np.ptp(rx,axis=1)*1e-6),tx_first_to_last_ms=stats(np.ptp(tx,axis=1)*1e-6) if len(tx) else None,cycle_work_ms=stats([r.get('cycle_ms',float('nan')) for r in rows]),unique_rx_stamps_per_six_axis_row=stats([len(set(x)) for x in rx]),pid_input_scan_ms=stats([max(r['pid_input_rx_ns'])-min(r['pid_input_rx_ns']) for r in rows if r.get('pid_input_rx_ns')]),imu_timing={k:stats(v) for k,v in offsets.items()},last_positions_historical=rows[-1]['actual_positions_steps'],sources=sorted(set(r['source'] for r in rows)))
    if result['pid_input_scan_ms']:
        result['pid_input_scan_ms']={k:(v if k=='n' else v*1e-6) for k,v in result['pid_input_scan_ms'].items()}
    return result
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--out',required=True);p.add_argument('logs',nargs='+');a=p.parse_args();out=Path(a.out);out.mkdir(parents=True,exist_ok=False)
    results=[analyze(x) for x in a.logs];(out/'timing.json').write_text(json.dumps(results,indent=2))
    with (out/'rates.csv').open('x',newline='') as f:
        w=csv.writer(f);w.writerow(['path','rows','control_hz','six_axis_hz','rx_span_p50_ms','rx_span_p95_ms','work_p50_ms'])
        for r in results:w.writerow([r['path'],r['rows'],r['control']['effective_hz'],r['complete_feedback']['effective_hz'],r['rx_first_to_last_ms']['p50'],r['rx_first_to_last_ms']['p95'],r['cycle_work_ms']['p50']])
    print(json.dumps([{k:r[k] for k in ['path','rows','control','complete_feedback','rx_first_to_last_ms']} for r in results],indent=2))
