"""Read-only key-level join of CCSV-Online-1 and the frozen offline h1 benchmark."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import json
from pathlib import Path
import sys

sys.dont_write_bytecode = True
sys.path.insert(0, str(Path(__file__).resolve().parent.parent/'ccsv_online'))
import bootstrap_online
import numpy as np
import ccsv_benchmark as offline
import encoder_gap_replay as egr
from data import load
from online_estimator import CcsvOnlineEstimator
from replay_10_real_logs import RUN_NAMES, _load_offline_h1
from reuse import channel


ROOT = bootstrap_online.ROOT / 'results/dual_imu_6pus_state_estimation'
ARCHIVE = ROOT/'ccsv_online_1_real_replay_20261201'/'online_10run_summary.json'


def key(row):
    return tuple(row[k] for k in ('anchor_ns','target_rx_ns','ready_ns','axis'))


def make_unique(rows):
    result = {key(row): row for row in rows}
    if len(result) != len(rows):
        raise ValueError('duplicate comparable key')
    return result


def rmse(rows, field):
    err = np.asarray([r['actual']-r[field] for r in rows])
    return float(1e6*np.sqrt(np.mean(err**2))) if len(err) else None


def online_rows(data, name, calibration):
    windows = egr.tracking_windows(data, name)
    def inside(t):
        return any(lo <= t <= hi for lo,hi in windows)

    events = []
    for side, rows in [('B', data.base), ('P', data.platform)]:
        for row in rows:
            gyro, gv = channel(row, 'angular_velocity')
            accel, av = channel(row, 'linear_acceleration')
            if gv and av:
                events.append((row['monotonic_ns'], 0 if side=='B' else 1, side, gyro, accel))
    events.extend((row['monotonic_ns'], 2, 'J', row, None) for row in data.joints)
    est = CcsvOnlineEstimator(calibration, data.metadata['geometry'])
    output_stamps, result = [], []
    invalid_mode_use = 0
    for t, kind, side, x, y in sorted(events, key=lambda row:(row[0], row[1])):
        if kind == 2:
            out = est.on_joint_feedback(x)
            if out is not None:
                result.extend(r for r in out['scored'] if inside(r['anchor_ns']) and inside(r['target_rx_ns']))
        else:
            pkt = est.on_imu(side,t,x,y)
            if pkt is not None and inside(t):
                output_stamps.append(t)
                invalid_mode_use += int(pkt['mode']=='encoder_hold' and
                    any(pkt[w] > 0.1 for w in ('w_cv','w_rot','w_trans')))
    stamps = np.array(output_stamps, dtype=np.int64)
    gaps = np.diff(stamps)*1e-9
    on_window = sum(hi-lo for lo,hi in windows)*1e-9
    contiguous = len(windows)==1
    telemetry = dict(outputs=len(stamps), single_window_span_rate_hz=
        (len(stamps)-1)*1e9/int(stamps[-1]-stamps[0]) if contiguous and len(stamps)>1 else None,
        outputs_over_selected_window_hz=len(stamps)/on_window,
        median_eligible_gap_inverse_hz=float(1/np.median(gaps[(gaps>0)&(gaps<.05)])),
        max_gap_ms=float(max(gaps)*1e3), gap_over_5ms=int(np.sum(gaps>.005)),
        encoder_hold_label_with_weight_above_point1=invalid_mode_use)
    return result,telemetry


def compare(name):
    calib = offline.bundle()
    data = load(bootstrap_online.ROOT / 'results/dual_imu_6pus_state_estimation'/offline.ALL_RUNS[name],name)
    online, telemetry = online_rows(data,name,calib)
    records,kin = offline.extract_records(data,name,calib,.1,0,0.,0.)
    records=[r for r in records if r['horizon']==1]
    q,_=offline._score_se3_with_verifier(records,records,kin,offline.CcsvConfig())
    for row,value in zip(records,q):
        row['q_ccsv']=float(value)
    lhs,rhs=make_unique(online),make_unique(records)
    pairs=sorted(lhs.keys() & rhs.keys())
    if not pairs:
        raise ValueError(f'{name} no common sample')
    assert all(lhs[k]['actual']==rhs[k]['actual'] for k in pairs)
    l=[lhs[k] for k in pairs]
    r=[rhs[k] for k in pairs]
    by=lambda rows:{name:round(rmse(rows,name),6) for name in ('q_hold','q_cv','q_gyro','q_iner','q_ccsv')}
    old=json.loads(ARCHIVE.read_text())['cases'][name]['online_stride1']
    old_off=_load_offline_h1()[name]
    result=dict(online_count=len(online),offline_count=len(records),common_count=len(pairs),
                common_fraction_of_offline=len(pairs)/len(records),online_all=by(online),offline_all=by(records),
                online_common=by(l),offline_common=by(r),telemetry=telemetry,
                recomputes_online_archive=all(round(rmse(online,k),3)==old['rmse_um'][k] for k in old['rmse_um'])
                    and len(online)==old['scored_axes'],
                recomputes_offline_archive=round(rmse(records,'q_ccsv'),3)==old_off['rmse_um']['ccsv_se3']
                    and len(records)==old_off['samples'],
                candidate_common_max_difference_um={m:float(1e6*max(abs(lhs[k][m]-rhs[k][m]) for k in pairs))
                    for m in ('q_hold','q_cv','q_gyro','q_iner','q_ccsv')})
    print(name,len(online),len(records),len(pairs),
          result['online_common']['q_ccsv'],result['offline_common']['q_ccsv'],flush=True)
    return name,result


def audit_sil():
    base=ROOT/'ccsv_online_1_sil_20261201_v3'
    results={}
    for f in sorted(base.glob('*/ccsv_online/ccsv_online_health.json')):
        health=json.loads(f.read_text())
        with (f.parent/'ccsv_relative_state.jsonl').open() as source:
            rows=[json.loads(line) for line in source]
        stamps=np.array([x['stamp_ns'] for x in rows],dtype=np.int64)
        gap=np.diff(stamps)*1e-6
        assert len(stamps)==health['outputs']
        measured=(len(stamps)-1)*1e9/int(stamps[-1]-stamps[0])
        assert round(measured,2)==health['output_rate_hz']
        results[f.parents[1].name]=dict(outputs=len(stamps),rate_hz=measured,
          gap_over_5ms=int(np.sum(gap>5.)),gap_p95_ms=float(np.percentile(gap,95)),
          gap_max_ms=float(max(gap)),max_rss_mb=health['max_rss_mb'],
          verify_step_compute_ms=health['verify_step_compute_ms'],emit_compute_ms=health['imu_step_compute_ms'],
          imu_stale_ticks=health['estimator']['stats']['imu_stale_ticks'],
          writer=health['writer'])
    return results


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out',type=Path,required=True)
    p.add_argument('--workers',type=int,default=1)
    p.add_argument('--only',nargs='+',default=RUN_NAMES,choices=RUN_NAMES)
    a=p.parse_args()
    if a.out.exists():
        raise FileExistsError(a.out)
    if a.workers>1:
        with ProcessPoolExecutor(max_workers=a.workers) as ex:
            result=dict(ex.map(compare,a.only))
    else:
        result=dict(map(compare,a.only))
    bad=sorted({m.split('.')[0] for m in sys.modules}&{'rclpy','serial','pus6_motor_driver'})
    assert not bad
    with a.out.open('x') as f:
        json.dump(dict(key=['anchor_ns','target_rx_ns','ready_ns','axis'],
          scope='historical encoder target scoring, not previously published 200 Hz state',
          cases=result, sil_archive=audit_sil(),hardware_write_count=0,
          imported_hardware_modules=bad),f,indent=2,ensure_ascii=False,allow_nan=False)


if __name__=='__main__':
    main()
