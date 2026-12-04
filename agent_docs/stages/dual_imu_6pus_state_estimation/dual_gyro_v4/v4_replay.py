"""Shared causal event replay for recorded data and synthetic 6PUS signals."""
from dataclasses import asdict

import numpy as np
from scipy.spatial.transform import Rotation

import evaluate_formal_disturbance as v1
import evaluate_formal_disturbance_v2 as v2
from feedback import DualGyro, stamp_from_ros
from estimator import DualGyroV4, HeadingParameters

Z90=v2.Z90


def bias_window(imu, start_ns, end_ns):
    values={}
    for sensor,side in (('base','B'),('platform','P')):
        quiet=[r['gyro_rad_s'] for r in imu if r['sensor']==sensor and start_ns<=r['receipt_ns']<end_ns
               and r['angular_velocity_covariance'][0]>=0 and 0<=r['receiver_ros_ns']-r['header_ns']<=25_000_000]
        if len(quiet)<100:
            raise ValueError('designated quiet gyro window has insufficient samples')
        values[side]=np.median(quiet,axis=0)
    return values


def replay(imu,joints,query,qb0,calibration,geometry,quiet=None):
    baseline=DualGyro(calibration,geometry)
    variant=DualGyroV4(calibration,geometry)
    items=[(r['receipt_ns'],0,r) for r in imu]+[(r['now_ns'],1,r) for r in joints]
    if quiet is not None:
        start,end=quiet
        items.append((end,2,bias_window(imu,start,end)))
    items.sort(key=lambda x:(x[0],x[1]))
    index=0
    previous_anchor=None
    base_diag=None
    results=[]
    for now in query:
        while index<len(items) and items[index][0]<=now:
            ts,kind,event=items[index]
            index+=1
            if kind==0:
                for estimator in (baseline,variant):
                    v2.feed_recorded_imu(estimator,event,stamp_from_ros)
            elif kind==1:
                predicted=None
                if baseline.rotation is not None and baseline._gyro_ready(ts):
                    age=(ts-baseline.state_ns)*1e-9
                    b,p=(baseline.gyros[s][1] for s in ('B','P'))
                    predicted=(Rotation.from_rotvec(-age*b)*Rotation.from_matrix(baseline.rotation)
                               *Rotation.from_rotvec(age*p))
                for estimator in (baseline,variant):
                    estimator.joint(ts,event['uart_cycle_sequence'],event['actual_positions_steps'],
                        event['per_axis_rx_done_monotonic_ns'],event['fault_codes'])
                if baseline.rotation is not None:
                    base_diag=dict(raw_r_bp=baseline.anchor['R'],corrected_r_bp=baseline.anchor['R'],
                        applied_r_bp=baseline.rotation,predicted_r_bp=None if predicted is None else predicted.as_matrix())
                else:
                    base_diag=None
            else:
                variant.set_quiet_gyro_bias(event)
        a,b=(e.estimate(now,qb0) for e in (baseline,variant))
        row=dict(ns=now,baseline=a,v4=b)
        if a['valid'] and b['valid'] and a['anchor_cycle']!=previous_anchor:
            previous_anchor=a['anchor_cycle']
            row.update(baseline_anchor=base_diag,v4_anchor=variant.anchor_info)
        results.append(row)
    settings=dict(algorithm=asdict(HeadingParameters()),quiet_window_ns=quiet,
                  static_bias_update_rad_s=None if quiet is None else bias_window(imu,*quiet),
                  hardware_write_count=0)
    return results,settings


def attitude_metrics(times, errors, start, end):
    rel=v1.time_grid(0.,30.)
    post=v2.interpolate(times,errors,end+rel)
    valid=np.isfinite(post).all(axis=1)
    good=valid&(np.linalg.norm(post,axis=1)<=.5)
    recovered=next((float(rel[i]) for i,j in v1.consecutive(good) if j-i>=51),None)
    mask=(times>=start)&(times<=end)
    late=(rel>=5)&valid
    return dict(perturbation=v2.stats(errors[mask]),recovery_30s=v2.stats(post),observed_30s_samples=int(valid.sum()),
        recovery_5_to_30s_mean_deg=post[late].mean(0) if late.any() else None,
        recovery_threshold_dwell_s=recovered,threshold_deg=.5,dwell_s=1.,
        recovery_squared_error_integral_deg2_s=np.trapz(post**2,rel,axis=0) if valid.all() else None)


def score_replay(results,epoch,r0,reference_wp,reference_bp,start,end):
    valid=[r for r in results if r['baseline']['valid'] and r['v4']['valid']]
    times=(np.asarray([r['ns'] for r in valid],np.int64)-epoch)*1e-9
    reference=reference_wp(times)
    r_bp=reference_bp(times)
    signals={}
    metrics={}
    for name,key in (('baseline','baseline_anchor'),('v4','v4_anchor')):
        wp=Rotation.from_matrix([r[name]['r_wp'] for r in valid])
        measured_error=v2.so3_error(r0,wp)
        difference=v2.relative_angle(wp,reference)
        during=(times>=start)&(times<=end)
        mk=dict(estimator_disagreement=v2.stats(difference),
             estimator_disagreement_during_disturbance=v2.stats(difference[during]),
             estimator_disagreement_at_rest=v2.stats(difference[(times>=end+5)&(times<=end+30)]),
             internal_feedback=attitude_metrics(times,measured_error,start,end))
        anchor_rows=[i for i,row in enumerate(valid) if key in row]
        anchor=Rotation.from_matrix([valid[i][key]['corrected_r_bp'] for i in anchor_rows])
        raw=Rotation.from_matrix([valid[i][key]['raw_r_bp'] for i in anchor_rows])
        drift=v2.relative_angle(anchor,r_bp[anchor_rows])
        raw_drift=v2.relative_angle(raw,r_bp[anchor_rows])
        t=times[anchor_rows]
        settled=(t>=end+5)&(t<=end+30)
        mk['relative_anchor_disagreement']=v2.stats(drift)
        mk['relative_anchor_disagreement_at_rest']=v2.stats(drift[settled])
        mk['raw_anchor_disagreement_at_rest']=v2.stats(raw_drift[settled])
        jumps=[]
        for i in anchor_rows:
            entry=valid[i][key]
            if entry['predicted_r_bp'] is not None:
                p=Rotation.from_matrix(entry['predicted_r_bp'])
                o=Rotation.from_matrix(entry['applied_r_bp'])
                jumps.append(v2.relative_angle(o,p))
        jumps=np.array(jumps)
        mk['anchor_jump_deg_p95_by_axis']=np.percentile(abs(jumps),95,axis=0) if len(jumps) else None
        mk['anchor_jump_so3_deg_p95']=float(np.percentile(np.linalg.norm(jumps,axis=1),95)) if len(jumps) else None
        # Wrap-independent drift slope from relative-to-reference z projection.
        quiet=(times>=end+5)&(times<=end+30)
        mk['late_yaw_disagreement_slope_deg_s']=float(np.polyfit(times[quiet],difference[quiet,2],1)[0]) if quiet.sum()>2 else None
        metrics[name]=mk
        offsets=[r[key].get('yaw_anchor_offset_rad',0.) for r in valid if key in r]
        signals[name]=dict(error=measured_error,disagreement=difference,anchor_times=t,
                            anchor_disagreement=drift,offset_deg=np.rad2deg(offsets))
    return dict(requested=len(results),jointly_valid=len(valid),metrics=metrics),(times,signals)
