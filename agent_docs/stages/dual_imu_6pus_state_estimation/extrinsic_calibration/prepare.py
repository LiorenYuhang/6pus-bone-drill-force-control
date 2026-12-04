"""Read existing raw logs; reconstruct FK using every axis's host RX epoch."""
import numpy as np
from pathlib import Path
from common import load_session,SixAxisAsynchronousAligner,Analytical6PusKinematicsBaseline,rows_channel,save
from continuous import PoseSpline


def prepare(session,out,knot_s=.15):
    data=load_session(session);out=Path(out);origin=min(data.base[0]['monotonic_ns'],data.platform[0]['monotonic_ns'],data.joints[0]['monotonic_ns'])
    align=SixAxisAsynchronousAligner(data.joints,data.metadata['geometry']);kin=Analytical6PusKinematicsBaseline().kin
    snapshots=[];details=[];guess=None;rejected=[]
    for number,row in enumerate(data.joints):
        rx=row['raw'].get('per_axis_rx_done_monotonic_ns',[])
        if len(rx)!=6:rejected.append(dict(index=number,reason='missing per-axis RX'));continue
        # Representative evaluation time only; interpolate EACH raw axis to it.
        stamp=(min(rx)+max(rx))//2
        item=align.align(stamp,method='offline_linear',max_age_ns=60_000_000)
        if not item.is_valid:rejected.append(dict(index=number,reason='invalid interpolation or >60ms gap'));continue
        f=kin.forward_kinematics_with_metrics(item.q_meters,initial_guess=guess)
        if not f.converged:rejected.append(dict(index=number,reason='FK nonconvergence'));continue
        guess=f.pose;snapshots.append((stamp,np.asarray(f.position_m),np.asarray(f.rotation_matrix)))
        details.append(dict(stamp_ns=stamp,raw_record_index=number,axis_original_raw_steps=row['raw']['raw_steps'],axis_original_rx_ns=rx,
            aligned_steps=item.raw_steps_interp,q_m=item.q_meters,axis_left_ns=item.left_stamps_ns,axis_right_ns=item.right_stamps_ns,
            available_ns=item.source_available_ns,axis_age_ms=item.data_ages_ms,source_scan_span_ms=item.source_scan_spans_ms,
            interpolated=True,noncausal=True))
    if len(snapshots)<100:raise ValueError('not enough valid FK')
    stamps=np.array([x[0] for x in snapshots],np.int64);gap=np.flatnonzero(np.diff(stamps)>80_000_000)+1
    segments=np.split(np.arange(len(stamps)),gap);use=max(segments,key=lambda k:stamps[k[-1]]-stamps[k[0]])
    # No smoothing across an unobserved motor interval. Preserve discarded reasons.
    t=(stamps[use]-origin)*1e-9;p=np.asarray([snapshots[i][1] for i in use]);R=np.asarray([snapshots[i][2] for i in use])
    spline=PoseSpline(t,p,R,knot_s);fit=spline(t)
    np.savez_compressed(out/'fk_continuous.npz',stamp_ns=stamps[use],time_origin_ns=origin,t_s=t,p_fk=p,R_fk=R,
        **{key+'_spline':value for key,value in fit.items()})
    save(out/'fk_time_sources.json',dict(time_origin_ns=origin,observations=details,rejected=rejected,aligner_rejected=align.rejected,
        selected_segment_indices=use,segment_lengths=[len(x) for x in segments],knot_s=knot_s,
        axis_timestamp_semantics='host RX completion proxies, not device samples',geometry=data.metadata['geometry'],
        interpolation='noncausal offline only; no pretend simultaneous raw scan',source=str(data.source),issues=data.issues,
        gaps_gt80ms_split=True,position_validity='source publisher has no per-axis position_valid; faults/timestamps/finite values checked'))
    return data,origin,spline


def check_rigid_fk(session):
    """B-stage relative configuration check. These are measurements, not a lock."""
    data=load_session(session);steps=np.asarray([r['raw']['raw_steps'] for r in data.joints],float)
    return dict(count=len(steps),axis_peak_to_peak_steps=np.ptp(steps,axis=0),
        axis_std_steps=np.std(steps,axis=0,ddof=1),relative_rigidity_verified=False,
        meaning='inspect actual FK variation against the intended fixed configuration; no motor mode inferred from feedback')
