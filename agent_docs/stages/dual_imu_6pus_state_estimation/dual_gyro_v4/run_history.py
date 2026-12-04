"""Replay a completed B acquisition with the preserved estimator and isolated V4."""
import argparse
import json
from pathlib import Path

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial.transform import Rotation

import evaluate_formal_disturbance as v1
import evaluate_formal_disturbance_v2 as v2
import evaluate_fk_anchor_ablation as ablate
import diagnose
from v4_replay import replay, score_replay, Z90


def direction_diagnostic(joints, results, reference_bp, epoch, quiet_intervals):
    ordered=sorted(joints,key=lambda r:r['now_ns'])
    t=(np.asarray([r['now_ns'] for r in ordered],np.int64)-epoch)*1e-9
    steps=np.asarray([r['actual_positions_steps'] for r in ordered])
    prev=np.clip(np.searchsorted(t,t-.20),0,len(t)-1)
    delta=steps-steps[prev]
    direction=np.sign(np.where(abs(delta)>=2,delta,0))
    # Most recent resolvable direction, separate from zero velocity at rest.
    for i in range(1,len(direction)):
        direction[i]=np.where(direction[i]!=0,direction[i],direction[i-1])
    index={r['uart_cycle_sequence']:i for i,r in enumerate(ordered)}
    sample_ids=[]; qtime=[]; anchors=[]
    for row in results:
        diag=row.get('baseline_anchor')
        if diag is not None:
            sample_ids.append(index[row['baseline']['anchor_cycle']])
            qtime.append((row['ns']-epoch)*1e-9)
            anchors.append(diag['raw_r_bp'])
    qtime=np.asarray(qtime)
    sample_ids=np.asarray(sample_ids)
    err=v2.relative_angle(Rotation.from_matrix(anchors),reference_bp(qtime))[:,2]
    slices={}
    for name,(left,right) in quiet_intervals.items():
        keep=(qtime>=left)&(qtime<=right)
        indices=sample_ids[keep]
        slices[name]=dict(samples=len(indices),steps_median=np.median(steps[indices],axis=0).tolist(),
            last_resolvable_direction_fraction_pos=(direction[indices]>0).mean(0).tolist(),
            last_resolvable_direction_fraction_neg=(direction[indices]<0).mean(0).tolist(),
            fk_minus_native_relative_yaw_mean_deg=float(err[keep].mean()))
    matched=[]
    for motor in range(6):
        buckets={}
        for i,idx in enumerate(sample_ids):
            sign=int(direction[idx,motor])
            if sign:
                buckets.setdefault(tuple(steps[idx]),{1:[],-1:[]})[sign].append(err[i])
        difference=[np.mean(v[1])-np.mean(v[-1]) for v in buckets.values() if len(v[1])>=3 and len(v[-1])>=3]
        matched.append(dict(motor_id=motor+1,exact_six_step_cells_with_both_directions=len(difference),
                            yaw_mean_difference_positive_minus_negative_deg=float(np.median(difference)) if difference else None))
    return dict(direction_window_s=.20,threshold_steps=2,slices=slices,exact_six_step_matching=matched,
        scope='Direction is inferred from reported encoder steps. Time and load can differ even in an exact six-step cell; this does not identify mechanical backlash.')


def plot(out,series,interval,early,applied):
    t,data=series
    start,end=interval
    fig,axs=plt.subplots(3,1,figsize=(11,8),sharex=True,layout='constrained')
    for key,style,label in [('baseline','#477398','Baseline'),('v4','#b5523c','V4')]:
        s=data[key]
        axs[0].plot(s['anchor_times'],s['anchor_disagreement'][:,2],color=style,label=label,lw=.95)
        axs[1].plot(t,s['disagreement'][:,2],color=style,lw=.95)
    axs[2].plot(data['v4']['anchor_times'],data['v4']['offset_deg'],color='#b5523c',lw=1)
    for ax,y in zip(axs,('Relative anchor vs native (°)','Estimated platform vs native (°)','Learned FK yaw offset (°)')):
        ax.set_ylabel(y)
        ax.axvspan(start,end,color='.72',alpha=.21)
        ax.axvline(applied,color='.4',linestyle=':',lw=.8)
        for left,right in early:
            ax.axvspan(left,right,color='.86',alpha=.35)
        ax.grid(alpha=.25)
        ax.set_xlim(0,end+30)
    axs[0].set_title('Recorded B · yaw on the identical input trace')
    axs[0].legend()
    axs[-1].set_xlabel('Time since recorded B stabilized (s)')
    fig.savefig(out/'yaw_anchor_before_after.png',dpi=155)
    plt.close(fig)


def run(v2_path,ablation_path,out):
    evidence=v1.read_json(v2_path)
    ablation=v1.read_json(ablation_path)
    trial=evidence['trials']['B']
    context=v2.read_trial(trial)
    folder=context['folder']
    meta=v1.read_json(folder/'ab_meta.json')
    imus=[r for sensor in context['raw'].values() for r in sensor]
    joints=list(v1.read_rows(folder/'dual_gyro_joint_input.jsonl'))
    rows=[row for row in context['active'].values() if row['attitude']['attitude_feedback']['used']=='dual_gyro']
    epoch=context['epoch']
    qb0,qp0=(Rotation.from_quat(context['plan']['imu_reference']['sample'][f'{s}_q_xyzw']) for s in ('base','platform'))
    r0=Rotation.from_euler('xyz',context['plan']['initial_pose_m_rad'][3:])
    start,end=trial['disturbance_s']
    query=[r['target_request']['ns'] for r in rows]
    results,settings=replay(imus,joints,query,qb0.as_quat(),meta['dual_gyro_calibration'],meta['dual_gyro_geometry'],
                            (epoch+2_000_000_000,epoch+4_000_000_000))
    matches=[r for r in results if r['baseline']['valid']]
    if len(matches)!=len(rows):
        raise ValueError('unchanged estimator did not reproduce recorded valid queries')
    original=Rotation.from_matrix([r['attitude']['attitude_feedback']['estimate']['r_wp'] for r in rows])
    reconstructed=Rotation.from_matrix([r['baseline']['r_wp'] for r in results])
    match=float(np.max((original*reconstructed.inv()).magnitude())*180/np.pi)
    if match>1e-5:
        raise ValueError(f'baseline differs from recorded B by {match} deg')
    nb=ablate.rotation_sampler(*v2.orientation(context,'base'))
    np_=ablate.rotation_sampler(*v2.orientation(context,'platform'))
    reference=lambda t:r0*Z90*qp0.inv()*np_(t)*Z90.inv()

    def relative(t):
        rb=Z90*qb0.inv()*nb(t)*Z90.inv()
        return rb.inv()*reference(t)
    summary,signals=score_replay(results,epoch,r0,reference,relative,start,end)
    geometry_path=v2.ROOT/'bone_ws/src/pus6_kinematics/config/6pus_geometry.yaml'
    root=diagnose.run(ablation,geometry_path)
    root['history']=direction_diagnostic(joints,results,relative,epoch,
        dict(initial=(2.,4.),early=(4.873,6.103),pre_event=(start-12,start-2),late=(end+5,end+30)))
    native=ablation['native_recovery']['B']
    result=dict(hardware_write_count=0,source=str(folder),settings=settings,source_event_s=[start,end],
        baseline_replay_max_difference_deg=match,source_platform_native_recovery=native,
        scope='identical observed B motion; native Platform is common evaluation, not independent truth; internal feedback threshold is not platform recovery',
        diagnosis=root,replay=summary)
    out.mkdir(parents=True,exist_ok=False)
    (out/'history_metrics.json').write_text(json.dumps(v1.clean(result),allow_nan=False,indent=2)+'\n')
    with (out/'paired_history_replay.jsonl').open('x') as f:
        for r in results:
            f.write(json.dumps(v1.clean(r),allow_nan=False,separators=(',',':'))+'\n')
    plot(out,signals,(start,end),[ablation['b_diagnostic']['diagnostics']['early_motion']['interval_s']],4.)
    print(json.dumps(v1.clean(dict(baseline_agreement_deg=match,replay=summary,
                                  position_history=root['history'])),indent=2))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for name in ('v2','ablation','out'):
        p.add_argument('--'+name,type=Path,required=True)
    args=p.parse_args()
    run(args.v2,args.ablation,args.out)
