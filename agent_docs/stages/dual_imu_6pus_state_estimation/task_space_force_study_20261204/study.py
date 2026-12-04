"""Tune independently, then run paired fixed and Monte Carlo Force simulations."""
from argparse import ArgumentParser
from concurrent.futures import ProcessPoolExecutor, as_completed
from dataclasses import asdict, replace
from pathlib import Path
import csv
import json

import matplotlib.pyplot as plt
import numpy as np

from benchmark import write_json
from metrics import FIELDS, evaluate
from profiles import HELD, TRAIN, random_profile
from simulate import METHODS, load_config, simulate
from task_control import Gains


POSE_GRID = [
    Gains(0., .25, .18), Gains(.25, .20, .22), Gains(.50, .20, .32),
    Gains(.75, .16, .32), Gains(1., .12, .32), Gains(.65, .40, .45),
    Gains(.90, .32, .60), Gains(.65, .60, .70), Gains(.45, .32, .78),
]
RATE_GRID = [(0., .008), (.006, 0.), (.008, .012), (.015, .020), (.025, .027),
             (.040, .030), (.010, .048), (.030, .010), (.055, .055)]


def run_job(case, method, gains, spectrum):
    trace, error = simulate(case,method,gains)
    return evaluate(trace,error,spectrum), trace


def train_batch(pool, architecture, grid, baseline):
    jobs = {(i,key):pool.submit(run_job,case,architecture,g,False)
            for i,g in enumerate(grid) for key,case in TRAIN.items()}
    output=[]
    for i,g in enumerate(grid):
        case_scores={key:jobs[i,key].result()[0] for key in TRAIN}
        losses=[]
        for key,m in case_scores.items():
            base=baseline[key]
            if m['failure'] or base['failure']:
                losses.append(20.)
                continue
            error=sum(weight*m[f]/max(base[f],1.e-6) for weight,f in zip((.33,.33,.20,.14),FIELDS))
            effort=.035*m['incremental_force_rms_n']/max(1.,base['incremental_force_rms_n'])
            recovery=.16 if m['recovery_s'] is None else .025*m['recovery_s']
            limits=.4*m['force_limited_frames']/m['frames']+.5*m['stroke_limited_frames']/m['frames']
            losses.append(error+effort+recovery+limits)
        output.append(dict(gains=asdict(g),mean_loss=float(np.mean(losses)),
                           worst_loss=float(max(losses)),cases=case_scores))
        print(architecture,i,output[-1]['mean_loss'],flush=True)
    chosen=min(range(len(output)),key=lambda i:(output[i]['mean_loss']+.2*output[i]['worst_loss']))
    return chosen,output


def tune(out,workers):
    with ProcessPoolExecutor(max_workers=workers) as pool:
        jobs={k:pool.submit(run_job,c,'M_attitude',None,False) for k,c in TRAIN.items()}
        base={k:j.result()[0] for k,j in jobs.items()}
        pose_index,pose_grid=train_batch(pool,'M_pose',POSE_GRID,base)
        pose=POSE_GRID[pose_index]
        rates=[replace(pose,linear_d_s=tl,angular_d_s=ta) for tl,ta in RATE_GRID]
        rate_index,rate_grid=train_batch(pool,'M_pose_rate',rates,base)
    write_json(out/'selection.json',dict(cases={k:asdict(v) for k,v in TRAIN.items()},
        m_attitude=base, pose_grid=pose_grid, rate_grid=rate_grid,
        selected_pose=asdict(pose),selected_rate=asdict(rates[rate_index]),
        selected_pose_index=pose_index,selected_rate_index=rate_index,
        zero_rate_loss=pose_grid[pose_index]['mean_loss'],hardware_write_count=0))


def batch(out,pool,profiles,methods,keep):
    jobs={pool.submit(run_job,case,name,gain,keep):(key,name)
          for key,case in profiles.items() for name,gain in methods.items()}
    results={key:{'profile':asdict(case),'scores':{}} for key,case in profiles.items()}
    domains={}
    done=0
    for job in as_completed(jobs):
        key,name=jobs[job]
        score,trace=job.result()
        results[key]['scores'][name]=score
        if trace and not score['failure']:
            if key in domains:
                for field,a in domains[key].items():
                    np.testing.assert_array_equal(trace[field],a)
            else:
                domains[key]={f:trace[f] for f in ('t','base_xyz','base_R','base_omega')}
        if keep and trace:
            np.savez_compressed(out/f'{key}_{name}.npz',**trace)
        done+=1
        if keep or score['failure'] or done%15==0:
            print('fixed' if keep else 'MC',done,key,name,score['failure'] or 'complete',flush=True)
    return results


def summarize(data,methods):
    common={k:v for k,v in data.items() if all(not v['scores'][m]['failure'] for m in methods)}
    s={}
    for method in methods:
        rows=[v['scores'][method] for v in data.values()]
        paired=[v['scores'][method] for v in common.values()]
        recovery=[r['recovery_s'] for r in paired if r['recovery_s'] is not None]
        s[method]=dict(success=sum(not r['failure'] for r in rows),total=len(rows),
            recovered=len(recovery),pairs=len(paired),recovery_median_s=float(np.median(recovery)) if recovery else None,
            active_mean={f:float(np.mean([r[f] for r in paired])) for f in
                         (*FIELDS,'position_abs_mm','speed_abs_mm_s','incremental_force_rms_n') } if paired else {},
            minimum_actual_stroke_margin_mm=min((r['minimum_actual_stroke_margin_mm'] for r in paired),default=None),
            peak_force_n=max((r['peak_force_n'] for r in paired),default=None),
            force_limited_frames=sum(r['force_limited_frames'] for r in paired),
            stroke_limited_frames=sum(r['stroke_limited_frames'] for r in paired))
    intervals={}
    for baseline,candidate in (('Native','M_attitude'),('M_attitude','M_pose'),('M_pose','M_pose_rate'),
                               ('Native','M_pose_rate'),('M_pose_rate','GT_pose_rate')):
        intervals[f'{candidate}__{baseline}']={}
        for field in FIELDS:
            diffs=np.array([x['scores'][candidate][field]-x['scores'][baseline][field] for x in common.values()])
            if diffs.size:
                samples=np.random.default_rng(6621).choice(diffs,(4000,len(diffs)),replace=True).mean(1)
                intervals[f'{candidate}__{baseline}'][field]=dict(mean=float(diffs.mean()),
                    ci95=np.quantile(samples,[.025,.975]),improved=int((diffs<0).sum()),pairs=len(diffs))
    return dict(by_method=s,common_cases=list(common),paired_intervals=intervals)


def plot(out, fixed, mc, methods):
    fig,axes=plt.subplots(3,1,figsize=(12,9),sharex=True,layout='constrained')
    for ax,field,label in zip(axes,FIELDS[:3],('Rotation RMSE (deg)','Task translation RMSE (mm)','Task speed RMSE (mm/s)')):
        for method in methods:
            ax.plot(list(fixed),[v['scores'][method].get(field,np.nan) for v in fixed.values()],'o-',label=method)
        ax.set_ylabel(label);ax.grid(alpha=.22)
    axes[0].legend(ncols=5,fontsize=8)
    axes[-1].tick_params(axis='x',rotation=23)
    fig.savefig(out/'held_comparison.png',dpi=155);plt.close(fig)
    stats=summarize(mc,methods)
    common=stats['common_cases']
    fig,axes=plt.subplots(1,3,figsize=(13,4.6),layout='constrained')
    if common:
        for ax,field,label in zip(axes,FIELDS[:3],('Rotation (deg)','Task translation (mm)','Task speed (mm/s)')):
            ax.boxplot([[mc[k]['scores'][m][field] for k in common] for m in methods])
            ax.set_xticks(range(1,6),list(methods),rotation=25)
            ax.set_ylabel(label);ax.grid(alpha=.22)
    fig.savefig(out/'monte_carlo.png',dpi=155);plt.close(fig)
    key='combined'
    fig,axes=plt.subplots(2,3,figsize=(13,7),sharex=True,layout='constrained')
    for method in methods:
        m=fixed[key]['scores'][method]
        for ax,field in zip(axes,('h1_base_to_platform_angular','h1_base_to_platform_absolute_linear')):
            for i,(panel,data) in enumerate(zip(ax,m.get(field,[]))):
                panel.plot(data['freq_hz'],data['gain'],'o-',label=method)
                panel.set_title(('Angular ' if field.endswith('angular') else 'Absolute linear ')+'XYZ'[i])
                panel.axhline(1.,color='gray',linewidth=.6)
                panel.set_xlabel('Hz');panel.grid(alpha=.20)
    axes[0,0].legend(fontsize=7)
    fig.savefig(out/'transmission_h1.png',dpi=155);plt.close(fig)


def holdout(out,selection,workers,mc_count):
    chosen=json.loads(selection.read_text())
    pose,rate=Gains(**chosen['selected_pose']),Gains(**chosen['selected_rate'])
    methods=dict(zip(METHODS,(None,None,pose,rate,rate)))
    fixed_dir=out/'traces'
    fixed_dir.mkdir()
    seed_start=8301
    with ProcessPoolExecutor(max_workers=workers) as pool:
        fixed=batch(fixed_dir,pool,HELD,methods,True)
        mc=batch(fixed_dir,pool,{str(seed):random_profile(seed) for seed in range(seed_start,seed_start+mc_count)},methods,False)
    stats_fixed,stats_mc=summarize(fixed,methods),summarize(mc,methods)
    configuration,_=load_config()
    write_json(out/'comparison.json',dict(gains={k:asdict(x) if x else None for k,x in methods.items()},
        fixed=fixed,monte_carlo=mc,fixed_summary=stats_fixed,mc_summary=stats_mc,
        force_pid=configuration['effective_pid'],force_policy=configuration['output_policy'],hardware_write_count=0))
    columns=(*FIELDS,'position_abs_mm','speed_abs_mm_s','angular_transmission','absolute_linear_transmission',
             'angular_suppression_db','absolute_linear_suppression_db','recovery_s','late_attitude_deg','late_position_mm',
             'minimum_actual_stroke_margin_mm','stroke_limited_frames','force_limited_frames','ladrc_limited_frames',
             'peak_force_n','incremental_force_rms_n','failure')
    with (out/'comparison.csv').open('x',newline='') as stream:
        writer=csv.writer(stream)
        writer.writerow(('split','case','method',*columns))
        for split,data in (('held',fixed),('mc',mc)):
            for key,c in data.items():
                for method in methods:
                    writer.writerow([split,key,method,*[c['scores'][method].get(f) for f in columns]])
    plot(out,fixed,mc,methods)


def component_ablation(out,selection,workers):
    frozen=Gains(**json.loads(selection.read_text())['selected_rate'])
    arms={'full':frozen,
          'xyz_only':replace(frozen,rotation_p=0.,angular_d_s=0.),
          'rpy_only':replace(frozen,position_ff=0.,position_p=0.,linear_d_s=0.),
          'no_linear_damping':replace(frozen,linear_d_s=0.),
          'no_angular_damping':replace(frozen,angular_d_s=0.),
          'pose_only':replace(frozen,linear_d_s=0.,angular_d_s=0.)}
    keys=('combined','chirp_delayed','offset_payload')
    with ProcessPoolExecutor(max_workers=workers) as pool:
        jobs={(key,name):pool.submit(run_job,HELD[key],'M_pose_rate',gain,False)
              for key in keys for name,gain in arms.items()}
        rows={key:{name:jobs[key,name].result()[0] for name in arms} for key in keys}
    common=[k for k in keys if all(not r['failure'] for r in rows[k].values())]
    mean={name:{f:float(np.mean([rows[k][name][f] for k in common])) for f in FIELDS}
          for name in arms} if common else {}
    write_json(out/'components.json',dict(cases=rows,means=mean,common_cases=common,
        gains={k:asdict(g) for k,g in arms.items()},hardware_write_count=0))


if __name__=='__main__':
    parser=ArgumentParser(description=__doc__)
    parser.add_argument('stage',choices=('tune','holdout','ablation'))
    parser.add_argument('--out',type=Path,required=True)
    parser.add_argument('--selection',type=Path)
    parser.add_argument('--workers',type=int,default=10)
    parser.add_argument('--mc',type=int,default=20)
    args=parser.parse_args()
    if args.workers<1 or args.mc<1 or (args.stage!='tune' and args.selection is None):
        parser.error('positive worker and MC counts and frozen selection required')
    args.out.mkdir(parents=True,exist_ok=False)
    if args.stage=='tune':
        tune(args.out,args.workers)
    elif args.stage=='ablation':
        component_ablation(args.out,args.selection,args.workers)
    else:
        holdout(args.out,args.selection,args.workers,args.mc)
