"""Connect frozen estimator choices to the original offline Force harness."""
from argparse import ArgumentParser
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict
from pathlib import Path
from unittest.mock import patch

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

from benchmark import write_json
import closed_loop as force
from evaluate_formal_disturbance import read_json
from evaluate_velocity import estimator_for, read_variant
from force_study import RecordedPlant, measure_translation
from scenarios import CAPTURE, Case, START, STOP, calibration

CASES={
    'nominal':force.LOOPS['nominal'],
    'opposite_directions':(Case(25229,'reverse',.82,1.3,1.2,.75,1.8,.45,.12,-.2,9.,.65),
                           force.Model(reflected_kg_per_slider=21.,damping_n_s_m=1180.,force_tau_s=.023)),
    'fresh_sweep':(Case(25237,'chirp',.88,1.3,1.1,.65,1.4,.55,.15,.3,11.,.7),
                   force.Model(reflected_kg_per_slider=35.,damping_n_s_m=1310.,force_tau_s=.025)),
    'heading_and_load':force.LOOPS['yaw_bias_and_load'],
    'stress':force.LOOPS['light_low_damping_stress'],
}


class StatePlant(RecordedPlant):
    def __init__(self,*args):
        super().__init__(*args)
        self.velocities=[]

    def advance(self,b,alpha,rb,t):
        self.velocities.append(self.vel[:3].copy())
        return super().advance(b,alpha,rb,t)


def run_case(out,label,case,model,choices,reuse):
    cal,geo=calibration()
    conf=read_json(CAPTURE/'motion_parent_configuration.json')
    completed, failures, report = {}, {}, {}
    initial={}
    reused=read_json(reuse/'force.json')['cases'][label] if reuse else None
    if reused:
        if reused['case']!=asdict(case):
            raise ValueError(f'Baseline inputs differ for {label}')
    for name,choice in choices.items():
        if reused and name!='E':
            if name in reused['failures']:
                failures[name]=reused['failures'][name]
                continue
            source=reuse/f'{label}_{name}.npz'
            with np.load(source) as z:
                completed[name]={k:z[k] for k in z.files}
            report[name]=reused['scores'][name]
            (out/source.name).symlink_to(source.resolve())
            continue
        plants=[]
        def record(*args):
            plant=StatePlant(*args)
            plants.append(plant)
            return plant
        def make(_,calibration,geometry,_setting):
            est=estimator_for(name,calibration,geometry,choice)
            normal=est.joint
            def capture(*args):
                normal(*args)
                if name not in initial and est.rotation is not None:
                    initial[name]=(int(est.state_ns),est.p.copy(),est.v.copy(),est.rotation.copy())
            est.joint=capture
            return est
        try:
            with patch.object(force,'Plant',side_effect=record), patch.object(force,'make_estimator',side_effect=make):
                x=force.run(case,model,'native' if name=='native' else 'V5',None,cal,geo,conf)
        except RuntimeError as exc:
            failures[name]=str(exc).split(': ',1)[-1]
            print(label,name,failures[name],flush=True)
            continue
        stats=measure_translation(x,np.asarray(plants[0].positions))
        sample=np.rint(x['t']/force.DT).astype(int)
        x['true_v_bp_m_s']=np.asarray(plants[0].velocities)[sample]
        active=(x['t']>=START)&(x['t']<=STOP)
        stats['true_relative_velocity_rmse_mm_s']=force.rms(1000*x['true_v_bp_m_s'][active])
        if completed:
            ref=next(iter(completed.values()))
            for field in ('t','base_rate'):
                np.testing.assert_array_equal(ref[field],x[field])
        completed[name]=x
        report[name]=force.metrics(x)|stats
        np.savez_compressed(out/f'{label}_{name}.npz',**x)
        print(label,name,report[name]['true_active_so3_rmse_deg'],flush=True)
    if initial:
        a=next(iter(initial.values()))
        for s in initial.values():
            assert a[0]==s[0]
            for x,y in zip(a[1:],s[1:]):
                np.testing.assert_allclose(x,y,atol=1e-10,rtol=1e-10)
    return dict(case=asdict(case),model=asdict(model),scores=report,failures=failures,
        first_update_identical=len(initial)==len(choices)-1 if not reuse else reused['first_update_identical'],
        paired_exact_common_time_and_base=bool(completed), reuses_matched_baselines=bool(reuse),frequency=force.frf(completed) if completed else None)


def run(out,selection,workers,extra,reuse):
    choices=dict(native=None,A=None,B=None,C=None,D=read_variant(read_json(selection)['selected']))
    if extra:
        choices['E']=read_variant(read_json(extra)['selected'])
    with ProcessPoolExecutor(max_workers=workers) as pool:
        jobs={k:pool.submit(run_case,out,k,case,model,choices,reuse) for k,(case,model) in CASES.items()}
        results={k:j.result() for k,j in jobs.items()}
    conf=read_json(CAPTURE/'motion_parent_configuration.json')
    write_json(out/'force.json',dict(hardware_write_count=0,cases=results,
        config=conf['effective_pid'],attitude_parameters=conf['plan']['attitude_parameters'],
        output_policy=conf['output_policy']))
    fig,axes=plt.subplots(3,1,figsize=(10,8),sharex=True,layout='constrained')
    for ax,field,label in zip(axes,('true_active_so3_rmse_deg','true_relative_active_rmse_mm','true_30s_axes_rmse_deg'),
                              ('True SO(3), disturbance (deg)','True displacement, disturbance (mm)','True SO(3) vector RMS, recovery (deg)')):
        for name in choices:
            vals=[np.linalg.norm(c['scores'][name][field]) if name in c['scores'] else np.nan for c in results.values()]
            ax.plot(range(len(results)),vals,'o-',label=name)
        ax.grid(alpha=.2)
        ax.set_ylabel(label)
    axes[0].legend(ncols=5)
    axes[-1].set_xticks(range(len(results)),list(results))
    fig.savefig(out/'force_comparison.png',dpi=155)
    plt.close(fig)


if __name__=='__main__':
    cli=ArgumentParser(description=__doc__)
    cli.add_argument('--out',required=True,type=Path)
    cli.add_argument('--selection',required=True,type=Path)
    cli.add_argument('--extra-selection',type=Path)
    cli.add_argument('--reuse',type=Path)
    cli.add_argument('--workers',type=int,default=5)
    args=cli.parse_args()
    args.out.mkdir(parents=True,exist_ok=False)
    run(args.out,args.selection,args.workers,args.extra_selection,args.reuse)
