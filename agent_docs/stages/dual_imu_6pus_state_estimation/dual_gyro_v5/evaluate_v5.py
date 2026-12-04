"""Choose settings on development truth and evaluate independent fixed/Monte Carlo cases."""
from argparse import ArgumentParser
from dataclasses import asdict, replace
from itertools import product
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

import evaluate_formal_disturbance as v1
from scenarios import Case, calibration, dataset, EPOCH, START, STOP
from v5_filter import Settings
from v5_replay import make_estimator, replay, scores

DEV = dict(quiet=Case(11, noise=.3), low=Case(17,'single',.7,0.,1,.4,.7,.2,.09,.25,5.),
           reverse=Case(31,'reverse',1.05,1.,0,.8,1.8,.45,.20,.2,9.))
TEST = dict(nominal=Case(213), encoder_zero=Case(214,zero=2.0),
            geometry=Case(216,geometry=2.), backlash=Case(225,'reverse',play=2.),
            imu_mount=Case(232,mount_deg=.9), gyro_bias=Case(239,gyro_deg_s=.25),
            heading=Case(242,heading_deg=.9), clock_skew=Case(251,'chirp',skew_ms=14.),
            coupled=Case(263,'chirp',1.45,1.2,1.6,1.2,1.8,.7,.15,.6,12.))


def random_case(seed):
    rng = np.random.default_rng(seed+19)
    return Case(seed,rng.choice(['coupled','reverse','single','chirp']),rng.uniform(.55,1.55),
                rng.uniform(.3,1.6),rng.uniform(0,2.5),rng.uniform(0,1.7),rng.uniform(0,2.4),
                rng.uniform(0,1.),rng.uniform(0,.25),rng.uniform(-.8,.8),rng.uniform(-14,14))


def evaluate(case, banks, cal, geometry):
    imu,joints,t,r,p,b0 = dataset(case,cal)
    query = EPOCH+np.rint(t*1e9).astype(np.int64)
    observers = {n:make_estimator(n,cal,geometry,s) for n,s in banks.items()}
    traces = replay(imu,joints,query,b0,observers,(EPOCH+2_000_000_000,EPOCH+4_000_000_000))
    stats,mask = scores(t,traces,r,p,START,STOP)
    return dict(parameters=asdict(case),paired_count=int(mask.sum()),queries=len(t),scores=stats)


def objective(stats):
    # Fixed a priori, all items dimensionless after dividing by declared reference scales.
    return float(stats['so3_rmse_deg']/.3 + np.linalg.norm(stats['late_bias_deg'])/.5
                 + .35*np.linalg.norm(stats['world_position_rmse_mm'])/.3)


def run(out, n):
    cal,geo = calibration()
    candidates = [Settings(yaw_std_deg=y,tilt_std_deg=.12,accel_weight=a,direction_steps=d)
                  for y,a,d in product((.22,.6), (0.,.35), (0.,.75))]
    bank = {f'candidate_{i}':s for i,s in enumerate(candidates)}
    development = {}
    for label,case in DEV.items():
        development[label] = evaluate(case,bank,cal,geo)
        print('development',label,flush=True)
    losses = {key:float(np.mean([objective(result['scores'][key]) for result in development.values()]))
              for key in bank}
    key = min(losses,key=losses.get)
    selected = bank[key]
    selection = dict(selected=asdict(selected), objective=losses, selected_id=key,
                     configurations={k:asdict(s) for k,s in bank.items()}, development=development,
                     hardware_write_count=0)
    (out/'selection.json').write_text(json.dumps(v1.clean(selection),allow_nan=False,indent=2)+'\n')
    variants = dict(V3=selected,V4=selected,V5=selected)
    ablation = dict(no_adaptation=replace(selected,adaptive=False), equal_axis_noise=replace(selected,yaw_std_deg=selected.tilt_std_deg),
                    no_joint_gyro_bias=replace(selected,joint_bias=False),
                    accel_alternate=replace(selected,accel_weight=0. if selected.accel_weight else .35),
                    direction_alternate=replace(selected,direction_steps=0. if selected.direction_steps else .75))
    fixed = {}
    for name,case in TEST.items():
        fixed[name] = evaluate(case,variants | ablation,cal,geo)
        print('test',name,fixed[name]['paired_count'],flush=True)
    mc = {}
    for i in range(n):
        seed = 600+i
        mc[str(seed)] = evaluate(random_case(seed),variants,cal,geo)
        print('Monte Carlo',seed,flush=True)
    method = ('V3','V4','V5')
    aggregation = {}
    for group,cases in [('fixed',fixed),('mc',mc)]:
        aggregation[group] = {}
        for name in method:
            s=[r['scores'][name] for r in cases.values()]
            metrics = ('so3_rmse_deg','axes_rmse_deg','late_bias_deg','late_drift_deg_s',
                       'anchor_jump_p95_deg','world_position_rmse_mm')
            aggregation[group][name] = {k:dict(median=np.median([a[k] for a in s],axis=0),
                                              p90=np.percentile([a[k] for a in s],90,axis=0)) for k in metrics}
        for ref in ('V3','V4'):
            change=np.array([r['scores']['V5']['so3_rmse_deg']-r['scores'][ref]['so3_rmse_deg'] for r in cases.values()])
            boot=np.random.default_rng(50).choice(change,(3000,len(change)),replace=True).mean(axis=1)
            aggregation[group][f'paired_V5_minus_{ref}'] = dict(mean_deg=change.mean(),wins=int((change<0).sum()),
                    cases=len(change),bootstrap_case_mean_95_deg=np.percentile(boot,[2.5,97.5]))
    out.joinpath('simulation.json').write_text(json.dumps(v1.clean(dict(hardware_write_count=0,
         fixed=fixed,monte_carlo=mc,aggregation=aggregation)),allow_nan=False,indent=2)+'\n')
    fig,axs=plt.subplots(1,2,figsize=(13,4.9),layout='constrained')
    for i,name in enumerate(method):
        axs[0].bar(np.arange(len(fixed))+(i-1)*.25,[r['scores'][name]['so3_rmse_deg'] for r in fixed.values()],
                   .25,label=name)
    axs[0].set_xticks(np.arange(len(fixed)),fixed,rotation=39,ha='right'); axs[0].set_ylabel('SO(3) RMSE vs true pose (deg)')
    axs[0].legend()
    for old in ('V3','V4'):
        v=[r['scores']['V5']['so3_rmse_deg']-r['scores'][old]['so3_rmse_deg'] for r in mc.values()]
        axs[1].plot(np.arange(len(v)),np.sort(v),'.-',label=f'V5 minus {old}')
    axs[1].axhline(0,c='.45',lw=1);axs[1].legend()
    axs[1].set_xlabel('Sorted Monte Carlo case');axs[1].set_ylabel('Paired change in SO(3) RMSE (deg)')
    fig.savefig(out/'simulation.png',dpi=150)
    plt.close(fig)


if __name__ == '__main__':
    parser = ArgumentParser(description=__doc__)
    parser.add_argument('--out',type=Path,required=True)
    parser.add_argument('--mc',type=int,default=20)
    a = parser.parse_args()
    a.out.mkdir(parents=True,exist_ok=False)
    run(a.out,a.mc)
