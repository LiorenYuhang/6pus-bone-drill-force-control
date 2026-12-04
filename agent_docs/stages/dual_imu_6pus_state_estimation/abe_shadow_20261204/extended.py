"""Fresh independent truth cases and original Force comparison for installed Shadow."""
from argparse import ArgumentParser
from concurrent.futures import ProcessPoolExecutor, as_completed
from dataclasses import replace
from pathlib import Path
from unittest.mock import patch
import csv

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

from benchmark import write_json
import closed_loop as force
from evaluate_velocity import MotionCase, evaluate, randomized, summarize
from force_velocity import run_case
from scenarios import Case
from v4_replay import bias_window

from pus6_abe_shadow.core import METHODS, Shadow, load_frozen_models, make_models

ROOT=Path(__file__).resolve().parents[4]
BASIC=MotionCase(32003,posture=1.40)
SWEEP=MotionCase(32009,'chirp',1.54,1.75)
CASES={
    'new_nominal':BASIC, 'zeros':replace(BASIC,zero=2.8), 'geometry':replace(BASIC,geometry=1.45),
    'reversal_with_play':MotionCase(32017,'reverse',1.42,1.85,play=2.35,scan_ms=8.3,jitter_ms=1.15),
    'near_quantization':MotionCase(32027,'single',.19,2.25,1.1,.8,1.45,.7,.19,
                                    accel_bias=.075,lever_mm=3.5),
    'slow_continuous':MotionCase(32029,'coupled',.48,1.9,play=1.1,skew_ms=5.),
    'sweep':SWEEP, 'sweep_with_scan_and_clock':replace(SWEEP,scan_ms=12.,timestamp_ms=4.,jitter_ms=1.3,skew_ms=13.),
    'imu_mount_bias_lever':replace(BASIC,mount_deg=1.05,gyro_deg_s=.30,accel_bias=.09,lever_mm=6.),
    'combined':MotionCase(32051,'reverse',1.24,2.0,2.,1.35,2.,.87,.22,.56,11.,
                          accel_bias=.08,lever_mm=5.,scan_ms=8.4,timestamp_ms=2.,jitter_ms=.9),
}

FORCE_CASES={
    'modest_multiaxis':(Case(32411,'coupled',.59,1.21,play=.6),force.Model()),
    'independent_reversal':(Case(32419,'reverse',.85,1.62,.9,.75,1.63,.47,.13,-.4,8.),
        force.Model(reflected_kg_per_slider=28.,damping_n_s_m=1320.,force_tau_s=.023)),
    'independent_sweep':(Case(32441,'chirp',.89,1.12,.7,.74,1.05,.6,.14,.25,11.),
        force.Model(reflected_kg_per_slider=30.,damping_n_s_m=1360.,force_tau_s=.026)),
    'heading_and_load':(Case(32459,'single',.96,1.1,1.23,.65,1.35,.62,.20,-.73,9.),
        force.Model(reflected_kg_per_slider=26.,damping_n_s_m=1390.,force_tau_s=.026,load_scale=1.5)),
}


def shadow_replay(imu,joints,queries,qb0,cal,geo,choices,quiet,diagnose=False):
    engine=Shadow(cal,geo,base_reference=qb0)
    events=[(r['receipt_ns'],0,'imu',r) for r in imu] + [(r['now_ns'],1,'joint',r) for r in joints]
    if quiet is not None:
        events.append((quiet[1],2,'gyro_bias',dict(receipt_ns=quiet[1],values=bias_window(imu,*quiet))))
    events.sort(key=lambda item:item[:2])
    cursor=0
    traces={name:[] for name in METHODS}
    for now in queries:
        while cursor<len(events) and events[cursor][0]<=now:
            _,_,kind,r=events[cursor]
            engine.event(kind,r)
            cursor+=1
        states=engine.snapshot(int(now))['branches']
        for name,state in states.items():
            if diagnose and state['valid']:
                model=engine.models[name]
                state.update(fk_time=state['anchor_ns'],fk_v=state['fk_v_m_s'],
                    fk_omega=state['fk_omega_rad_s'],gyro_omega=state['relative_omega_rad_s'],
                    fk_qd=model.anchor['qd'],
                    velocity_anchor_std=np.sqrt(np.diag(model.anchor['covariance']))[6:9])
            traces[name].append(state)
    assert len(engine.first_state)==3
    start=engine.first_state['A']
    for name in ('B','E'):
        other=engine.first_state[name]
        assert other[0]==start[0]
        for x,y in zip(start[1:],other[1:]):
            np.testing.assert_allclose(x,y,atol=1e-12,rtol=1e-10)
    return traces


def simulate(case,raw):
    with patch('evaluate_velocity.replay',shadow_replay):
        return evaluate(case,dict.fromkeys(METHODS),keep_trace=raw)


def open_loop(out,workers,count):
    hold,mc={},{}
    with ProcessPoolExecutor(max_workers=workers) as pool:
        jobs={pool.submit(simulate,v,True):(k,True) for k,v in CASES.items()}
        jobs.update({pool.submit(simulate,randomized(seed),False):(str(seed),False)
                     for seed in range(33000,33000+count)})
        for pending in as_completed(jobs):
            key,fixed=jobs[pending]
            scores,trace=pending.result()
            if fixed:
                hold[key]=scores
                np.savez_compressed(out/f'{key}_errors.npz',**trace)
            else:
                mc[key]=scores
            print('fixed' if fixed else 'MC',key,flush=True)
    summarize(out,{k:hold[k] for k in CASES},dict(sorted(mc.items())))


def get_model(name,cal,geo,unused):
    return make_models(cal,geo)[name]


def force_branch(out,key,case,plant):
    with patch('force_velocity.estimator_for',get_model):
        return run_case(out,key,case,plant,dict.fromkeys(('native',*METHODS)),None)


def closed_loop(out,workers):
    with ProcessPoolExecutor(max_workers=workers) as pool:
        jobs={k:pool.submit(force_branch,out,k,c,m) for k,(c,m) in FORCE_CASES.items()}
        results={k:r.result() for k,r in jobs.items()}
    write_json(out/'force.json',dict(hardware_write_count=0,cases=results))
    with (out/'force.csv').open('w',newline='') as f:
        w=csv.writer(f)
        w.writerow(('case','branch','angle_deg','position_mm','velocity_mm_s','recovery_s','yaw_30s_deg','h1_roll','h1_pitch','h1_yaw','failure'))
        for label,row in results.items():
            for branch,m in row['scores'].items():
                w.writerow([label,branch,m['true_active_so3_rmse_deg'],np.linalg.norm(m['true_relative_active_rmse_mm']),
                            np.linalg.norm(m['true_relative_velocity_rmse_mm_s']),m['true_recovery_s'],
                            m['true_30s_axes_rmse_deg'][2],*row['frequency'][branch]['standardized_h1'],''])
            for branch,message in row['failures'].items():
                w.writerow([label,branch,*([None]*8),message])
    fig,axes=plt.subplots(2,2,figsize=(12,7),layout='constrained')
    fields=('true_active_so3_rmse_deg','true_relative_active_rmse_mm','true_30s_axes_rmse_deg','true_recovery_s')
    titles=('True rotation (deg)','True displacement (mm)','30 s recovery rotation (deg)','Recovery time (s)')
    for ax,field,title in zip(axes.flat,fields,titles):
        for branch in ('native',*METHODS):
            numbers=[r['scores'].get(branch,{}).get(field) for r in results.values()]
            ax.plot(range(len(results)),[np.linalg.norm(v) if v is not None else np.nan for v in numbers],
                    'o-',label=branch)
        ax.set_xticks(range(len(results)),list(results),rotation=16,ha='right')
        ax.set_ylabel(title)
        ax.grid(alpha=.22)
    axes[0,0].legend(ncols=4)
    fig.savefig(out/'force_comparison.png',dpi=155)
    fig,ax=plt.subplots(figsize=(10,4.7),layout='constrained')
    for key,row in results.items():
        if not row['frequency'] or 'B' not in row['frequency']:
            continue
        for name in METHODS:
            values=row['frequency'][name]['h1_gain']
            freq=__import__('evaluate_formal_disturbance').FREQUENCIES
            ax.plot(freq,[np.nan if r[2] is None else r[2] for r in values],
                    marker='.',label=f'{key}, {name}')
    ax.set(xlabel='Frequency (Hz)',ylabel='Yaw H1 gain',xlim=(.3,5.3))
    ax.legend(ncols=2,fontsize=7)
    ax.grid(alpha=.22)
    fig.savefig(out/'force_yaw_spectra.png',dpi=155)


if __name__=='__main__':
    cli=ArgumentParser(description=__doc__)
    cli.add_argument('mode',choices=('truth','force'))
    cli.add_argument('--out',type=Path,required=True)
    cli.add_argument('--workers',type=int,default=5)
    cli.add_argument('--mc',type=int,default=16)
    args=cli.parse_args()
    load_frozen_models(ROOT)
    args.out.mkdir(parents=True,exist_ok=False)
    if args.mode=='truth':
        open_loop(args.out,args.workers,args.mc)
    else:
        closed_loop(args.out,args.workers)
