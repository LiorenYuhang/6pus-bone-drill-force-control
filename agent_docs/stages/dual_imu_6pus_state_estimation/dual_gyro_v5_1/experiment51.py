"""Common raw data replay, small development selection and independent V5.1 holdout."""
from argparse import ArgumentParser
from dataclasses import asdict, replace
from pathlib import Path
import json

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

import evaluate_formal_disturbance as v1
from evaluate_v5 import random_case
from filter51 import DualGyro51, Settings51
from scenarios import Case, EPOCH, START, STOP, calibration, dataset, parameters, trajectory
from v5_filter import Settings
from v5_replay import make_estimator, replay, scores

DEV = dict(nominal=Case(5103), translation=Case(5109,'reverse',1.12,1.1,1.4,.65,1.6,.40,.15,.3,7.),
           gyro_clock=Case(5113,'chirp',1.23,.8,.1,.4,.5,.2,.19,-.25,10.))
HOLDOUT = dict(nominal=Case(5151), fixed_zero=Case(5157,zero=2.0),
    geometry=Case(5167,'coupled',1.05,1.5,geometry=1.65), backlash=Case(5171,'reverse',play=2.2),
    lever_clock=Case(5179,'chirp',1.5,1.2,skew_ms=12.),
    gyro=Case(5189,gyro_deg_s=.29), heading=Case(5197,heading_deg=-.9),
    combined=Case(5209,'chirp',1.42,1.5,1.8,1.3,1.8,.65,.22,.58,13.))
METHODS = ('V3','V4','V5','V5.1')


def estimator(name, cal, geo, settings):
    if isinstance(settings,Settings51):
        return DualGyro51(cal,geo,settings)
    return make_estimator(name,cal,geo,settings)


def evaluate(case, bank, cal, geo):
    imu,joints,t,r,p,b0 = dataset(case,cal)
    times = EPOCH+np.rint(t*1e9).astype(np.int64)
    observers = {name:estimator(name,cal,geo,setting) for name,setting in bank.items()}
    traces = replay(imu,joints,times,b0,observers,(EPOCH+2_000_000_000,EPOCH+4_000_000_000))
    result,valid = scores(t,traces,r,p,START,STOP)
    assert valid.all()
    true_b,_,true_pos = trajectory(t,case,parameters(case))
    true_velocity = np.gradient(true_pos,t,axis=0)
    late=(t>=STOP+5)&(t<=STOP+30)
    active=(t>=START)&(t<=STOP)
    for name,trace in traces.items():
        pos = np.asarray([x['p_bp_m'] for x in trace])
        vel = np.asarray([x['v_bp_m_s'] for x in trace])
        a = (pos-true_pos)*1000.
        b = (vel-true_velocity)*1000.
        def rms(x):
            return np.sqrt(np.mean(x*x,axis=0))
        result[name].update(relative_p_rmse_mm=rms(a),relative_active_p_rmse_mm=rms(a[active]),
            relative_v_rmse_mm_s=rms(b),relative_active_v_rmse_mm_s=rms(b[active]),
            relative_late_velocity_bias_mm_s=b[late].mean(0),
            relative_late_position_drift_mm_s=np.polyfit(t[late],a[late],1)[0])
    return dict(case=asdict(case), paired=int(valid.sum()), scores=result)


def objective(s):
    return (s['so3_rmse_deg']/.3 + .4*np.linalg.norm(s['relative_active_p_rmse_mm'])/.2
            + .2*np.linalg.norm(s['relative_active_v_rmse_mm_s'])/10.)


def run(out,n):
    cal,geo = calibration()
    config = Settings51()
    bank = dict(full=config, no_accel_bias=replace(config,accel_bias=False),
                no_accel=replace(config,accel_weight=0.,accel_bias=False),
                without_fixed_fk=replace(config,fixed_fk_steps=0.))
    dev = {}
    for key,case in DEV.items():
        dev[key]=evaluate(case,bank,cal,geo)
        print('development',key,flush=True)
    loss = {k:float(np.mean([objective(v['scores'][k]) for v in dev.values()])) for k in bank}
    selected_key=min(loss,key=loss.get)
    selected=bank[selected_key]
    (out/'selection.json').write_text(json.dumps(v1.clean(dict(development=dev,loss=loss,
        selected_name=selected_key,selected=asdict(selected))),indent=2,allow_nan=False)+'\n')
    basic = dict(V3=Settings(), V4=Settings(), V5=Settings())
    basic['V5.1']=selected
    variants={'without_consider' if selected.fixed_fk_steps else 'with_consider':
                  replace(selected,fixed_fk_steps=0. if selected.fixed_fk_steps else 1.),
              'accel_bias_toggle':replace(selected,accel_bias=not selected.accel_bias),
              'legacy_FQ':replace(selected,exact_jacobians=False),
              'accel_toggle':replace(selected,accel_weight=0. if selected.accel_weight else .35),
              'no_levers':replace(selected,lever_arms=False)}
    if not selected.accel_weight:
        variants.pop('no_levers')
        variants['accel_without_levers']=replace(selected,accel_weight=.35,lever_arms=False)
        variants['accel_bias_toggle']=replace(selected,accel_weight=.35,accel_bias=True)
    hold={}
    for key,case in HOLDOUT.items():
        hold[key]=evaluate(case,basic | variants,cal,geo)
        print('holdout',key,flush=True)
    mc={}
    for j in range(n):
        seed=5300+j
        mc[str(seed)]=evaluate(random_case(seed),basic,cal,geo)
        print('Monte Carlo',seed,flush=True)
    aggregate={}
    for label,group in [('holdout',hold),('monte_carlo',mc)]:
        aggregate[label]=agg={}
        for name in next(iter(group.values()))['scores']:
            fields=('so3_rmse_deg','anchor_jump_p95_deg','relative_p_rmse_mm','relative_active_p_rmse_mm',
                    'relative_active_v_rmse_mm_s','relative_late_velocity_bias_mm_s','relative_late_position_drift_mm_s',
                    'late_bias_deg','late_drift_deg_s')
            agg[name]={key:np.median([v['scores'][name][key] for v in group.values()],axis=0) for key in fields}
            if name=='V5.1':
                continue
            paired=np.array([v['scores']['V5.1']['so3_rmse_deg']-v['scores'][name]['so3_rmse_deg'] for v in group.values()])
            boot=np.random.default_rng(73).choice(paired,(3000,len(paired)),replace=True).mean(1)
            agg[name].update(v51_minus_ref_mean_deg=paired.mean(),v51_wins=int((paired<0).sum()),
                             paired_bootstrap_95_deg=np.percentile(boot,[2.5,97.5]))
    (out/'open_loop.json').write_text(json.dumps(v1.clean(dict(hardware_write_count=0,holdout=hold,
        monte_carlo=mc,aggregate=aggregate)),indent=2,allow_nan=False)+'\n')
    fig,ax=plt.subplots(1,2,figsize=(13,4.5),layout='constrained')
    for i,key in enumerate(METHODS):
        pos=np.arange(len(hold))+(i-1.5)*.2
        for axis,field,unit in zip(ax,('so3_rmse_deg','relative_active_p_rmse_mm'),('deg','mm')):
            axis.bar(pos,[np.linalg.norm(v['scores'][key][field]) for v in hold.values()],.2,label=key)
            axis.set_xticks(np.arange(len(hold)),hold,rotation=35,ha='right')
            axis.set_ylabel(f'{field} ({unit})')
    ax[0].legend()
    fig.savefig(out/'truth_comparison.png',dpi=150)
    plt.close(fig)
    fig,ax=plt.subplots(1,2,figsize=(12,4.5),layout='constrained')
    names=['V5','V5.1',*variants]
    for axis,field in zip(ax,('so3_rmse_deg','relative_active_v_rmse_mm_s')):
        series=[[np.linalg.norm(x['scores'][k][field]) for x in hold.values()] for k in names]
        axis.boxplot(series)
        axis.set_xticks(np.arange(1,len(names)+1),names,rotation=40,ha='right')
        axis.set_ylabel(field)
    fig.savefig(out/'ablation.png',dpi=150)
    plt.close(fig)


if __name__=='__main__':
    p=ArgumentParser(description=__doc__)
    p.add_argument('--out',type=Path,required=True)
    p.add_argument('--mc',type=int,default=12)
    a=p.parse_args()
    a.out.mkdir(parents=True,exist_ok=False)
    run(a.out,a.mc)
