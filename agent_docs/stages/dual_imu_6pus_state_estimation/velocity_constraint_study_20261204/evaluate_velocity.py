"""Causal same-input evaluation for A/B/C and a frozen velocity candidate."""
from argparse import ArgumentParser
from concurrent.futures import ProcessPoolExecutor, as_completed
import csv
from dataclasses import asdict, dataclass, replace
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial.transform import Rotation

from benchmark import QUIET, RawFK, StudyCase, axis_rms, write_json
from candidate import CandidateSettings, ClosureFusion
from filter51 import DualGyro51, Settings51
from motion_weighted import MotionWeightedEndpoint
from scenarios import EPOCH, STEP, START, STOP, actual_kinematics, calibration, parameters, sensor_packets, trajectory
from v4_replay import bias_window
from v5_replay import SharedGeometry, feed_imu, observe_joint
from velocity_fusion import EndpointPoseFusion, RatePolicy, VelocityFusion


@dataclass(frozen=True)
class MotionCase(StudyCase):
    scan_ms: float = 3.3
    timestamp_ms: float = 0.
    jitter_ms: float = 0.


@dataclass(frozen=True)
class Variant:
    accel_weight: float = .35
    fixed_fk_steps: float = 1.
    adaptive_pose: bool = False
    policy: RatePolicy = RatePolicy()
    lever_arms: bool = True
    accel_bias: bool = True
    motion_accel_high: float | None = None


DEV = {
    'plain':MotionCase(22013,'coupled',1.05,.7),
    'reversals':MotionCase(22027,'reverse',1.15,1.6,1.9,.8,2.1,.5,.18,.2,7.,
                           accel_bias=.06,lever_mm=3.,scan_ms=7.,timestamp_ms=3.,jitter_ms=1.2),
    'slow':MotionCase(22039,'single',.32,2.1,1.3,1.25,1.2,.5,.18,-.3,8.,
                     accel_bias=.06,lever_mm=3.),
    'fast':MotionCase(22057,'chirp',1.62,1.8,1.2,.9,1.2,.6,.08,0.,10.,
                     accel_bias=.04,lever_mm=4.,scan_ms=8.,jitter_ms=1.5),
}

MASTER = Variant()
POSE_ONLY = replace(MASTER, policy=replace(MASTER.policy,use_rate=False))
DEVELOPMENT = {
    'tempered_rate':MASTER,
    'tempered_rate_full_inertial':replace(MASTER,accel_weight=.8),
    'pose_only_calibrated_inertial':replace(POSE_ONLY,accel_weight=.8),
    'pose_only_no_inertial':replace(POSE_ONLY,accel_weight=0.,accel_bias=False),
    'pose_only_updated':POSE_ONLY,
}
COMMON = MotionCase(23009,posture=1.55)
SWEEP = MotionCase(23053,'chirp',1.45,1.65)
HOLDOUT = {
    'nominal':COMMON, 'zero':replace(COMMON,zero=2.6),'geometry':replace(COMMON,geometry=1.7),
    'play':replace(COMMON,play=2.4),'installation':replace(COMMON,mount_deg=1.,lever_mm=6.),
    'gyro_bias':replace(COMMON,gyro_deg_s=.35),'accel_bias':replace(COMMON,accel_bias=.10),
    'sweep_nominal':SWEEP,'sweep_imu_clock':replace(SWEEP,skew_ms=13.),
    'sweep_scan':replace(SWEEP,scan_ms=12.,timestamp_ms=4.,jitter_ms=1.5),
    'slow_near_resolution':MotionCase(23131,'single',.24,2.1,1.3,.9,1.25,.3,.10,0.,5.),
    'combined':MotionCase(23159,'reverse',1.37,2.,2.,1.4,2.2,1.,.22,-.6,11.,
                            accel_bias=.085,lever_mm=7.,scan_ms=8.,timestamp_ms=3.,jitter_ms=1.3),
    'rapid_reversal':MotionCase(23167,'reverse',1.75,2.3,play=2.1,scan_ms=7.,jitter_ms=1.2),
}
TOTAL = 29.5


def acquisition(case, cal):
    latent = parameters(case)
    rng = np.random.default_rng(case.seed+41)
    latent['bias_a'] += case.accel_bias*rng.normal(size=(2,3))
    physical_cal = dict(cal)
    for side in ('B','P'):
        physical_cal[f'l_{side}_m'] = np.asarray(cal[f'l_{side}_m'])+case.lever_mm*.001*rng.normal(size=3)
    imu = [r for r in sensor_packets(case,latent,physical_cal) if r['receipt_ns'] <= EPOCH+TOTAL*1e9]
    time = np.arange(.02,TOTAL,.02)
    phase = np.linspace(1.,1/6,6)
    delay = case.scan_ms*.001*phase + rng.uniform(0,case.jitter_ms*.001,(len(time),6))
    rx = time[:,None]-delay
    true_time = rx-case.timestamp_ms*.001*phase
    physical = actual_kinematics(latent)
    q = np.empty_like(rx)
    for axis in range(6):
        base,platform,p = trajectory(true_time[:,axis],case,latent)
        pivot = p+(base.inv()*platform).apply(physical.platform_anchors_body[axis])
        xy = pivot[:,:2]-physical.base_anchors[axis,:2]
        q[:,axis] = pivot[:,2]-np.sqrt(physical.strut_length**2-np.sum(xy*xy,axis=1))
    q = 1000+(q-.05)/STEP+latent['zero']
    if case.play:
        for i in range(1,len(time)):
            q[i] = np.clip(q[i-1],q[i]-case.play,q[i]+case.play)
    joints = [dict(now_ns=int(EPOCH+round(t*1e9)),uart_cycle_sequence=i,
        actual_positions_steps=steps,per_axis_rx_done_monotonic_ns=(EPOCH+np.rint(r*1e9)).astype(np.int64),
        fault_codes=[0]*6)
        for i,(t,r,steps) in enumerate(zip(time,rx,np.rint(q)))]
    t = np.arange(.141,TOTAL,.02)
    queries = EPOCH+np.rint(t*1e9).astype(np.int64)
    qb0 = next(r['orientation_xyzw'] for r in imu if r['sensor']=='base')
    return imu,joints,t,queries,qb0,latent,physical


def estimator_for(name, cal, geo, choice):
    if name=='A':
        return DualGyro51(cal,geo,Settings51())
    if name=='B':
        return ClosureFusion(cal,geo,CandidateSettings(joint_velocity=False))
    if name=='C':
        return ClosureFusion(cal,geo,CandidateSettings())
    if name=='FK':
        return RawFK(cal,geo)
    setting = CandidateSettings(accel_weight=choice.accel_weight, fixed_fk_steps=choice.fixed_fk_steps,
        accel_bias=choice.accel_bias, lever_arms=choice.lever_arms)
    if choice.motion_accel_high is not None:
        return MotionWeightedEndpoint(cal,geo,setting,choice.motion_accel_high)
    if not choice.policy.use_rate:
        return EndpointPoseFusion(cal,geo,setting,choice.adaptive_pose)
    return VelocityFusion(cal,geo,setting,replace(choice.policy,motion_noise_pose=choice.adaptive_pose))


def replay(imu,joints,queries,qb0,cal,geo,choices,quiet,diagnose=False):
    observers = {name:estimator_for(name,cal,geo,variant) for name,variant in choices.items()}
    endpoint = [v for k,v in observers.items() if k not in ('A','FK')]
    if endpoint:
        geom = SharedGeometry(endpoint[0].geometry)
        for v in endpoint:
            v.geometry = geom
    events = [(r['receipt_ns'],0,r) for r in imu]+[(r['now_ns'],1,r) for r in joints]
    if quiet is not None:
        events.append((quiet[1],2,bias_window(imu,*quiet)))
    events.sort(key=lambda e:(e[0],e[1]))
    traces = {name:[] for name in choices}
    boot = {}
    index = 0
    for now in queries:
        while index<len(events) and events[index][0]<=now:
            _,kind,row = events[index]
            index += 1
            for name,v in observers.items():
                if kind==0:
                    feed_imu(v,row)
                elif kind==1:
                    observe_joint(v,row)
                    if name!='FK' and name not in boot and v.rotation is not None:
                        boot[name]=(v.state_ns,v.p.copy(),v.v.copy(),v.rotation.copy())
                elif name!='FK':
                    v.set_quiet_gyro_bias(row)
        for name,v in observers.items():
            result = v.estimate(int(now),qb0)
            if diagnose and result['valid']:
                b,p = (v.gyros[s][1] for s in ('B','P'))
                R = np.asarray(result['r_bp'])
                result.update(fk_id=v.seq,fk_time=v.anchor['stamp'],fk_v=v.anchor['v'],
                    fk_omega=v.anchor['omega'],gyro_omega=R@p-b,
                    fk_qd=v.anchor['qd'])
                if name!='FK':
                    result['state_std']=np.sqrt(np.diag(v.P))[:9]
                    result['velocity_anchor_std']=np.sqrt(np.diag(v.anchor['covariance']))[6:9]
                    result['rate_weight']=(v.anchor_info or {}).get('rate_weight')
            traces[name].append(result)
    for key,(stamp,p,v,R) in boot.items():
        start = next(iter(boot.values()))
        assert stamp==start[0], (key,stamp,start[0])
        for measured,expected in zip((p,v,R),start[1:]):
            np.testing.assert_allclose(measured,expected,rtol=1e-10,atol=1e-10)
    return traces


def true_rates(case, latent, physical, t):
    h = .0005
    bl,pl,xl = trajectory(t-h,case,latent)
    br,pr,xr = trajectory(t+h,case,latent)
    omega = ((br.inv()*pr)*(bl.inv()*pl).inv()).as_rotvec()/(2*h)
    v = (xr-xl)/(2*h)
    def sliders(b,p,x):
        R = (b.inv()*p).as_matrix()
        pivot = x[:,None,:]+np.einsum('nij,kj->nki',R,physical.platform_anchors_body)
        xy = pivot[:,:,:2]-physical.base_anchors[:,:2]
        return pivot[:,:,2]-np.sqrt(physical.strut_length**2-np.sum(xy**2,axis=2))
    qd = (sliders(br,pr,xr)-sliders(bl,pl,xl))/(2*h)
    return v,omega,qd


def regimes(t,v,qd):
    motion = (t>=START)&(t<=STOP)
    joint_max = np.max(abs(qd)/STEP,axis=1)
    acceleration = np.linalg.norm(np.gradient(v,t,axis=0),axis=1)
    # Direction changes of the actual plant, defined before inspecting algorithms.
    past = np.roll(qd,2,axis=0)
    future = np.roll(qd,-2,axis=0)
    reversal = np.any((past*future<0)&(np.maximum(abs(past),abs(future))>30*STEP),axis=1)
    return dict(dynamic=motion, quiet=(t>=21), low_speed=motion&(joint_max<60),
        reversal=motion&reversal, accelerating=motion&~reversal&(acceleration>.07),
        cruise=motion&~reversal&(acceleration<=.07)&(joint_max>=60))


def evaluate(case, choices, keep_trace=False):
    cal,geo = calibration()
    imu,joints,t,queries,qb0,latent,physical = acquisition(case,cal)
    traces = replay(imu,joints,queries,qb0,cal,geo,choices,QUIET,keep_trace)
    keep = np.all([[r['valid'] for r in seq] for seq in traces.values()],axis=0)
    assert keep.any()
    t,queries = t[keep],queries[keep]
    b,p,x = trajectory(t,case,latent)
    relative = b.inv()*p
    v,omega,qd = true_rates(case,latent,physical,t)
    groups = regimes(t,v,qd)
    records,series = {},{}
    for name,trace in traces.items():
        rows = [r for r,valid in zip(trace,keep) if valid]
        series[name] = s = dict(rotation=(Rotation.from_matrix([r['r_bp'] for r in rows])*relative.inv()).as_rotvec(degrees=True),
                position=1000*(np.asarray([r['p_bp_m'] for r in rows])-x),
                velocity=1000*(np.asarray([r['v_bp_m_s'] for r in rows])-v))
        if keep_trace:
            ftime = (np.asarray([r['fk_time'] for r in rows])-EPOCH)*1e-9
            vf,wf,qv = true_rates(case,latent,physical,ftime)
            s['anchor_velocity'] = 1000*(np.asarray([r['fk_v'] for r in rows])-vf)
            s['anchor_angular_velocity'] = np.rad2deg(np.asarray([r['fk_omega'] for r in rows])-wf)
            s['gyro_angular_velocity'] = np.rad2deg(np.asarray([r['gyro_omega'] for r in rows])-omega)
            s['encoder_rate_steps_s'] = (np.asarray([r['fk_qd'] for r in rows])-qv)/STEP
            if name!='FK':
                s['velocity_sigma_mm_s'] = 1000*np.asarray([r['state_std'][3:6] for r in rows])
                s['anchor_velocity_sigma_mm_s'] = 1000*np.asarray([r['velocity_anchor_std'] for r in rows])
        records[name] = {'available':sum(r['valid'] for r in trace)}
        for key,g in groups.items():
            records[name][key] = {k:axis_rms(value[g]) for k,value in s.items()} if g.any() else None
            if keep_trace and g.any() and name!='FK':
                u = s['anchor_velocity'][g] / s['anchor_velocity_sigma_mm_s'][g]
                records[name][key]['anchor_velocity_scaled_error_rms'] = axis_rms(u)
                z = s['velocity'][g] / s['velocity_sigma_mm_s'][g]
                records[name][key]['posterior_velocity_scaled_error_rms'] = axis_rms(z)
    summary=dict(case=asdict(case),paired=int(keep.sum()),requested=len(keep),counts={k:int(g.sum()) for k,g in groups.items()},
                 scores=records)
    if keep_trace:
        return summary, dict(query_ns=queries, **{f'phase_{k}':g for k,g in groups.items()},
                             **{f'{name}_{k}':x for name,s in series.items() for k,x in s.items()})
    return summary,None


def loss(row):
    dyn = row['dynamic']
    return sum(np.linalg.norm(dyn[key])/scale for key,scale in [('rotation',.30),('position',.30),('velocity',4.)])


def read_variant(data):
    return Variant(**(dict(data)|{'policy':RatePolicy(**data['policy'])}))


def develop(out, jobs):
    bank = dict(A=None,B=None,C=None) | DEVELOPMENT
    with ProcessPoolExecutor(max_workers=jobs) as pool:
        work = {key:pool.submit(evaluate,case,bank) for key,case in DEV.items()}
        results = {key:r.result()[0] for key,r in work.items()}
    scores = {name:float(np.mean([loss(s['scores'][name]) for s in results.values()])) for name in bank}
    chosen = min(DEVELOPMENT,key=scores.get)
    write_json(out/'selection.json',dict(selected_name=chosen,selected=asdict(DEVELOPMENT[chosen]),
        loss=scores,candidates={k:asdict(v) for k,v in DEVELOPMENT.items()},cases=results,
        development_seeds=[v.seed for v in DEV.values()]))
    print('frozen:', chosen, scores, flush=True)


def randomized(seed):
    rng=np.random.default_rng(seed+19)
    return MotionCase(seed, str(rng.choice(['coupled','single','reverse','chirp'])), rng.uniform(.55,1.6),
        rng.uniform(.55,2.6),rng.uniform(0,2.5),rng.uniform(0,1.8),rng.uniform(0,2.5),rng.uniform(0,1.0),
        rng.uniform(0,.29),rng.uniform(-.9,.9),rng.uniform(-7.,14.),rng.uniform(.55,1.5),
        rng.uniform(0,.085),rng.uniform(0,7.5),rng.uniform(3.3,11.),rng.uniform(0.,4.),rng.uniform(0.,1.3))


FIELDS=('rotation','position','velocity')


def summarize(out, hold, mc):
    aggregate={}
    with (out/'comparison.csv').open('w',newline='') as f:
        writer=csv.writer(f)
        writer.writerow(['split','case','method','phase','samples','rotation_deg','position_mm','velocity_mm_s'])
        for split,rows in [('fixed',hold),('monte_carlo',mc)]:
            record={}
            for key,s in rows.items():
                for name,v in s['scores'].items():
                    for phase,n in s['counts'].items():
                        if n:
                            writer.writerow((split,key,name,phase,n,*(np.linalg.norm(v[phase][field]) for field in FIELDS)))
            for name in next(iter(rows.values()))['scores']:
                phases={}
                for phase in next(iter(rows.values()))['counts']:
                    values = {key:[np.linalg.norm(s['scores'][name][phase][key]) for s in rows.values()
                                   if s['counts'][phase]>=10] for key in FIELDS}
                    reference = {key:[np.linalg.norm(s['scores']['A'][phase][key]) for s in rows.values()
                                      if s['counts'][phase]>=10] for key in FIELDS}
                    fields={}
                    for k in FIELDS:
                        value = np.asarray(values[k])
                        if len(value):
                            delta=value-reference[k]
                            draws=np.random.default_rng(617).choice(delta,(4000,len(delta)),replace=True).mean(axis=1)
                            fields[k]=dict(cases=len(value),median=float(np.median(value)),mean=float(value.mean()),
                                p90=np.percentile(value,90), wins_vs_A=int((delta<0).sum()),
                                paired_mean_delta_vs_A=float(delta.mean()),paired_95_vs_A=np.percentile(draws,[2.5,97.5]))
                    phases[phase]=fields
                record[name]=phases
            aggregate[split]=record
    write_json(out/'truth.json',dict(hardware_write_count=0,fixed=hold,monte_carlo=mc,aggregate=aggregate))
    fig,axes=plt.subplots(3,1,figsize=(12,8),sharex=True,layout='constrained')
    for ax,key,label in zip(axes,FIELDS,('SO(3) (deg)','XYZ (mm)','Velocity (mm/s)')):
        for name in next(iter(hold.values()))['scores']:
            ax.plot(range(len(hold)),[np.linalg.norm(s['scores'][name]['dynamic'][key]) for s in hold.values()],
                    'o-',ms=3,label=name)
        ax.set_ylabel(label)
        ax.grid(alpha=.2)
    axes[0].legend(ncols=5)
    axes[-1].set_xticks(range(len(hold)),list(hold),rotation=25,ha='right')
    fig.savefig(out/'fixed_comparison.png',dpi=155)
    plt.close(fig)


def validate(out, selection, mc_count, workers):
    selection=json.loads(selection.read_text())
    choices=dict(FK=None,A=None,B=None,C=None,D=read_variant(selection['selected']))
    hold,mc={},{}
    with ProcessPoolExecutor(max_workers=workers) as pool:
        work = {pool.submit(evaluate,c,choices,True):(key,True) for key,c in HOLDOUT.items()}
        work.update({pool.submit(evaluate,randomized(seed),choices):(str(seed),False)
                     for seed in range(24000,24000+mc_count)})
        for future in as_completed(work):
            key,is_fixed=work[future]
            report,raw=future.result()
            if is_fixed:
                hold[key]=report
                np.savez_compressed(out/f'{key}.npz',**raw)
            else:
                mc[key]=report
            print('fixed' if is_fixed else 'Monte Carlo',key,flush=True)
    summarize(out,{k:hold[k] for k in HOLDOUT},dict(sorted(mc.items())))


if __name__=='__main__':
    cli=ArgumentParser(description=__doc__)
    cli.add_argument('stage', choices=('dev','verify'))
    cli.add_argument('--out',required=True,type=Path)
    cli.add_argument('--workers',type=int,default=6)
    cli.add_argument('--selection',type=Path)
    cli.add_argument('--mc',type=int,default=18)
    args=cli.parse_args()
    if args.stage=='verify' and (args.selection is None or args.mc<1):
        cli.error('verification requires a frozen --selection and positive --mc')
    args.out.mkdir(parents=True,exist_ok=False)
    if args.stage=='dev':
        develop(args.out,args.workers)
    else:
        validate(args.out,args.selection,args.mc,args.workers)
