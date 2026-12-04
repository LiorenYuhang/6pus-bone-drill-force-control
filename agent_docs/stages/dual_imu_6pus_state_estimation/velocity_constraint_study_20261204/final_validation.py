"""Fresh holdout for the acceleration-scheduled endpoint variant after stage 1."""
from argparse import ArgumentParser
from concurrent.futures import ProcessPoolExecutor, as_completed
from dataclasses import asdict, replace
from pathlib import Path

from benchmark import write_json
from evaluate_formal_disturbance import read_json
from evaluate_velocity import MotionCase, POSE_ONLY, evaluate, randomized, read_variant, summarize

FINAL=replace(POSE_ONLY,motion_accel_high=.8)
NOMINAL=MotionCase(26023,'coupled',1.0,1.45)
FAST=MotionCase(26041,'chirp',1.55,1.7)
FIXED={
    'fresh_nominal':NOMINAL,
    'fresh_zeros':replace(NOMINAL,zero=2.25),
    'fresh_geometry':replace(NOMINAL,geometry=1.3),
    'fresh_reversal':MotionCase(26043,'reverse',1.18,1.95,1.1,.8,2.2,.65,.16,.25,9.,
                             accel_bias=.07,lever_mm=4.5,scan_ms=7.,jitter_ms=1.3),
    'fresh_slow':MotionCase(26053,'single',.24,2.3,1.7,.85,1.8,.6,.21,-.25,8.,
                           accel_bias=.07,lever_mm=5.),
    'fresh_sweep':FAST,
    'fresh_sweep_timing':replace(FAST,scan_ms=11.,timestamp_ms=4.,jitter_ms=1.2,skew_ms=12.),
    'fresh_mount_and_bias':replace(NOMINAL,mount_deg=1.,gyro_deg_s=.26,accel_bias=.09,lever_mm=7.),
    'fresh_combination':MotionCase(26069,'reverse',1.42,2.1,1.7,1.3,1.8,.9,.23,-.55,12.,
                                  accel_bias=.09,lever_mm=7.,scan_ms=8.5,timestamp_ms=3.,jitter_ms=.95),
}


def run(out,selection,workers,count):
    d=read_variant(read_json(selection)['selected'])
    # Keep label D for the stage-one frozen variant; E is the new test candidate.
    bank=dict(FK=None,A=None,B=None,C=None,D=d,E=FINAL)
    write_json(out/'selection.json',dict(selected_name='motion_weighted_endpoint',
        selected=asdict(FINAL), rationale='Stage-one low-speed and quiet errors motivate activity scheduling.',
        threshold_steps_s=[60,200], fresh_seeds=[c.seed for c in FIXED.values()],
        monte_carlo_seed_first=27000,monte_carlo_count=count))
    hold,mc={},{}
    with ProcessPoolExecutor(max_workers=workers) as pool:
        jobs={pool.submit(evaluate,case,bank,True):(key,True) for key,case in FIXED.items()}
        jobs.update({pool.submit(evaluate,randomized(seed),bank,False):(str(seed),False)
                     for seed in range(27000,27000+count)})
        for future in as_completed(jobs):
            key,is_fixed=jobs[future]
            y,raw=future.result()
            if is_fixed:
                hold[key]=y
            else:
                mc[key]=y
            print('fixed' if is_fixed else 'Monte Carlo',key,flush=True)
    summarize(out,{k:hold[k] for k in FIXED},dict(sorted(mc.items())))


if __name__=='__main__':
    cli=ArgumentParser(description=__doc__)
    cli.add_argument('--out',required=True,type=Path)
    cli.add_argument('--selection',required=True,type=Path)
    cli.add_argument('--workers',type=int,default=7)
    cli.add_argument('--mc',type=int,default=16)
    args=cli.parse_args()
    args.out.mkdir(parents=True,exist_ok=False)
    run(args.out,args.selection,args.workers,args.mc)
