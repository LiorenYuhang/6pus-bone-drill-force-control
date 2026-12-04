"""Held-out ablations of velocity information, fixed uncertainty and IMU terms."""
from argparse import ArgumentParser
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, replace
from pathlib import Path

import numpy as np

from benchmark import write_json
from evaluate_formal_disturbance import read_json
from evaluate_velocity import FIELDS,HOLDOUT,Variant,evaluate,read_variant

KEYS=('nominal','play','sweep_imu_clock','sweep_scan','rapid_reversal','combined')


def run(out,selection,workers):
    selected=read_variant(read_json(selection)['selected'])
    rate=replace(selected.policy,use_rate=True)
    choices=dict(A=None,B=None,C=None,D=selected,
        no_accel=replace(selected,accel_weight=0.,accel_bias=False),
        original_accel_weight=replace(selected,accel_weight=.35),
        no_levers=replace(selected,lever_arms=False),
        no_effective_accel_bias=replace(selected,accel_bias=False),
        fixed_fk_zero_prior=replace(selected,fixed_fk_steps=0.),
        fixed_fk_wide_prior=replace(selected,fixed_fk_steps=3.),
        tempered_rate=replace(selected,policy=rate),
        rate_without_overlap=replace(selected,policy=replace(rate,attenuate_reuse=False)),
        rate_without_direction=replace(selected,policy=replace(rate,direction_uncertainty=False)),
        rate_without_fixed_cross=replace(selected,policy=replace(rate,fixed_rate_cross=False)),
    )
    with ProcessPoolExecutor(max_workers=workers) as pool:
        work={k:pool.submit(evaluate,HOLDOUT[k],choices) for k in KEYS}
        rows={k:f.result()[0] for k,f in work.items()}
    avg={}
    for name in choices:
        avg[name]={}
        for phase in ('dynamic','reversal','low_speed','quiet'):
            groups=[r['scores'][name][phase] for r in rows.values() if r['counts'][phase]>=10]
            avg[name][phase]={f:np.mean([np.linalg.norm(s[f]) for s in groups]) for f in FIELDS}
    write_json(out/'ablation.json',dict(hardware_write_count=0,
        choices={k:asdict(v) if v else None for k,v in choices.items()},cases=rows,mean_of_case_rmse=avg))


if __name__=='__main__':
    cli=ArgumentParser(description=__doc__)
    cli.add_argument('--out',required=True,type=Path)
    cli.add_argument('--selection',required=True,type=Path)
    cli.add_argument('--workers',type=int,default=4)
    args=cli.parse_args()
    args.out.mkdir(parents=True,exist_ok=False)
    run(args.out,args.selection,args.workers)
