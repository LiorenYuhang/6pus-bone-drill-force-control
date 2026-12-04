"""Attribute held-out changes to the measurement front end and update terms."""
from argparse import ArgumentParser
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from pathlib import Path

import numpy as np

from benchmark import HOLDOUT, evaluate, write_json
from candidate import CandidateSettings
from evaluate_formal_disturbance import read_json
from filter51 import Settings51
from scenarios import calibration


def run(out, selection):
    cal,geo = calibration()
    base = CandidateSettings(**read_json(selection)['settings'])
    bank = {'V5.1':Settings51(), 'Candidate':base,
            'legacy_line_only':replace(base,endpoint=False),
            'position_pose_only':replace(base,joint_velocity=False),
            'no_rate_adaptation':replace(base,adaptive=False),
            'no_acceleration':replace(base,accel_weight=0.,accel_bias=False),
            'no_fixed_fk_uncertainty':replace(base,fixed_fk_steps=0.)}
    cases = ('nominal','clock','backlash','combination')
    with ProcessPoolExecutor(max_workers=3) as pool:
        jobs = {k:pool.submit(evaluate,HOLDOUT[k],cal,geo,bank) for k in cases}
        records = {k:job.result()[0] for k,job in jobs.items()}
    mean = {name:{f:float(np.mean([np.linalg.norm(r['scores'][name]['dynamic'][f]) for r in records.values()]))
                       for f in ('rotation','position','velocity')} for name in bank}
    write_json(out/'ablation.json',dict(hardware_write_count=0, holdout=records, means_of_rmse_norms=mean))


if __name__=='__main__':
    parser=ArgumentParser(description=__doc__)
    parser.add_argument('--out',type=Path,required=True)
    parser.add_argument('--selection',type=Path,required=True)
    args=parser.parse_args()
    args.out.mkdir(parents=True,exist_ok=False)
    run(args.out,args.selection)
