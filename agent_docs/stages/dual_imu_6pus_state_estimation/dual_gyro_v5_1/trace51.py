"""Export reusable raw synthetic streams and common-sample predictions."""
from argparse import ArgumentParser
from pathlib import Path
import json

import numpy as np

from experiment51 import HOLDOUT, METHODS, estimator
from filter51 import Settings51
from scenarios import EPOCH, calibration, dataset, parameters, trajectory
from v5_filter import Settings
from v5_replay import replay


def run(out,selected,cases):
    cal,geo=calibration()
    for name in cases:
        case=HOLDOUT[name]
        rows,joints,t,r,p,b0=dataset(case,cal)
        times=EPOCH+np.rint(t*1e9).astype(np.int64)
        observers={k:estimator(k,cal,geo,selected if k=='V5.1' else Settings()) for k in METHODS}
        states=replay(rows,joints,times,b0,observers,(EPOCH+2_000_000_000,EPOCH+4_000_000_000))
        fields=('receipt_ns','receiver_ros_ns','header_ns','orientation_xyzw','gyro_rad_s','acceleration_m_s2')
        inputs={f'{side}_{field}':np.asarray([row[field] for row in rows if row['sensor']==side])
                for side in ('base','platform') for field in fields}
        cols=('now_ns','actual_positions_steps','per_axis_rx_done_monotonic_ns','fault_codes')
        inputs.update({f'enc_{k}':np.asarray([row[k] for row in joints]) for k in cols})
        rel=trajectory(t,case,parameters(case))[2]
        signals={f'{name.replace(".","_")}_{field}':np.asarray([x[field] for x in seq])
                 for name,seq in states.items() for field in ('r_wp','p_bp_m','v_bp_m_s')}
        np.savez_compressed(out/f'{name}.npz',query_ns=times,t_s=t,qb0=b0,platform_rotation_truth=r,
                            platform_position_world_truth_m=p,platform_position_base_truth_m=rel,**inputs,**signals)
        print(name,len(times),flush=True)


if __name__=='__main__':
    p=ArgumentParser(description=__doc__)
    for k in ('out','selection'):
        p.add_argument('--'+k,type=Path,required=True)
    p.add_argument('--cases',nargs='+',choices=list(HOLDOUT),default=list(HOLDOUT))
    a=p.parse_args()
    a.out.mkdir(parents=True,exist_ok=False)
    run(a.out,Settings51(**json.loads(a.selection.read_text())['selected']),a.cases)
