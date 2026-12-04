"""Run V5.1 through the preserved offline Force harness and compare stored controls."""
from argparse import ArgumentParser
import json
import os
from pathlib import Path
from unittest.mock import patch

import numpy as np

import closed_loop as force
import evaluate_formal_disturbance as v1
from experiment51 import estimator
from filter51 import Settings51
from scenarios import CAPTURE, Case, calibration
from v5_filter import Settings

NEW_CASE = (Case(5417,'reverse',.74,1.1,.95,.75,1.75,.45,.14,-.32,9.,.7),
            force.Model(reflected_kg_per_slider=33.,damping_n_s_m=1150.,force_tau_s=.022,
                        command_delay_cycles=1,load_scale=1.2))


def controlled_run(case,model,name,cal,geo,config,setting):
    if name!='V5.1':
        return force.run(case,model,name,Settings(),cal,geo,config)
    # The legacy offline simulator selects quiet gyro calibration for its V5
    # slot. Substitute the candidate locally with that exact same schedule.
    with patch.object(force,'make_estimator',side_effect=estimator):
        return force.run(case,model,'V5',setting,cal,geo,config)


def run(out,old,setting):
    raw=v1.read_json(old/'closed_loop.json')
    config=v1.read_json(CAPTURE/'motion_parent_configuration.json')
    assert raw['force_config']==config['effective_pid']
    assert raw['attitude_config']==config['plan']['attitude_parameters']
    assert raw['actuator_policy']==config['output_policy']
    cal,geo=calibration()
    report={}
    for key,(case,model) in (force.LOOPS | {'independent_reversal':NEW_CASE}).items():
        traces,failures={},{}
        for name in (*force.METHODS,'V5.1'):
            previous=old/f'{key}_{name}.npz'
            if previous.exists():
                with np.load(previous) as f:
                    traces[name]={k:v for k,v in f.items()}
                # The original NPZ remains the canonical immutable result.
                (out/previous.name).symlink_to(os.path.relpath(previous.resolve(),out.resolve()))
                continue
            if name in raw['cases'].get(key,{}).get('failures',{}):
                failures[name]=raw['cases'][key]['failures'][name]
                continue
            try:
                traces[name]=controlled_run(case,model,name,cal,geo,config,setting)
            except (ValueError,RuntimeError,np.linalg.LinAlgError) as exc:
                failures[name]=str(exc).replace('V5:','V5.1:') if name=='V5.1' else str(exc)
                print(key,name,failures[name],flush=True)
                continue
            np.savez_compressed(out/f'{key}_{name}.npz',**traces[name])
            print(key,name,force.metrics(traces[name])['true_active_so3_rmse_deg'],flush=True)
        for x in traces.values():
            if 'native' in traces:
                for field in ('t','base_rate'):
                    np.testing.assert_array_equal(x[field],traces['native'][field])
        report[key]=dict(metrics={name:force.metrics(x) for name,x in traces.items()},
            frequency=force.frf(traces) if len(traces)==5 else None, failures=failures,
            baseline_source='V5 closed loop matched time and input' if key in raw['cases'] else 'new controls executed on common independent input')
    force.plot_cases(out,report)
    (out/'closed_loop.json').write_text(json.dumps(v1.clean(dict(hardware_write_count=0,
        original_results=str(old),force_config=config['effective_pid'],attitude_config=config['plan']['attitude_parameters'],
        actuator_policy=config['output_policy'],settings=setting.__dict__,cases=report)),indent=2,allow_nan=False)+'\n')


if __name__=='__main__':
    p=ArgumentParser(description=__doc__)
    for k in ('out','previous','selection'):
        p.add_argument('--'+k,type=Path,required=True)
    a=p.parse_args()
    a.out.mkdir(parents=True,exist_ok=False)
    run(a.out,a.previous,Settings51(**v1.read_json(a.selection)['selected']))
