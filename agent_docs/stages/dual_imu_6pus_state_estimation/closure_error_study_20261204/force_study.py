"""Re-execute the preserved original Force controller against the offline plant."""
from argparse import ArgumentParser
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict
from pathlib import Path
from unittest.mock import patch

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

from benchmark import METHODS, observer, write_json
from candidate import CandidateSettings
import closed_loop as force
from evaluate_formal_disturbance import consecutive, read_json
from filter51 import Settings51
from scenarios import CAPTURE, Case, START, STOP, calibration, parameters
from v5_filter import Settings

EXTRA = {
    'independent_directions': (Case(11013,'reverse',.80,1.7,1.1,.6,1.8,.38,.10,-.25,8.,.65),
                              force.Model(damping_n_s_m=1275., force_tau_s=.024)),
}


class RecordedPlant(force.Plant):
    def __init__(self, *args):
        super().__init__(*args)
        self.positions = []

    def advance(self, b, alpha, rb, t):
        self.positions.append((t, *self.pos, *rb.apply(self.pos)))
        return super().advance(b,alpha,rb,t)


def measure_translation(result, positions):
    sample = np.rint(result['t']/force.DT).astype(int)
    np.testing.assert_allclose(positions[sample,0],result['t'],atol=1e-9)
    result['true_relative_p_m'] = positions[sample,1:4]
    result['true_world_p_m'] = positions[sample,4:]
    return translation_errors(result,positions[0,1:4],positions[0,4:])


def translation_errors(result, initial_relative, initial_world):
    relative = 1000*(result['true_relative_p_m']-initial_relative)
    world = 1000*(result['true_world_p_m']-initial_world)
    active = (result['t']>=START)&(result['t']<=STOP)
    tail = (result['t']>=STOP)&(result['t']<=STOP+30.)
    within = np.linalg.norm(relative[tail],axis=1)<=.5
    recovery = next((result['t'][tail][a]-STOP for a,b in consecutive(within) if b-a>=51),None)
    return dict(relative_reference='initial Base-frame plant center',
        true_relative_active_rmse_mm=force.rms(relative[active]),
        true_world_active_rmse_mm=force.rms(world[active]),
        true_relative_active_peak_mm=np.max(np.linalg.norm(relative[active],axis=1)),
        true_relative_tail_rmse_mm=force.rms(relative[tail]),
        true_relative_recovery_s=recovery,
        relative_recovery_integral_mm_s=np.trapz(np.linalg.norm(relative[tail],axis=1),result['t'][tail]))


def drive(case, model, name, settings, cal, geo, cfg):
    plant = []
    def recording(*args):
        instance = RecordedPlant(*args)
        plant.append(instance)
        return instance

    slot = 'V5' if name in ('Candidate','V5.1','IMU only','Raw FK') else name
    chosen = settings if name=='Candidate' else Settings51() if name=='V5.1' else Settings()
    if name in ('Raw FK','IMU only'):
        chosen = None
    with patch.object(force,'Plant',side_effect=recording), patch.object(
            force,'make_estimator',side_effect=lambda _,c,g,s: observer(name,c,g,s)):
        result = force.run(case,model,slot,chosen,cal,geo,cfg)
    return result, measure_translation(result,np.asarray(plant[0].positions))


def run_case(out,key,case,model,settings,cal,geo,cfg):
    valid, failure, scores = {}, {}, {}
    initial = parameters(case)['xy']+np.array([0.,0.,.13261226796206452])
    for name in ('native', *METHODS):
        path = out/f'{key}_{name}.npz'
        if path.exists():
            with np.load(path) as data:
                trace = {k:data[k] for k in data.files}
            pos = translation_errors(trace,initial,initial)
        else:
            try:
                trace, pos = drive(case,model,name,settings,cal,geo,cfg)
            except RuntimeError as exc:
                failure[name] = str(exc).split(': ',1)[-1]
                print(key, name, failure[name], flush=True)
                continue
            np.savez_compressed(path, **trace)
        if valid:
            previous = next(iter(valid.values()))
            for field in ('t','base_rate'):
                np.testing.assert_array_equal(previous[field],trace[field])
        valid[name] = trace
        scores[name] = force.metrics(trace) | pos
        print(key,name,scores[name]['true_active_so3_rmse_deg'],flush=True)
    return dict(case=asdict(case), plant=asdict(model), metrics=scores, failures=failure,
                frequency=force.frf(valid) if valid else {})


def run(out, selection, workers):
    cal,geo = calibration()
    cfg = read_json(CAPTURE/'motion_parent_configuration.json')
    settings = CandidateSettings(**read_json(selection)['settings'])
    with ProcessPoolExecutor(max_workers=workers) as pool:
        jobs = {key:pool.submit(run_case,out,key,case,model,settings,cal,geo,cfg)
                for key,(case,model) in (force.LOOPS | EXTRA).items()}
        cases = {key:job.result() for key,job in jobs.items()}
    write_json(out/'closed_loop.json',dict(hardware_write_count=0,settings=asdict(settings),
        force_config=cfg['effective_pid'], attitude_config=cfg['plan']['attitude_parameters'],
        actuator_policy=cfg['output_policy'], cases=cases))
    fig, axes = plt.subplots(2,1,figsize=(11,7),sharex=True,layout='constrained')
    for name in ('native',*METHODS):
        for axis,field in zip(axes,('true_active_so3_rmse_deg','true_relative_active_rmse_mm')):
            axis.plot(range(len(cases)),[np.linalg.norm(c['metrics'][name][field])
                      if name in c['metrics'] else np.nan for c in cases.values()],marker='o',label=name)
    axes[0].set_ylabel('True SO(3) RMSE (deg)')
    axes[1].set_ylabel('True relative XYZ RMSE (mm)')
    axes[1].set_xticks(range(len(cases)),list(cases),rotation=20,ha='right')
    axes[0].legend(ncols=4)
    fig.savefig(out/'closed_loop.png',dpi=155)
    plt.close(fig)


if __name__=='__main__':
    parser = ArgumentParser(description=__doc__)
    parser.add_argument('--out',type=Path,required=True)
    parser.add_argument('--selection',type=Path,required=True)
    parser.add_argument('--workers',type=int,default=3)
    parser.add_argument('--resume',action='store_true')
    args = parser.parse_args()
    args.out.mkdir(parents=True,exist_ok=args.resume)
    run(args.out,args.selection,args.workers)
