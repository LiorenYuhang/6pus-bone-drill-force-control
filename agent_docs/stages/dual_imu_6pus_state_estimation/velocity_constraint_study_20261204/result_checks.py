"""Verify delivered numerical results and export a compact summary CSV."""
from argparse import ArgumentParser
import csv
from pathlib import Path

import numpy as np

from benchmark import write_json
from evaluate_formal_disturbance import read_json


def check(root):
    first=read_json(root/'truth/truth.json')
    final=read_json(root/'final_truth/truth.json')
    history=read_json(root/'final_archived/archived.json')
    force=read_json(root/'final_force/force.json')
    assert all(d['hardware_write_count']==0 for d in (first,final,history,force))
    common={}
    for label,trial in [('first',first),('fresh',final)]:
        counts={(r['requested'],r['paired'],r['counts']['dynamic'])
            for key in ('fixed','monte_carlo') for r in trial[key].values()}
        assert counts=={(1468,1468,700)}
        common[label]=[len(trial['fixed']),len(trial['monte_carlo'])]
    seed_set=lambda d:{r['case']['seed'] for split in ('fixed','monte_carlo') for r in d[split].values()}
    assert not (seed_set(first) & seed_set(final))
    dev=read_json(root/'development/selection.json')
    assert set(dev['development_seeds']).isdisjoint(seed_set(first) | seed_set(final))
    for key,r in first['fixed'].items():
        with np.load(root/'truth'/f'{key}.npz') as file:
            mask=file['phase_dynamic']
            for name,s in r['scores'].items():
                for field in ('rotation','position','velocity'):
                    raw=np.sqrt(np.mean(file[f'{name}_{field}'][mask]**2,axis=0))
                    np.testing.assert_allclose(raw,s['dynamic'][field],rtol=1e-13)
    count=sum(r['common'] for r in history['sessions'].values())
    assert all(r['common']==r['queries'] for r in history['sessions'].values())
    assert count==20351
    full,fail=0,0
    for key,r in force['cases'].items():
        full+=len(r['scores'])
        fail+=len(r['failures'])
        base=None
        for name,score in r['scores'].items():
            with np.load(root/'final_force'/f'{key}_{name}.npz') as file:
                t=file['t']
                if base is None:
                    base=t,file['base_rate']
                else:
                    np.testing.assert_array_equal(t,base[0])
                    np.testing.assert_array_equal(file['base_rate'],base[1])
                mask=(t>=5)&(t<=19)
                angle=np.sqrt(np.mean(np.sum(file['error'][mask]**2,axis=1)))
                np.testing.assert_allclose(angle,score['true_active_so3_rmse_deg'],rtol=1e-13)
    assert (full,fail)==(24,6)
    return dict(hardware_write_count=0,same_input_truth_cases=common,raw_verified_historical_queries=count,
                closed_loop_completed=full,closed_loop_bounded_stops=fail),first,final,force


def main(root):
    rows,first,final,force=check(root)
    write_json(root/'verification.json',rows)
    with (root/'key_metrics.csv').open('w',newline='') as f:
        w=csv.writer(f)
        w.writerow(('study','split','case','method','position_mm','attitude_deg','velocity_mm_s',
                    'recovery_s','measure'))
        for label,r in [('stage_one',first),('final',final)]:
            for split, group in r['aggregate'].items():
                for name,rec in group.items():
                    s=rec['dynamic']
                    w.writerow([label,split,None,name,s['position']['median'],s['rotation']['median'],
                                s['velocity']['median'],None,'estimator disturbance RMSE median'])
        for key,c in force['cases'].items():
            for name,s in c['scores'].items():
                w.writerow(['force','closed',key,name,np.linalg.norm(s['true_relative_active_rmse_mm']),
                    s['true_active_so3_rmse_deg'],np.linalg.norm(s['true_relative_velocity_rmse_mm_s']),
                    s['true_recovery_s'],'plant disturbance RMSE'])
    print(rows)


if __name__=='__main__':
    cli=ArgumentParser(description=__doc__)
    cli.add_argument('results',type=Path)
    main(cli.parse_args().results)
