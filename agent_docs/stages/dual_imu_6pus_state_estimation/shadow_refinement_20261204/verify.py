"""Independently recalculate published comparisons and export the simulated truth."""
from argparse import ArgumentParser
from dataclasses import replace
import json
from pathlib import Path

import numpy as np

import closed_loop as force
from experiments import HOLDOUT, FIELDS, truth
from scenarios import EPOCH, parameters


def read(path):
    return json.loads(path.read_text())


def case_trace(directory, out, name, case, score):
    with np.load(directory/f'{name}_errors.npz') as trace:
        q = trace['query_ns']
        assert len(q) == score['requested'] == score['paired']
        assert np.all(np.diff(q) > 0)
        for phase, count in score['counts'].items():
            active = trace[f'phase_{phase}']
            assert int(active.sum()) == count
            if count:
                for branch, metrics in score['scores'].items():
                    for field in FIELDS:
                        value = trace[f'{branch}_{field}'][active]
                        np.testing.assert_allclose(np.sqrt(np.mean(value**2, axis=0)),
                                                   metrics[phase][field], atol=1e-12, rtol=1e-12)
        t = (q-EPOCH) * 1.e-9
        latent = parameters(case)
        base, platform, pos = truth(t, case, latent)
        h = .0005
        bl, pl, xl = truth(t-h, case, latent)
        br, pr, xr = truth(t+h, case, latent)
        np.savez_compressed(out/f'{name}_truth.npz', query_ns=q,
            r_wb=base.as_matrix(), r_wp=platform.as_matrix(), r_bp=(base.inv()*platform).as_matrix(),
            p_bp_m=pos, v_bp_m_s=(xr-xl)/(2*h),
            omega_bp_rad_s=((br.inv()*pr)*(bl.inv()*pl).inv()).as_rotvec()/(2*h))


def verify(open_output, closed_output, baseline, out, candidate):
    open_loop = read(open_output/'truth.json')
    for name, fixed in open_loop['fixed'].items():
        case = replace(HOLDOUT[name], **fixed['case'])
        case_trace(open_output, out, name, case, fixed)
    for case in open_loop['monte_carlo'].values():
        assert case['requested'] == case['paired']
    metrics = read(closed_output/'force.json')
    for label, case in metrics['cases'].items():
        assert not case['failures'] and case['paired_exact_common_time_and_base']
        previous = None
        for branch, result in case['scores'].items():
            root = closed_output if branch == candidate else baseline
            with np.load(root/f'{label}_{branch}.npz') as x:
                if previous is None:
                    previous = (x['t'], x['base_rate'])
                for key, series in zip(('t','base_rate'), previous):
                    np.testing.assert_array_equal(x[key], series)
                measured = force.metrics(x)
                np.testing.assert_allclose(measured['true_active_so3_rmse_deg'],
                                           result['true_active_so3_rmse_deg'], rtol=1e-13)
                assert measured['true_recovery_s'] == result['true_recovery_s']
    return dict(fixed_cases=len(open_loop['fixed']), monte_carlo_cases=len(open_loop['monte_carlo']),
                force_cases=len(metrics['cases']), hardware_write_count=0)


if __name__ == '__main__':
    cli = ArgumentParser(description=__doc__)
    cli.add_argument('results', type=Path)
    cli.add_argument('--out', required=True, type=Path)
    args = cli.parse_args()
    args.out.mkdir(parents=True, exist_ok=False)
    summary = {}
    for name, opened, closed in (('F','truth','force'), ('L','lattice_truth','lattice_force'),
                                  ('M','qualified_truth','qualified_force')):
        out = args.out/name
        out.mkdir()
        summary[name] = verify(args.results/opened, args.results/closed, args.results/'force', out, name)
    content = json.dumps(summary, indent=2)
    (args.out/'verification.json').write_text(content+'\n')
    print(content)
