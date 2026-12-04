"""Independent truth generation, paired estimator scores, and Force simulation."""
from argparse import ArgumentParser
from concurrent.futures import ProcessPoolExecutor, as_completed
import csv
from dataclasses import asdict, dataclass, replace
import json
from pathlib import Path
from unittest.mock import patch

import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial.transform import Rotation

from benchmark import write_json
import closed_loop as force
import evaluate_velocity as evaluation
from evaluate_velocity import MotionCase
from force_velocity import run_case
from refined import ABLATIONS, BASELINES, DEVELOP_OPTIONS, INERTIAL_OPTIONS, LATTICE, QUALIFIED, Option, model_for
import scenarios
from scenarios import EPOCH, START, STEP, STOP, Case
from v5_replay import SharedGeometry, feed_imu, observe_joint


@dataclass(frozen=True)
class Scenario(MotionCase):
    quantized: bool = True


def truth(time, case, latent):
    """Independent relative rotation and translation prescribed before IK."""
    elapsed = np.maximum(np.atleast_1d(time) - START, 0.)
    phase = np.clip(elapsed / (STOP - START), 0., 1.)
    w = case.amplitude * np.sin(np.pi * phase)[:, None] ** 2
    a = 2 * np.pi * elapsed[:, None] * latent['freq'] + latent['phase']
    b = 2 * np.pi * elapsed[:, None] * latent['freq'][::-1] * [.57, 1.32, 1.08] - latent['phase']
    base_signal = np.sin(a) * w * latent['sign']
    if case.kind == 'sweeps':
        b = .55 * b + 2 * np.pi * elapsed[:, None] ** 2 * [.034, .051, .078]
    elif case.kind == 'returns':
        ramp = np.tanh(3.8 * np.sin(2 * np.pi * elapsed * .68))
        b += 1.25 * ramp[:, None] * [1., -1., .4]
    elif case.kind == 'axis_packets':
        masks = np.column_stack([np.sin(np.pi * np.clip(3 * phase - j, 0., 1.)) ** 2
                                 for j in range(3)])
        w = w * masks
    base = Rotation.from_rotvec(np.deg2rad(base_signal * [4., 3.4, 7.]))
    tilt = latent['initial_deg'] + w * np.sin(b) * [2.6, 2.0, 3.7]
    rel = Rotation.from_rotvec(np.deg2rad(tilt))
    shift = np.sin(.72 * a[:, [1, 2, 0]] + .36 * b) * w * [.0025, .0018, .0025]
    return base, base * rel, latent['xy'] + [0., 0., .13261226796206452] + shift


def acquisition(case, cal):
    latent = scenarios.parameters(case)
    rng = np.random.default_rng(case.seed + 443)
    latent['bias_a'] += case.accel_bias * rng.normal(size=(2, 3))
    physical_cal = dict(cal)
    for side in ('B', 'P'):
        name = f'l_{side}_m'
        physical_cal[name] = np.asarray(cal[name]) + case.lever_mm * .001 * rng.normal(size=3)
    duration = 24.5
    with patch.object(scenarios, 'END', duration):
        imu = scenarios.sensor_packets(case, latent, physical_cal)
    time = np.arange(.02, duration, .02)
    fractions = np.linspace(1., 1 / 6, 6)
    age = case.scan_ms * .001 * fractions + rng.uniform(0, case.jitter_ms * .001, (len(time), 6))
    receipt = time[:, None] - age
    sampled = receipt - case.timestamp_ms * .001 * fractions
    plant = scenarios.actual_kinematics(latent)
    q = np.empty_like(sampled)
    for axis, axis_time in enumerate(sampled.T):
        base, platform, position = truth(axis_time, case, latent)
        pivot = position + (base.inv() * platform).apply(plant.platform_anchors_body[axis])
        offset = pivot[:, :2] - plant.base_anchors[axis, :2]
        q[:, axis] = pivot[:, 2] - np.sqrt(plant.strut_length ** 2 - np.sum(offset ** 2, axis=1))
    q = 1000 + (q - .05) / STEP + latent['zero']
    if case.play:
        for k in range(1, len(q)):
            q[k] = np.clip(q[k - 1], q[k] - case.play, q[k] + case.play)
    if case.quantized:
        q = np.round(q)
    joints = [dict(now_ns=EPOCH+round(t*1e9), uart_cycle_sequence=k, actual_positions_steps=x,
                   fault_codes=[0]*6, per_axis_rx_done_monotonic_ns=EPOCH+np.rint(rx*1e9).astype(np.int64))
              for k, (t, rx, x) in enumerate(zip(time, receipt, q))]
    t = np.arange(.141, duration, .02)
    qb0 = next(r['orientation_xyzw'] for r in imu if r['sensor'] == 'base')
    return imu, joints, t, EPOCH+np.rint(t*1e9).astype(np.int64), qb0, latent, plant


def observers(choices, cal, geo):
    models = {name: model_for(name, cal, geo, option) for name, option in choices.items()}
    geometry = {}
    for name, model in models.items():
        option = choices[name] or Option()
        key = name if name in ('A', 'B_linear') else (option.blend, option.timing, option.lattice, option.qualified_gain)
        if key not in geometry:
            geometry[key] = SharedGeometry(model.geometry)
        model.geometry = geometry[key]
    return models


def replay(imu, joints, queries, qb0, cal, geo, choices, quiet, diagnose=False):
    # Match the live Shadow's frozen calibration. Force separately applies its
    # same startup quiet-bias procedure to all estimated attitude branches.
    models = observers(choices, cal, geo)
    events = sorted([(r['receipt_ns'], 0, r) for r in imu] +
                    [(r['now_ns'], 1, r) for r in joints], key=lambda x: x[:2])
    traces = {name: [] for name in models}
    first = {}
    cursor = 0
    for now in queries:
        while cursor < len(events) and events[cursor][0] <= now:
            _, channel, row = events[cursor]
            cursor += 1
            for name, model in models.items():
                if channel == 0:
                    feed_imu(model, row)
                else:
                    observe_joint(model, row)
                    if name not in first and model.rotation is not None:
                        first[name] = (model.state_ns, model.p.copy(), model.v.copy(), model.rotation.copy())
        for name, model in models.items():
            state = model.estimate(int(now), qb0)
            if diagnose and state['valid']:
                b, p = (model.gyros[s][1] for s in ('B', 'P'))
                state.update(fk_time=model.anchor['stamp'], fk_v=model.anchor['v'],
                             fk_omega=model.anchor['omega'], gyro_omega=np.asarray(state['r_bp'])@p-b,
                             fk_qd=model.anchor['qd'], state_std=np.sqrt(np.diag(model.P))[:9],
                             velocity_anchor_std=np.sqrt(np.diag(model.anchor['covariance']))[6:9])
            traces[name].append(state)
    assert len(first) == len(models)
    initial = next(iter(first.values()))
    for stamp, pos, vel, attitude in first.values():
        assert stamp == initial[0]
        for actual, expected in zip((pos, vel, attitude), initial[1:]):
            np.testing.assert_allclose(actual, expected, atol=1e-10, rtol=1e-10)
    return traces


def simulate(case, choices, trace):
    with (patch.object(scenarios, 'trajectory', truth),
          patch.object(evaluation, 'trajectory', truth),
          patch.object(evaluation, 'acquisition', acquisition),
          patch.object(evaluation, 'replay', replay)):
        return evaluation.evaluate(case, choices, keep_trace=trace)


DEV = {
    'normal': Scenario(34103, 'independent', scan_ms=12.),
    'near_resolution': Scenario(34109, 'axis_packets', .21, 1.7, play=.9, scan_ms=14.),
    'direction_change': Scenario(34117, 'returns', 1.25, 1.4, play=1.5, scan_ms=12., timestamp_ms=3.),
    'combined': Scenario(34137, 'sweeps', .90, 1.6, zero=1.4, geometry=.8, play=1.8,
                         mount_deg=.6, gyro_deg_s=.15, skew_ms=6., accel_bias=.06,
                         lever_mm=3., scan_ms=14., timestamp_ms=3., jitter_ms=1.4),
}
NOMINAL = Scenario(34231, 'independent', 1.08, 1.25, scan_ms=13.7)
HOLDOUT = {
    'quantized_nominal': NOMINAL,
    'continuous_encoder': replace(NOMINAL, quantized=False),
    'backlash': replace(NOMINAL, play=2.2),
    'zero': replace(NOMINAL, zero=2.1),
    'geometry': replace(NOMINAL, geometry=1.7),
    'imu_bias': replace(NOMINAL, gyro_deg_s=.35, accel_bias=.11),
    'imu_mount_lever': replace(NOMINAL, mount_deg=1.1, lever_mm=6.),
    'clock_and_scan': Scenario(34261, 'sweeps', .92, 1.9, skew_ms=12.,
                               scan_ms=15.2, timestamp_ms=4.5, jitter_ms=1.3),
    'low_speed': Scenario(34267, 'axis_packets', .18, 2.15, play=1.2, scan_ms=14.),
    'reversal_combo': Scenario(34283, 'returns', 1.24, 2., zero=2.2, geometry=.95, play=2.1,
                               mount_deg=.7, gyro_deg_s=.25, skew_ms=10., accel_bias=.07,
                               lever_mm=4.5, scan_ms=14.2, timestamp_ms=4., jitter_ms=1.),
    'independent_sweep': Scenario(34291, 'sweeps', 1.3, 1.5, scan_ms=12.4),
}


def random_case(seed):
    r = np.random.default_rng(seed)
    return Scenario(seed, r.choice(['independent', 'sweeps', 'returns', 'axis_packets']),
                    amplitude=r.uniform(.24, 1.45), posture=r.uniform(.85, 2.3), zero=r.uniform(0, 2.4),
                    geometry=r.uniform(0, 1.55), play=r.uniform(0, 2.6), mount_deg=r.uniform(0, 1.1),
                    gyro_deg_s=r.uniform(0, .33), skew_ms=r.uniform(-12, 13), noise=r.uniform(.65, 1.4),
                    accel_bias=r.uniform(0, .11), lever_mm=r.uniform(0, 7),
                    scan_ms=r.uniform(8., 15.), timestamp_ms=r.uniform(0., 5.), jitter_ms=r.uniform(.1, 1.45))


FIELDS = ('rotation', 'position', 'velocity')
PHASES = ('dynamic', 'low_speed', 'reversal', 'accelerating', 'cruise', 'quiet')


def aggregate(cases):
    names = next(iter(cases.values()))['scores']
    output = {}
    for phase in PHASES:
        eligible = [x for x in cases.values() if x['counts'][phase] >= 5]
        output[phase] = {name: {f: float(np.mean([np.linalg.norm(x['scores'][name][phase][f])
                                               for x in eligible])) for f in FIELDS}
                         for name in names} if eligible else {}
    return output


def paired_intervals(cases, candidate):
    data = {}
    for baseline in BASELINES:
        data[baseline] = {}
        for field in FIELDS:
            values = np.asarray([np.linalg.norm(r['scores'][candidate]['dynamic'][field]) -
                                 np.linalg.norm(r['scores'][baseline]['dynamic'][field]) for r in cases.values()])
            draws = np.random.default_rng(437).choice(values, (5000, len(values)), replace=True).mean(axis=1)
            data[baseline][field] = dict(mean_delta=float(values.mean()), ci95=np.quantile(draws, [.025, .975]),
                                         improved=int((values < 0).sum()), total=len(values))
    return data


def simulate_batch(out, workers, cases, choices, trace=False):
    results = {}
    with ProcessPoolExecutor(max_workers=workers) as pool:
        jobs = {pool.submit(simulate, case, choices, trace): key for key, case in cases.items()}
        for job in as_completed(jobs):
            key = jobs[job]
            row, series = job.result()
            results[key] = row
            if trace:
                np.savez_compressed(out/f'{key}_errors.npz', **series)
            print(key, flush=True)
    return {key: results[key] for key in cases}


def develop(out, workers, options):
    choices = dict.fromkeys(BASELINES) | options
    cases = simulate_batch(out, workers, DEV, choices)
    summary = aggregate(cases)['dynamic']
    scores = {name: float(np.mean([summary[name][f]/summary['E'][f] for f in FIELDS]))
              for name in options}
    name = min(scores, key=scores.get)
    write_json(out/'selection.json', dict(selected=name, option=asdict(choices[name]), loss_vs_E=scores,
                                         dynamic_rmse=summary, cases=cases, hardware_write_count=0))


def plot_open(out, cases, filename):
    fig, axes = plt.subplots(3, 1, figsize=(13, 9), sharex=True, layout='constrained')
    for ax, field, unit in zip(axes, FIELDS, ('deg', 'mm', 'mm/s')):
        for name in next(iter(cases.values()))['scores']:
            ax.plot(list(cases), [np.linalg.norm(r['scores'][name]['dynamic'][field]) for r in cases.values()],
                    'o-', label=name)
        ax.set_ylabel(f'{field} RMSE ({unit})')
        ax.grid(alpha=.22)
    axes[0].legend(ncols=4, fontsize=8)
    axes[-1].tick_params(axis='x', rotation=25)
    fig.savefig(out/filename, dpi=155)
    plt.close(fig)


def validate(out, workers, selected, count, candidate='F'):
    choices = dict.fromkeys(BASELINES) | {candidate: selected}
    offset = {'F': 0, 'L': 1000, 'M': 2000}[candidate]
    cases = {key: replace(case, seed=case.seed+offset) for key, case in HOLDOUT.items()}
    first = 34301 + offset
    fixed = simulate_batch(out, workers, cases, choices, trace=True)
    mc = simulate_batch(out, workers, {str(s): random_case(s) for s in range(first, first + count)}, choices)
    write_json(out/'truth.json', dict(fixed=fixed, monte_carlo=mc, fixed_mean=aggregate(fixed),
                                     mc_mean=aggregate(mc), mc_paired_bootstrap=paired_intervals(mc, candidate),
                                     hardware_write_count=0))
    with (out/'truth.csv').open('w', newline='') as stream:
        w = csv.writer(stream)
        w.writerow(('split', 'case', 'branch', 'paired', 'requested', 'regime', 'rotation_deg', 'position_mm', 'velocity_mm_s'))
        for split, cases in (('fixed', fixed), ('mc', mc)):
            for case, row in cases.items():
                for name, branch in row['scores'].items():
                    for phase in row['counts']:
                        if branch[phase]:
                            w.writerow([split, case, name, row['paired'], row['requested'], phase,
                                        *[np.linalg.norm(branch[phase][f]) for f in FIELDS]])
    plot_open(out, fixed, 'truth_fixed.png')


def ablate(out, workers):
    choices = dict.fromkeys((*BASELINES, *ABLATIONS)) | DEVELOP_OPTIONS
    keys = ('quantized_nominal', 'reversal_combo', 'clock_and_scan', 'low_speed', 'imu_bias')
    cases = simulate_batch(out, workers, {k: HOLDOUT[k] for k in keys}, choices)
    write_json(out/'ablation.json', dict(cases=cases, mean=aggregate(cases), hardware_write_count=0))
    plot_open(out, cases, 'ablation.png')


FORCE_CASES = {
    'nominal': (Case(34421, 'coupled', .60, 1.35, play=.6), force.Model()),
    'reversal': (Case(34429, 'reverse', .86, 1.65, zero=.8, geometry=.8, play=1.5,
                      gyro_deg_s=.15, skew_ms=9.),
                 force.Model(reflected_kg_per_slider=28., damping_n_s_m=1300., force_tau_s=.022)),
    'sweep': (Case(34439, 'chirp', .86, 1.22, zero=.6, geometry=.8, play=1.25,
                   mount_deg=.55, gyro_deg_s=.16, skew_ms=11.),
              force.Model(reflected_kg_per_slider=30., damping_n_s_m=1380., force_tau_s=.025)),
    'heading_and_load': (Case(34457, 'single', .94, 1.10, zero=1.2, geometry=.72, play=1.34,
                              mount_deg=.6, gyro_deg_s=.22, heading_deg=-.69, skew_ms=9.),
                         force.Model(reflected_kg_per_slider=26., damping_n_s_m=1400., force_tau_s=.027,
                                     load_scale=1.5)),
}


def force_case(out, key, case, plant, selected, candidate, reuse):
    choices = {candidate: selected}
    previous = None
    if reuse is None:
        choices = dict.fromkeys(('native', *BASELINES)) | choices
    else:
        previous = json.loads((reuse/'force.json').read_text())['cases'][key]
        # Compare the same JSON representation (plant inertia is a tuple).
        expected = json.loads(json.dumps({'case': asdict(case), 'model': asdict(plant)}))
        if any(previous[k] != expected[k] for k in expected):
            raise ValueError(f'Cached Force configuration differs for {key}')
    with patch('force_velocity.estimator_for', model_for):
        result = run_case(out, key, case, plant, choices, None)
    if reuse is None:
        return result
    names = ('native', *BASELINES)
    result['scores'] = {name: previous['scores'][name] for name in names if name in previous['scores']} | result['scores']
    result['failures'] = {name: previous['failures'][name] for name in names if name in previous['failures']} | result['failures']
    trajectories = {}
    for name in result['scores']:
        directory = out if name == candidate else reuse
        with np.load(directory/f'{key}_{name}.npz') as raw:
            trajectories[name] = {field: raw[field] for field in ('t','base_rate','platform_rate')}
    if trajectories:
        ref = next(iter(trajectories.values()))
        for trajectory in trajectories.values():
            for field in ('t', 'base_rate'):
                np.testing.assert_array_equal(trajectory[field], ref[field])
    result.update(frequency=force.frf(trajectories) if trajectories else None,
                  paired_exact_common_time_and_base=bool(trajectories),
                  first_update_identical=None, reuses_matched_baselines=True)
    return result


def closed_loop(out, workers, selected, candidate='F', reuse=None):
    config = json.loads((scenarios.CAPTURE/'motion_parent_configuration.json').read_text())
    if reuse is not None:
        previous = json.loads((reuse/'force.json').read_text())
        if previous['pid'] != config['effective_pid'] or previous['output_policy'] != config['output_policy']:
            raise ValueError('Cached Force controller parameters differ')
    with ProcessPoolExecutor(max_workers=workers) as pool:
        jobs = {key: pool.submit(force_case, out, key, case, plant, selected, candidate, reuse)
                for key, (case, plant) in FORCE_CASES.items()}
        rows = {key: job.result() for key, job in jobs.items()}
    fields = ('true_active_so3_rmse_deg', 'true_relative_active_rmse_mm',
              'true_relative_velocity_rmse_mm_s', 'true_recovery_s')
    names = ('native', *BASELINES, candidate)
    write_json(out/'force.json', dict(cases=rows, pid=config['effective_pid'],
                                     output_policy=config['output_policy'], hardware_write_count=0))
    with (out/'force.csv').open('w', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(('case', 'branch', *fields, 'h1_roll', 'h1_pitch', 'h1_yaw', 'failure'))
        for key, row in rows.items():
            for name in names:
                score = row['scores'].get(name, {})
                values = [np.linalg.norm(score[f]) if score.get(f) is not None else None for f in fields]
                frequencies = (row['frequency'] or {}).get(name, {}).get('standardized_h1', [None]*3)
                writer.writerow([key, name, *values, *frequencies, row['failures'].get(name, '')])
    fig, axes = plt.subplots(2, 2, figsize=(12, 7), layout='constrained')
    for ax, field, title in zip(axes.flat, fields, ('SO(3) RMSE (deg)', 'Translation RMSE (mm)',
                                                   'Velocity RMSE (mm/s)', 'Recovery (s)')):
        for name in names:
            values = [r['scores'].get(name, {}).get(field) for r in rows.values()]
            ax.plot(list(rows), [np.linalg.norm(x) if x is not None else np.nan for x in values], 'o-', label=name)
        ax.set_title(title)
        ax.tick_params(axis='x', rotation=15)
        ax.grid(alpha=.22)
    axes[0, 0].legend(ncols=5)
    fig.savefig(out/'force_comparison.png', dpi=155)
    plt.close(fig)
    fig, axes = plt.subplots(2, 2, figsize=(12, 7), layout='constrained', sharex=True)
    for ax, (label, row) in zip(axes.flat, rows.items()):
        for name, curve in (row['frequency'] or {}).items():
            y = [float('nan') if v[2] is None else v[2] for v in curve['h1_gain']]
            ax.plot(force.v1.FREQUENCIES, y, label=name)
        ax.set(title=label, xlabel='Hz', ylabel='Yaw H1 gain', xlim=(.3, 5.3))
        ax.grid(alpha=.22)
    axes[0, 0].legend(ncols=5, fontsize=8)
    fig.savefig(out/'force_yaw_h1.png', dpi=155)
    plt.close(fig)


if __name__ == '__main__':
    cli = ArgumentParser(description=__doc__)
    cli.add_argument('mode', choices=('develop', 'develop-inertial', 'truth', 'ablation', 'force'))
    cli.add_argument('--out', required=True, type=Path)
    cli.add_argument('--workers', type=int, default=6)
    cli.add_argument('--selection', type=Path)
    variant = cli.add_mutually_exclusive_group()
    variant.add_argument('--lattice', action='store_true')
    variant.add_argument('--qualified', action='store_true')
    cli.add_argument('--reuse', type=Path, help='Reuse identically configured Force baselines only')
    cli.add_argument('--mc', type=int, default=16)
    args = cli.parse_args()
    if args.workers < 1 or args.mc < 1:
        cli.error('workers and MC count must be positive')
    if args.mode in ('truth', 'force') and args.selection is None and not (args.lattice or args.qualified):
        cli.error('--selection, --lattice or --qualified is required for truth and force')
    if args.reuse and args.mode != 'force':
        cli.error('--reuse applies to Force baseline trajectories')
    args.out.mkdir(parents=True, exist_ok=False)
    if args.mode in ('develop', 'develop-inertial'):
        develop(args.out, args.workers, DEVELOP_OPTIONS if args.mode == 'develop' else INERTIAL_OPTIONS)
    elif args.mode == 'ablation':
        ablate(args.out, args.workers)
    else:
        if args.lattice:
            candidate, opt = 'L', LATTICE
        elif args.qualified:
            candidate, opt = 'M', QUALIFIED
        else:
            candidate, opt = 'F', Option(**json.loads(args.selection.read_text())['option'])
        if args.mode == 'truth':
            validate(args.out, args.workers, opt, args.mc, candidate)
        else:
            closed_loop(args.out, args.workers, opt, candidate, args.reuse)
