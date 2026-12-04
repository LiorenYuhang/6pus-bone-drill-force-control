"""Causal reproduction, update diagnostics, and ablation of the static recording."""
from argparse import ArgumentParser
from collections import Counter
from pathlib import Path
import json

import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial.transform import Rotation
from scipy.stats import chi2

from benchmark import write_json
from experiments import observers
from filter51 import I, ROT, jl, residual
from pus6_abe_shadow.core import Shadow
from pus6_abe_shadow.record import rows
from refined import ABLATIONS, BASELINES, DEVELOP_OPTIONS, LATTICE, QUALIFIED


def pcts(values):
    return np.percentile(values, [50, 95, 99], axis=0) if len(values) else None


def norm(values):
    return np.linalg.norm(values, axis=-1)


def nis(model, name, prior, update):
    """Reconstruct the actual 6-D innovation matrix of the three baselines."""
    P, previous = prior
    anchor = model.anchor
    d = update['innovation']
    e, T = residual(previous, anchor['R'])
    H = np.eye(len(P))[[0, 1, 2, 6, 7, 8]]
    H[3:, ROT] = T
    L = np.eye(6)
    L[3:, 3:] = np.linalg.solve(jl(e), I)
    J, _ = model.geometry.baseline.compute_constraint_jacobian(anchor['q'], model.geometry.guess)
    H[:, 12:] = L @ np.linalg.solve(J, np.eye(6))
    floor = np.r_[np.full(3, .00017), np.deg2rad([.12, .12, .60])] ** 2
    V = anchor['covariance'][:6, :6].copy()
    if name == 'A':
        motion = np.r_[anchor['v'], anchor['omega']] * (anchor['scan_span_ms'] * .001)
        floor += motion**2
    V += np.diag(floor)
    V *= update.get('noise_scale', 1.) ** 2
    S = H@P@H.T + L@V@L.T
    return np.linalg.solve(np.linalg.cholesky(S), d)


def gate(axis, time):
    samples = list(axis.samples)[-4:]
    if len(samples) < 4:
        return False, False
    stamp, value = np.asarray(samples).T
    limit = 2 * axis.floor * np.sqrt(12)
    spread = np.ptp(value)
    accepted = time-stamp[-1] <= .025 and np.max(np.diff(stamp)) <= .045 and spread > limit
    return accepted, bool(abs(spread - limit) < 1.e-12)


class Audit(Shadow):
    def __init__(self, cal, geo, choices):
        super().__init__(cal, geo)
        self.models = observers(choices, cal, geo)
        self.updates = {name: [] for name in BASELINES}
        self.gates = []
        self.lattice = []
        self.joint_reasons = Counter()
        self.reinitialized = Counter()

    def joint(self, row):
        now = row['now_ns']
        prior = {}
        for name in BASELINES:
            model = self.models[name]
            model._propagate(now)
            if model.rotation is not None:
                prior[name] = model.P.copy(), model.rotation.copy()
        super().joint(row)
        for name in BASELINES:
            model = self.models[name]
            info = model.anchor_info or {}
            if model.rotation is None:
                self.joint_reasons[name, model.reason] += 1
            elif info.get('innovation') is None:
                self.reinitialized[name] += 1
            elif name in prior:
                d = info['innovation']
                anchor = model.anchor
                self.updates[name].append(dict(cycle=row['uart_cycle_sequence'], stamp=now,
                    d=d, whitened=nis(model, name, prior[name], info),
                    step=info['jump'], scale=info.get('noise_scale', 1.),
                    gamma=model.inputs(now)[2], qd=anchor['qd'],
                    angular_mismatch=anchor['omega']-(prior[name][1]@model.gyros['P'][1]-model.gyros['B'][1])))
        b = self.models['B']
        if b.rotation is not None:
            self.gates.append((row['uart_cycle_sequence'], [gate(axis, b.anchor['t']) for axis in b.geometry.axes]))
        fixed = self.models.get('L') or self.models.get('M')
        if fixed is not None and fixed.rotation is not None:
            self.lattice.append((row['uart_cycle_sequence'], fixed.inputs(now)[2],
                                 np.max(abs(fixed.anchor['qd'])) / fixed.geometry.a['meters_per_step']))


def summarize_update(series):
    def field(key):
        return np.asarray([s[key] for s in series])
    d = field('d') * np.r_[[1000.]*3, [180/np.pi]*3]
    z = field('whitened')
    chi = np.sum(z*z, axis=1)
    roll = d-d.mean(0)
    autocorr = np.sum(roll[1:] * roll[:-1], axis=0) / np.maximum(1e-30, np.sum(roll**2, axis=0))
    return dict(updates=len(chi), innovation_p_mm_theta_deg_mean=d.mean(0),
                innovation_p_mm_theta_deg_rms=np.sqrt(np.mean(d*d, axis=0)),
                lag1_residual_correlation=autocorr, nis_percentiles=pcts(chi), nis_max=float(chi.max()),
                nis_gt_chi2_95=int((chi > chi2.ppf(.95, 6)).sum()),
                nis_gt_chi2_99=int((chi > chi2.ppf(.99, 6)).sum()),
                angles_jump_deg=pcts(np.rad2deg(norm(field('step')))),
                angular_mismatch_deg_s=pcts(np.rad2deg(norm(field('angular_mismatch')))),
                softened_updates=int((field('scale') > 1.).sum()),
                raised_gain_updates=int((field('gamma') > .35+1.e-12).sum()),
                zero_accel_updates=int((field('gamma') == 0.).sum()),
                max_abs_encoder_speed_steps_s=float(np.max(abs(field('qd')))/25e-6))


def run(source, out, lattice_only=False, qualified_only=False):
    meta = json.loads((source/'metadata.json').read_text())
    choices = (dict.fromkeys(BASELINES) | {'L': LATTICE} if lattice_only else
               dict.fromkeys((*BASELINES, *ABLATIONS)) | DEVELOP_OPTIONS)
    if qualified_only:
        choices = dict.fromkeys(BASELINES) | {'M': QUALIFIED}
    engine = Audit(meta['calibration'], meta['geometry'], choices)
    stream = iter(rows(source/'events.jsonl'))
    incoming = next(stream, None)
    queries, paired = [], []
    data = {key: [] for key in choices}
    age, mismatch = [], []
    invalid = Counter()
    reproduced = dict(validity_differences=0, max_abs_pose_vel_component_difference=0.)
    for archived in rows(source/'states.jsonl'):
        t = archived['query_ns']
        while incoming is not None:
            channel, row = incoming['kind'], incoming['data']
            if row.get('now_ns', row.get('receipt_ns')) > t:
                break
            engine.event(channel, row)
            incoming = next(stream, None)
        branches = engine.snapshot(t)['branches']
        for key in BASELINES:
            a, b = archived['branches'][key], branches[key]
            reproduced['validity_differences'] += a['valid'] != b['valid']
            if a['valid'] and b['valid']:
                for field in ('r_bp', 'p_bp_m', 'v_bp_m_s', 'state_std'):
                    delta = float(np.max(abs(np.asarray(a[field])-b[field])))
                    reproduced['max_abs_pose_vel_component_difference'] = max(
                        reproduced['max_abs_pose_vel_component_difference'], delta)
        queries.append(t)
        if archived['common_valid']:
            gyro = archived['branches']['A']['gyro_source_ns']
            mismatch.append((gyro['P'] - gyro['B']) * 1.e-6)
            age.append([(t - gyro['B'])*1.e-6, (t - gyro['P'])*1.e-6])
        else:
            invalid.update(x['reason'] for x in archived['branches'].values() if not x['valid'])
        if not all(b['valid'] for b in branches.values()):
            continue
        paired.append(t)
        for key, b in branches.items():
            data[key].append((b['r_bp'], b['p_bp_m'], b['v_bp_m_s']))
    t = (np.asarray(paired) - paired[0]) * 1.e-9
    use = t >= 5.
    head, tail = (t >= 5.) & (t < 10.), t >= t[-1] - 5.
    metrics = {}
    for key, sequence in data.items():
        r, p, v = [np.asarray(a) for a in zip(*sequence)]
        rot = Rotation.from_matrix(r)
        dr = (rot*rot[head].mean().inv()).as_rotvec(degrees=True)
        dx = (p-p[head].mean(0))*1000
        metrics[key] = dict(rotation_deg_p95=pcts(norm(dr[use]))[1],
                            position_mm_p95=pcts(norm(dx[use]))[1],
                            velocity_mm_s_rms=float(np.sqrt(np.mean(norm(v[use]*1000)**2))),
                            tail_head_rot_deg=float(norm(dr[tail].mean(0)-dr[head].mean(0))),
                            tail_head_pos_mm=float(norm(dx[tail].mean(0)-dx[head].mean(0))))
    pair = {}
    for lhs, rhs in (('L','E'), ('M','E'), ('B','E'), ('B','B_no_adapt'), ('B_no_adapt','E_fixed_gain'), ('E','E_fixed_gain'),
                     ('B','B_linear'), ('E','E_no_levers'), ('E','E_no_bias'), ('E','E_no_force'),
                     ('E','E_pose_plus_rate')):
        if lhs not in data or rhs not in data:
            continue
        (ar, ap, av), (br, bp, bv) = (list(map(np.asarray, zip(*data[k]))) for k in (lhs, rhs))
        dr = (Rotation.from_matrix(ar[use])*Rotation.from_matrix(br[use]).inv()).as_rotvec(degrees=True)
        pair[f'{lhs}__{rhs}'] = dict(rotation_deg_rms=float(np.sqrt(np.mean(norm(dr)**2))),
                                    position_mm_rms=float(np.sqrt(np.mean(norm((ap-bp)[use]*1000)**2))),
                                    velocity_mm_s_rms=float(np.sqrt(np.mean(norm((av-bv)[use]*1000)**2))))
    gates = np.asarray([x[1] for x in engine.gates])
    reported = dict(queries=len(queries), common_all=len(t), common_scored=int(use.sum()),
                    reproduced_live=reproduced, invalid_branch_reason=dict(invalid),
                    joint_rejections={f'{k[0]}:{k[1]}': n for k,n in engine.joint_reasons.items()},
                    initializations=dict(engine.reinitialized), update_stats={k:summarize_update(v)
                    for k,v in engine.updates.items()}, ablations=metrics, paired_effects=pair,
                    quadratic_axis_counts=gates[:, :, 0].sum(0),
                    quadratic_threshold_tie_counts=gates[:, :, 1].sum(0),
                    quadratic_evaluated_batches=len(gates),
                    gyro_age_B_P_ms=pcts(age), gyro_source_abs_skew_ms=pcts(abs(np.asarray(mismatch))),
                    hardware_write_count=0)
    if engine.lattice:
        cycles, gamma, max_rate = np.asarray(engine.lattice).T
        name = 'lattice' if lattice_only else 'qualified'
        reported[name] = dict(batches=len(cycles), raised_gain_cycles=cycles[gamma > .35+1.e-12].astype(int),
                                   max_encoder_speed_steps_s=float(max(max_rate)))
        reported['baseline_E_raised_gain_cycles'] = [r['cycle'] for r in engine.updates['E'] if r['gamma'] > .35+1.e-12]
    assert reproduced['validity_differences'] == 0 and reproduced['max_abs_pose_vel_component_difference'] < 1e-9
    write_json(out/'real_diagnostics.json', reported)
    np.savez_compressed(out/'updates.npz', **{
        f'{name}_{field}': np.asarray([x[field] for x in series])
        for name, series in engine.updates.items() for field in series[0]})
    fig, axes = plt.subplots(3, 1, figsize=(12, 8), sharex=True, layout='constrained')
    for name, series in engine.updates.items():
        seconds = (np.asarray([r['stamp'] for r in series])-queries[0])*1e-9
        inn = np.asarray([r['d'] for r in series])
        nis_value = np.sum(np.asarray([x['whitened'] for x in series])**2, axis=1)
        for ax, y in zip(axes, (norm(inn[:, :3])*1000, np.rad2deg(norm(inn[:, 3:])), nis_value)):
            ax.plot(seconds, y, label=name, alpha=.73, linewidth=.7)
    for ax, label in zip(axes, ('Position innovation (mm)', 'Rotation innovation (deg)', 'NIS')):
        ax.grid(alpha=.22)
        ax.set_ylabel(label)
    axes[2].axhline(chi2.ppf(.99, 6), color='gray', linestyle=':', label='Nominal 99%')
    axes[2].legend(ncols=4)
    axes[2].set_xlabel('Time (s)')
    fig.savefig(out/'real_innovations.png', dpi=155)
    plt.close(fig)


if __name__ == '__main__':
    cli = ArgumentParser(description=__doc__)
    cli.add_argument('source', type=Path)
    cli.add_argument('--out', required=True, type=Path)
    cli.add_argument('--lattice-only', action='store_true')
    cli.add_argument('--qualified-only', action='store_true')
    args = cli.parse_args()
    args.out.mkdir(parents=True, exist_ok=False)
    run(args.source, args.out, args.lattice_only, args.qualified_only)
