"""Same-input causal synthetic replay and independently seeded validation."""
from argparse import ArgumentParser
from concurrent.futures import ProcessPoolExecutor, as_completed
from dataclasses import asdict, dataclass, replace
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial.transform import Rotation

from candidate import CandidateSettings, ClosureFusion
from evaluate_formal_disturbance import clean
from evaluate_v5 import random_case
from experiment51 import estimator
from feedback import DualGyro, IMU_AGE_NS
from filter51 import DualGyro51, Settings51, propagate
from scenarios import Case, EPOCH, START, STOP, calibration, joint_samples, parameters, sensor_packets, trajectory
from v5_filter import Settings
from v5_replay import replay

METHODS = ('Raw FK', 'IMU only', 'V3', 'V4', 'V5', 'V5.1', 'Candidate')
QUIET = (EPOCH+2_000_000_000, EPOCH+4_000_000_000)


class RawFit:
    """Return the latest received raw encoder sample with a quantization floor."""

    def __init__(self, step):
        self.step = step
        self.last = None

    def push(self, t, value):
        self.last = t, value

    def at(self, t):
        stamp, value = self.last
        return value, 0., np.eye(2), self.step**2/12, stamp, 0.


class RawFK(DualGyro):
    def __init__(self, cal, geo):
        super().__init__(cal, geo)
        self.geometry.axes = [RawFit(geo['actuator']['meters_per_step']) for _ in range(6)]

    def set_quiet_gyro_bias(self, measured):
        for side, new in measured.items():
            old = self.bias[side]
            if side in self.gyros:
                stamp, rate = self.gyros[side]
                self.gyros[side] = stamp, rate + self.mount[side]@(old-new)
            self.bias[side] = new

    def estimate(self, now, base_reference_q):
        row = super().estimate(now, base_reference_q)
        if row['valid']:
            row.update(r_bp=self.anchor['R'], r_wp=row['r_wb']@self.anchor['R'],
                       p_bp_m=self.anchor['p'], v_bp_m_s=self.anchor['v'])
        return row


class IMUOnly(DualGyro51):
    """Bootstrap once from causal FK, then propagate with dual inertial data."""

    def __init__(self, cal, geo):
        super().__init__(cal, geo, Settings51(accel_weight=1., accel_bias=False, fixed_fk_steps=0.))
        self.started = False

    def joint(self, now, cycle, steps, rx, faults):
        if not self.started:
            super().joint(now, cycle, steps, rx, faults)
            self.started = self.rotation is not None
            if self.started:
                self.v = np.zeros(3)

    def _propagate(self, now):
        if self.rotation is None:
            return
        if not self._gyro_ready(now):
            self.invalidate('free_inertial_gap')
            return
        dt = (now-self.state_ns)*1e-9
        u, lever, gamma = self.inputs(now)
        self.p, self.v, self.rotation, _ = propagate(
            self.p, self.v, self.rotation, self.ba, u, lever, gamma, dt, False, jacobians=False)
        self.state_ns = now

    def estimate(self, now, base_reference_q):
        # DualGyro.estimate also checks encoder freshness. This comparator has
        # no encoder dependency after initialization.
        last_rx = self.last_rx
        self.last_rx = np.full(6, now, dtype=np.int64)
        try:
            return super().estimate(now, base_reference_q)
        finally:
            self.last_rx = last_rx


def observer(name, cal, geo, settings):
    if name == 'Raw FK':
        return RawFK(cal, geo)
    if name == 'IMU only':
        return IMUOnly(cal, geo)
    if isinstance(settings, CandidateSettings):
        return ClosureFusion(cal, geo, settings)
    return estimator(name, cal, geo, settings)


def paired_replay(imu, joints, query, qb0, cal, geo, bank, quiet):
    # The legacy replayer shares its FK computation only within an identical
    # geometry front end. Endpoint, zero-order and legacy groups stay separate.
    groups = {}
    for name, setting in bank.items():
        key = ('endpoint' if setting.endpoint else 'legacy') if isinstance(setting, CandidateSettings) else name
        if name in ('V3', 'V4', 'V5', 'V5.1'):
            key = 'legacy'
        groups.setdefault(key, {})[name] = observer(name, cal, geo, setting)
    output = {}
    for group in groups.values():
        output.update(replay(imu, joints, query, qb0, group, None if 'Raw FK' in group else quiet))
    return output


def bank_for(candidate):
    return {'Raw FK': None, 'IMU only': None, 'V3': Settings(), 'V4': Settings(),
            'V5': Settings(), 'V5.1': Settings51(), 'Candidate': candidate}


@dataclass(frozen=True)
class StudyCase(Case):
    accel_bias: float = 0.
    lever_mm: float = 0.


DEVELOP = {
    'accel_and_reversals': StudyCase(8221, 'reverse', 1.15, 1.0, play=1.4, accel_bias=.065),
    'fast': StudyCase(8223, 'chirp', 1.4, 1.8, skew_ms=7.),
    'static_systematics': StudyCase(8227, 'coupled', .85, 1.9, zero=2., geometry=1.),
}
HOLDOUT = {
    'nominal': StudyCase(9109, posture=1.5),
    'encoder_zero': StudyCase(9109, posture=1.5, zero=2.5),
    'geometry': StudyCase(9109, posture=1.5, geometry=1.5),
    'backlash': StudyCase(9109, posture=1.5, play=2.2),
    'baseline_zero_noise': StudyCase(9109, posture=1.5, noise=0.),
    'clock': StudyCase(9187, 'chirp', 1.25, 1.7, skew_ms=14.),
    'clock_control': StudyCase(9187, 'chirp', 1.25, 1.7),
    'gyro_bias': StudyCase(9109, posture=1.5, gyro_deg_s=.30),
    'accelerometer_bias': StudyCase(9109, posture=1.5, accel_bias=.08),
    'extrinsic_rotation': StudyCase(9109, posture=1.5, mount_deg=.9),
    'lever_arm': StudyCase(9109, posture=1.5, lever_mm=7.),
    'base_heading': StudyCase(9109, posture=1.5, heading_deg=.85),
    'combination': StudyCase(9257, 'reverse', 1.3, 2., 2., 1., 2., .8, .25, -.5, 10.,
                             accel_bias=.07, lever_mm=5.),
}


def make_data(case, cal):
    c = parameters(case)
    rng = np.random.default_rng(case.seed+52)
    c['bias_a'] += case.accel_bias*rng.normal(size=(2, 3))
    physical_cal = dict(cal)
    for side in ('B','P'):
        physical_cal['l_'+side+'_m'] = np.asarray(cal['l_'+side+'_m']) + case.lever_mm*.001*rng.normal(size=3)
    imu = sensor_packets(case, c, physical_cal)
    joint = joint_samples(case, c)
    time = np.arange(.141, 49.99, .02)
    query = EPOCH+np.rint(time*1e9).astype(np.int64)
    B, P, p = trajectory(time, case, c)
    qb0 = next(row['orientation_xyzw'] for row in imu if row['sensor']=='base')
    return imu, joint, time, query, qb0, B, P, p


def errors(trace, B, P, p, v, valid):
    picked = [r for r, keep in zip(trace, valid) if keep]
    rel = Rotation.from_matrix([r['r_bp'] for r in picked])
    world = Rotation.from_matrix([r['r_wp'] for r in picked])
    return dict(rotation=(rel*(B.inv()*P)[valid].inv()).as_rotvec(degrees=True),
                world_rotation=(world*P[valid].inv()).as_rotvec(degrees=True),
                position=1000*(np.array([r['p_bp_m'] for r in picked])-p[valid]),
                velocity=1000*(np.array([r['v_bp_m_s'] for r in picked])-v[valid]))


def axis_rms(values):
    return np.sqrt(np.mean(np.square(values), axis=0))


def evaluate(case, cal, geo, bank):
    imu, joints, t, query, qb0, B, P, p = make_data(case, cal)
    rows = paired_replay(imu, joints, query, qb0, cal, geo, bank, QUIET)
    valid = np.all([[r['valid'] for r in seq] for seq in rows.values()], axis=0)
    active = (t[valid]>=START)&(t[valid]<=STOP)
    tail = (t[valid]>=STOP+5)&(t[valid]<STOP+30)
    _, _, prior = trajectory(t-.0005, case, parameters(case))
    _, _, later = trajectory(t+.0005, case, parameters(case))
    output, series = {}, {}
    for name, seq in rows.items():
        err = errors(seq, B, P, p, (later-prior)/.001, valid)
        series[name] = err
        output[name] = dict(available=sum(r['valid'] for r in seq),
            full={k:axis_rms(e) for k,e in err.items()},
            dynamic={k:axis_rms(e[active]) for k,e in err.items()},
            tail_bias={k:np.mean(e[tail],axis=0) for k,e in err.items()})
    return dict(case=asdict(case), requested=len(t), paired=int(valid.sum()),
                paired_active=int(active.sum()), scores=output), (query[valid], series)


def loss(row):
    s = row['dynamic']
    return (np.linalg.norm(s['rotation'])/.3 + np.linalg.norm(s['position'])/.3 +
            .2*np.linalg.norm(s['velocity'])/10.)


def write_json(path, data):
    path.write_text(json.dumps(clean(data), indent=2, allow_nan=False)+'\n')


def existing_fixed(path, case):
    with np.load(path) as data:
        query = data['query_ns']
        t = (query-EPOCH)*1e-9
        expected = EPOCH+np.rint(np.arange(.141,49.99,.02)*1e9).astype(np.int64)
        if not np.array_equal(query,expected):
            return None
        active = (t>=START)&(t<=STOP)
        tail = (t>=STOP+5)&(t<STOP+30)
        fields = ('rotation','world_rotation','position','velocity')
        output = {}
        for name in METHODS:
            values = {key:data[f'{name}_{key}'] for key in fields}
            output[name] = dict(available=len(t),
                full={key:axis_rms(value) for key,value in values.items()},
                dynamic={key:axis_rms(value[active]) for key,value in values.items()},
                tail_bias={key:np.mean(value[tail],axis=0) for key,value in values.items()})
    return dict(case=asdict(case),requested=len(t),paired=len(t),paired_active=int(active.sum()),scores=output)


def run(out, n, workers):
    cal, geo = calibration()
    standard = CandidateSettings()
    variants = {
        'endpoint_pose': replace(standard, joint_velocity=False, adaptive=False),
        'endpoint_pose_velocity': replace(standard, adaptive=False),
        'endpoint_adaptive': standard,
        'legacy_pose_velocity': replace(standard, endpoint=False, adaptive=False),
    }
    selection_path = out/'selection.json'
    with ProcessPoolExecutor(max_workers=workers) as pool:
        if selection_path.exists():
            chosen = json.loads(selection_path.read_text())['name']
        else:
            jobs = {key:pool.submit(evaluate,case,cal,geo,variants) for key,case in DEVELOP.items()}
            dev = {key:job.result()[0] for key,job in jobs.items()}
            losses = {k:np.mean([loss(s['scores'][k]) for s in dev.values()]) for k in variants}
            chosen = min(losses, key=losses.get)
            write_json(selection_path, dict(name=chosen, settings=asdict(variants[chosen]), losses=losses, development=dev))
            print('Development:', chosen, losses, flush=True)
        bank = bank_for(variants[chosen])
        hold, mc, jobs = {}, {}, {}
        for key, case in HOLDOUT.items():
            path = out/f'{key}_paired_errors.npz'
            existing = existing_fixed(path,case) if path.exists() else None
            if existing:
                hold[key] = existing
            else:
                jobs[pool.submit(evaluate,case,cal,geo,bank)] = (key,path)
        for seed in range(10100, 10100+n):
            base = random_case(seed)
            rng = np.random.default_rng(seed+3)
            case = StudyCase(**asdict(base), accel_bias=rng.uniform(0,.10), lever_mm=rng.uniform(0,8))
            jobs[pool.submit(evaluate,case,cal,geo,bank)] = (str(seed),None)
        for job in as_completed(jobs):
            key,path = jobs[job]
            result, (query, series) = job.result()
            if path is not None:
                hold[key] = result
                np.savez_compressed(path, query_ns=query,
                    **{f'{name}_{k}':v for name,s in series.items() for k,v in s.items()})
            else:
                mc[key] = result
            print('Fixed:' if path else 'Monte Carlo:', key, flush=True)
    summarize(out, {key:hold[key] for key in HOLDOUT}, dict(sorted(mc.items())))


def summarize(out, hold, mc):
    summary = {}
    with (out/'comparison.csv').open('w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['split','case','method','paired','paired_active','available','relative_deg',
                         'world_deg','relative_mm','relative_mm_s'])
        for group, rows in [('fixed',hold), ('monte_carlo',mc)]:
            summary[group] = {}
            for name in METHODS:
                summary[group][name] = {}
                for field in ('rotation','world_rotation','position','velocity'):
                    a = np.array([np.linalg.norm(row['scores'][name]['dynamic'][field]) for row in rows.values()])
                    b = np.array([np.linalg.norm(row['scores']['Candidate']['dynamic'][field]) for row in rows.values()])
                    d = b-a
                    boot = np.random.default_rng(184).choice(d,(3000,len(d)),replace=True).mean(1)
                    summary[group][name][field] = dict(median=np.median(a), p90=np.percentile(a,90),
                        candidate_minus_mean=np.mean(d), candidate_wins=int((d<0).sum()),
                        paired_95=np.percentile(boot,[2.5,97.5]))
            for key, row in rows.items():
                for name in METHODS:
                    score = row['scores'][name]
                    writer.writerow([group,key,name,row['paired'],row['paired_active'],score['available'],
                                     *(np.linalg.norm(score['dynamic'][k]) for k in
                                       ('rotation','world_rotation','position','velocity'))])
    write_json(out/'open_loop.json', dict(hardware_write_count=0, fixed=hold, monte_carlo=mc, summary=summary))
    fig, ax = plt.subplots(2,1,figsize=(13,7),layout='constrained',sharex=True)
    for axis,field,unit in zip(ax,('rotation','position'),('deg','mm')):
        for name in METHODS:
            axis.plot(np.arange(len(hold)), [np.linalg.norm(r['scores'][name]['dynamic'][field])
                      for r in hold.values()], 'o-', ms=3, label=name)
        axis.set_yscale('log')
        axis.set_ylabel(f'Disturbance RMSE ({unit})')
        axis.grid(alpha=.25)
    ax[0].legend(ncols=7)
    ax[1].set_xticks(np.arange(len(hold)), list(hold), rotation=25, ha='right')
    fig.savefig(out/'comparison.png', dpi=160)
    plt.close(fig)


if __name__ == '__main__':
    cli = ArgumentParser(description=__doc__)
    cli.add_argument('--out', type=Path, required=True)
    cli.add_argument('--mc', type=int, default=16)
    cli.add_argument('--workers', type=int, default=4)
    cli.add_argument('--resume', action='store_true')
    args = cli.parse_args()
    if args.mc < 1:
        cli.error('--mc must be positive')
    args.out.mkdir(parents=True, exist_ok=args.resume)
    run(args.out, args.mc, args.workers)
