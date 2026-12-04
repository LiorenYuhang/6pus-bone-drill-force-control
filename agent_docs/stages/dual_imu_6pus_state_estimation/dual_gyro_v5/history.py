"""Historical comparisons and local identifiability on the actual encoder paths."""
from argparse import ArgumentParser
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial.transform import Rotation

import evaluate_formal_disturbance as v1
import evaluate_formal_disturbance_v2 as v2
from evaluate_fk_anchor_ablation import native_recovery
from v5_filter import Settings
from v5_replay import make_estimator, replay, scores


def path_identifiability(rows, geometry, calibration):
    """Local nuisance sensitivity before including unknown platform trajectory."""
    observer = make_estimator('V3', calibration, geometry, Settings())
    model = observer.geometry.baseline
    actuator = geometry['actuator']
    scale = actuator['meters_per_step']
    home = np.asarray(actuator['operating_home_raw_steps'])
    stroke = np.asarray(actuator['operating_home_stroke_m'])
    design, angles, positions, conditions = [], [], [], []
    previous, guess = None, None
    direction = np.zeros(6)
    for row in rows[::20]:
        q = stroke+(np.asarray(row['actual_positions_steps'])-home)*scale
        f = model.kin.forward_kinematics_with_metrics(q, initial_guess=guess)
        if not f.converged:
            continue
        guess = f.pose
        J, Jn = model.compute_constraint_jacobian(q, guess)
        R, p = np.asarray(f.rotation_matrix), np.asarray(f.position_m)
        s = model.platform_anchors @ R.T
        slider = model.base_anchors.copy()
        slider[:, 2] = q
        el = p + s-slider
        g = el / el[:, 2, None]
        g_plate = g @ R
        D = np.column_stack((-model.strut_length/el[:, 2], -g[:, :2], g_plate[:, :2]))
        if previous is None:
            qdot = np.zeros(6)
        else:
            stamp, q0 = previous
            qdot = (q-q0)/((row['now_ns']-stamp)*1e-9)
            moved = abs(q-q0) > .5*scale
            direction[moved] = np.sign(qdot[moved])
        previous = row['now_ns'], q
        poses = np.linalg.solve(J,np.column_stack((np.eye(6)*scale, -D*.0002,
                                                     np.diag(direction)*scale, qdot*.005)))
        positions.append(poses[:3]/.0002)
        angles.append(poses[3:]/np.deg2rad(.2))
        conditions.append(np.linalg.cond(Jn))
        design.append(np.vstack((positions[-1], angles[-1])))
    def rank(matrices):
        stacked = np.vstack(matrices)
        sigma = np.linalg.svd(stacked,compute_uv=False)
        return dict(rows=len(stacked), columns=stacked.shape[1], normalized_singular_values=sigma/sigma[0],
                    effective_rank_1e_3=int((sigma >= .001*sigma[0]).sum()))
    return dict(pose_samples=len(design), pose_only=rank(design), rotation_only=rank(angles),
                single_pose=rank(design[:1]), condition_p50_p95=np.percentile(conditions,[50,95]),
                columns='6 encoder zeros, rod length, Base anchor common XY, Platform anchor common XY, 6 direction terms, encoder time',
                scale='1 step, 0.2 mm, 1 step, 5 ms; output scaling 0.2 mm / 0.2 deg',
                scope='Upper bound using exact independent pose observations; the historical data have no such observations.')


def encoder_events(folder):
    path = folder/'dual_gyro_joint_input.jsonl'
    if path.is_file():
        return list(v1.read_rows(path)), 'actual parent DualGyro.joint arrivals'
    rows = list(v1.read_rows(folder/'tracking.jsonl'))
    # Child completed-feedback publication provides a causal lower-level availability
    # time. No parent estimator invocation was captured in A.
    return [dict(now_ns=r['ns'], uart_cycle_sequence=r['uart_cycle_sequence'],
                 actual_positions_steps=r['actual_positions_steps'],
                 per_axis_rx_done_monotonic_ns=r['feedback_rx_ns'], fault_codes=r['fault_codes'])
            for r in rows if len(r['force_response_ids'])==6], 'A shadow replay using completed child rows'


def run(root, settings, out):
    prior = v1.read_json(root/'manual_disturbance_v2/metrics.json')
    prior_by_dir = {Path(v['directory']).name:v for v in prior['trials'].values()}
    source_meta = v1.read_json(root/'B_retry_20261203T134353Z'/'ab_meta.json')
    metrics = {}
    fig, axs = plt.subplots(3,2,figsize=(12,9),layout='constrained',sharey=True)
    for ax, folder in zip(axs.flat, sorted(p for p in root.iterdir() if (p/'raw_imu.jsonl').is_file())):
        context = v2.read_trial({'directory':str(folder.resolve())})
        t0 = context['epoch']
        meta = v1.read_json(folder/'ab_meta.json')
        rows = list(context['active'].values())
        q = np.asarray([r['target_request']['ns'] for r in rows],dtype=np.int64)
        t = (q-t0)*1e-9
        geom = meta.get('dual_gyro_geometry',source_meta['dual_gyro_geometry'])
        cal = meta.get('dual_gyro_calibration',source_meta['dual_gyro_calibration'])
        cap = context['plan']['imu_reference']['sample']
        qp0 = Rotation.from_quat(cap['platform_q_xyzw'])
        mount = v2.Z90
        r0 = Rotation.from_euler('xyz',context['plan']['initial_pose_m_rad'][3:])
        times,q_platform = v2.orientation(context,'platform')
        rv = v1.resampler(times,q_platform,lambda x:(r0*mount*qp0.inv()*x*mount.inv()).as_rotvec())(t)
        reference = np.full((len(t),3,3),np.nan)
        valid = np.isfinite(rv).all(axis=1)
        reference[valid] = Rotation.from_rotvec(rv[valid]).as_matrix()
        imus = [r for sensor in context['raw'].values() for r in sensor]
        joints, provenance = encoder_events(folder)
        observers = {name:make_estimator(name,cal,geom,settings) for name in ('V3','V4','V5')}
        arr = replay(imus,joints,q,cap['base_q_xyzw'],observers,(t0+2_000_000_000,t0+4_000_000_000))
        window = prior_by_dir.get(folder.name,{}).get('disturbance_s')
        score_traces = {key:[dict(x,valid=x['valid'] and np.isfinite(reference[i]).all())
                             for i,x in enumerate(seq)] for key,seq in arr.items()}
        summary,common = scores(t,score_traces,reference,start=window[0] if window else np.inf,
                                stop=window[1] if window else np.inf)
        matched = []
        for i,r in enumerate(rows):
            feedback = r.get('attitude',{}).get('attitude_feedback',{})
            if feedback.get('used')=='dual_gyro' and arr['V3'][i]['valid']:
                logged = Rotation.from_matrix(feedback['estimate']['r_wp'])
                inferred = Rotation.from_matrix(arr['V3'][i]['r_wp'])
                matched.append((logged * inferred.inv()).magnitude()*180/np.pi)
        for name, seq in arr.items():
            rot = Rotation.from_matrix([seq[i]['r_wp'] for i in np.flatnonzero(common)])
            err = (rot*Rotation.from_matrix(reference[common]).inv()).as_rotvec(degrees=True)
            ax.plot(t[common],err[:,2],label=name,lw=.75)
        if window:
            ax.axvspan(*window,color='0.85')
        ax.set_title(folder.name);ax.set_xlabel('Active time (s)'); ax.set_ylabel('Yaw disagreement (deg)')
        ax.legend(fontsize=7);ax.grid(alpha=.25)
        if folder.name.startswith('B_retry'):
            assert len(matched)==5954 and max(matched)<1e-8
        metrics[folder.name] = dict(requested=len(q), common=int(common.sum()), raw_imu={k:len(v) for k,v in context['raw'].items()},
            joint_rows=len(joints), joint_source=provenance, labelled_actual_disturbance_s=window,
            recorded_v3_matches=len(matched), recorded_v3_max_difference_deg=max(matched,default=None),
            estimate_vs_native=summary, identifiability=path_identifiability(joints,geom,cal),
            native_recovery=native_recovery(prior_by_dir[folder.name])[0] if window else None)
        np.savez_compressed(out/(folder.name+'.npz'),time_s=t,query_ns=q,common=common,r_native=reference,
            **{f'{k}_{field}':np.array([row.get(field) if row['valid'] else np.full(shape,np.nan) for row in seq])
               for k,seq in arr.items() for field,shape in [('r_wp',(3,3)),('p_bp_m',(3,))]})
        print(folder.name, 'coverage',int(common.sum()),len(q),flush=True)
    for ax in axs.flat[len(metrics):]:
        ax.set_visible(False)
    fig.savefig(out/'historical_yaw.png',dpi=150)
    plt.close(fig)
    (out/'history.json').write_text(json.dumps(v1.clean(dict(hardware_write_count=0,
        scope='Historical sensor consistency only; native Platform is not truth',trials=metrics)),allow_nan=False,indent=2)+'\n')


if __name__ == '__main__':
    p = ArgumentParser(description=__doc__)
    for field in ('root','selection','out'):
        p.add_argument('--'+field,type=Path,required=True)
    a = p.parse_args()
    a.out.mkdir(parents=True,exist_ok=False)
    run(a.root,Settings(**json.loads(a.selection.read_text())['selected']),a.out)
