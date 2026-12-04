"""Independent CCSV theory and stored real-log result audit. No hardware I/O."""
from __future__ import annotations

import argparse
import csv
from dataclasses import asdict
from itertools import combinations
import json
from pathlib import Path
import sys

sys.dont_write_bytecode = True
import numpy as np
from scipy.linalg import subspace_angles
from scipy.optimize import lsq_linear
from scipy.spatial.transform import Rotation

import ccsv_benchmark as benchmark
from ccsv_fusion import CcsvConfig, ClosedChainSubspaceVerifier, ChannelCredibility, se3_synthesize_pose
from reuse import Analytical6PusKinematicsBaseline


ROOT = benchmark.ROOT
BASE = ROOT / 'results/dual_imu_6pus_state_estimation'
SUITE = BASE / 'ccsv_dif_suite_20261201'
MAIN_GROUPS = ('01_primary', '02_heldout_real')
METHOD = 'ccsv_se3'


def read_json(path):
    return json.loads(path.read_text())


def stored_case_audit(replay=None):
    groups = {key: read_json(SUITE/key/'summary.json') for key in MAIN_GROUPS}
    config = groups[MAIN_GROUPS[0]]['config']
    assert all(g['config'] == config for g in groups.values())
    cases, sessions = {}, {}
    for group, obj in groups.items():
        for name, case in obj['cases'].items():
            source = Path(case['source']).resolve(strict=True)
            assert source == next((BASE/benchmark.ALL_RUNS[name]/'raw').glob('*/metadata.json')).parent.resolve(strict=True)
            assert source not in sessions.values()
            sessions[name] = source
            with (source/'joint_feedback.jsonl').open() as f:
                first = json.loads(f.readline())
                for line in f:
                    last = line
            last = json.loads(last)
            with (source/'metadata.json').open() as f:
                metadata = json.load(f)
            windows = benchmark.egr.tracking_windows(type('Data', (), {'source': str(source)})(), name)
            cases[name] = dict(group=group, source=str(source), data_source=metadata.get('data_source'),
                logger_hardware_access=metadata.get('hardware_access'),
                joint_begin_ns=first['monotonic_ns'], joint_end_ns=last['monotonic_ns'],
                windows=len(windows), selected_window_s=sum(b-a for a,b in windows)*1e-9,
                metrics=case['metrics'])
    disjoint = all(x['joint_end_ns'] < y['joint_begin_ns'] or y['joint_end_ns'] < x['joint_begin_ns']
                   for x,y in combinations(cases.values(), 2))
    labels = tuple(next(iter(cases.values()))['metrics']['1']['rmse_um'])
    stats = {}
    for scope in ('all', *MAIN_GROUPS):
        selected = [v for v in cases.values() if scope=='all' or v['group']==scope]
        stats[scope] = {}
        for h in ('1','2','4'):
            rows = [s['metrics'][h] for s in selected]
            stats[scope][h] = dict(rows=sum(r['samples'] for r in rows),
                strict_wins={m:sum(r['rmse_um'][METHOD] < r['rmse_um'][m] for r in rows)
                             for m in labels if m not in (METHOD, 'ccsv_se3_h1_transfer')},
                best_among_baselines=[name for name,c in cases.items() if
                    (scope=='all' or scope==c['group']) and
                    all(c['metrics'][h]['rmse_um'][METHOD] < c['metrics'][h]['rmse_um'][m]
                        for m in labels if m not in (METHOD,'ccsv_se3_h1_transfer'))],
                delta_CCSV_minus_dual_gyro_um=[
                    float(r['rmse_um'][METHOD]-r['rmse_um']['dual_gyro']) for r in rows],
                macro_rmse_um={m:float(np.mean([r['rmse_um'][m] for r in rows])) for m in labels},
                pooled_rmse_from_rounded_case_values_um={m:float(np.sqrt(sum(
                    r['samples']*r['rmse_um'][m]**2 for r in rows)/sum(r['samples'] for r in rows)))
                    for m in labels})
    stages = {}
    for sub in ('01_primary','03_history60','04_imu_delay5','05_fault_accel','06_fault_gyro'):
        stages[sub] = {}
        for path in sorted((SUITE/sub).glob('*_credibility_h1.csv')):
            raw = np.genfromtxt(path, delimiter=',', names=True, dtype=None, encoding='utf-8')
            stamps = raw['anchor_ns']
            assert np.all(np.diff(stamps)>0)
            assert np.all(np.isfinite([raw[n] for n in ('w_cv','w_rot','w_trans','separability')]))
            idx = np.flatnonzero(raw['w_rot']<.1)
            stages[sub][path.name] = dict(anchors=len(stamps),
                first_rot_below_point1_from_first_anchor_s=None if not len(idx)
                      else float((stamps[idx[0]]-stamps[0])*1e-9),
                fraction_w_rot_below_point1=float(len(idx)/len(stamps)),
                fraction_w_trans_ge_point1=float(np.mean(raw['w_trans']>=.1)),
                hold_label_but_positive_gyro=int(np.sum((raw['mode']=='encoder_hold') & (raw['w_rot']>0))))
    compare = None
    if replay:
        rr = read_json(replay)
        ref = {name:value for group in groups.values() for name,value in group['cases'].items()}
        assert rr['config'] == config and set(rr['cases']) == set(ref)
        parent = replay.parent
        trace_equal = {name: (parent/f'{name}_credibility_h1.csv').read_bytes() ==
                       (SUITE/cases[name]['group']/f'{name}_credibility_h1.csv').read_bytes() for name in ref}
        compare = dict(case_records_equal=(rr['cases']==ref), trace_csv_equal=trace_equal,
                       hardware_write_count=rr['hardware_write_count'])
    return dict(config=config, distinct_sources=len(sessions), nonoverlapping_joint_intervals=disjoint,
                cases=cases, grouped_outcomes=stats, archived_trace_checks=stages, reproduction=compare,
                calibration=benchmark.bundle()['provenance'])


def geometry_audit():
    solver = Analytical6PusKinematicsBaseline()
    kin = solver.kin
    metrics = {}
    for name, x in {
        'report_pose': np.array([0.,0.,.1325,0.,0.,0.]),
        'configured_home': np.array([0.,0.,.13261226796206452,0.,0.,0.]),
        'illustrative_coupled_pose': np.array([.002,-.004,.130,.1,-.08,.06]),
    }.items():
        q = np.asarray(kin.inverse_kinematics(x))
        J, Jn = solver.compute_constraint_jacobian(q,x)
        R = Rotation.from_euler('xyz',x[3:]).as_matrix()
        def inverse(delta):
            p = x[:3]+delta[:3]
            r = Rotation.from_rotvec(delta[3:]).as_matrix() @ R
            return np.asarray(kin.inverse_kinematics(np.r_[p,Rotation.from_matrix(r).as_euler('xyz')]))
        h = 3e-7
        fd = np.column_stack([(inverse(h*ei)-inverse(-h*ei))/(2*h) for ei in np.eye(6)])
        jt,jr=J[:,:3],J[:,3:]
        cors = (jt.T@jr)/np.outer(np.linalg.norm(jt,axis=0),np.linalg.norm(jr,axis=0))
        if np.max(np.abs(J-fd)) > 1e-7:
            raise AssertionError('geometry derivative mismatch')
        metrics[name]=dict(q_m=q.tolist(),jacobian=J.tolist(),
            finite_difference_error_inf=float(np.max(np.abs(J-fd))),
            Jp_singular=np.linalg.svd(jt,compute_uv=False).tolist(),
            Jr_singular_m=np.linalg.svd(jr,compute_uv=False).tolist(),
            J_scaled_singular=np.linalg.svd(Jn,compute_uv=False).tolist(),
            J_scaled_cond=float(np.linalg.cond(Jn)),J_rank=int(np.linalg.matrix_rank(J)),
            signed_column_cosines=cors.tolist(),principal_angles_deg=np.rad2deg(subspace_angles(jt,jr)).tolist())
    return metrics


def math_probes():
    rng = np.random.default_rng(61201)
    D, y = rng.normal(size=(80,2)),rng.normal(size=80)
    g = np.exp(-np.linspace(0,2,80)/.6)
    G = D.T @ (g[:,None]*D)
    b = D.T @ (g*y)
    orth = D[:,1] - G[0,1]/G[0,0]*D[:,0]
    schur=G[1,1]-G[0,1]**2/G[0,0]
    direct=np.linalg.lstsq(np.sqrt(g[:,None])*D,np.sqrt(g)*y,rcond=None)[0]
    reduction=np.sum(g*(y-b[0]/G[0,0]*D[:,0])**2)-np.sum(g*(y-D@direct)**2)
    pred=(orth@(g*y))**2/schur
    assert abs(schur-orth@(g*orth))<1e-12 and abs(reduction-pred)<1e-12
    # Box constraint counterexample for the CCSV coordinate-clip operation.
    A=np.array([[2.,1.],[1.,2.]])
    center=np.array([1.4,.4])
    L=np.linalg.cholesky(A).T
    clip=np.clip(center,0,1)
    exact=lsq_linear(L,L@center,bounds=(0.,1.),tol=1e-14).x
    costs=[float(.5*(w-center)@A@(w-center)) for w in (clip,exact)]
    assert costs[0]>costs[1]
    d=np.array([1.,2.,4.])
    gsmall=np.array([1.,.4,.2])
    exact_var=float(np.sum(gsmall**2*d*d))
    naive_var=float(np.sum(gsmall*d*d))
    # Forward synthesis at the documented four weight endpoints.
    rf=Rotation.from_rotvec([.03,-.01,.02]).as_matrix()
    rg=Rotation.from_rotvec([.01,.02,-.01]).as_matrix()@rf
    p0,pc,pa=np.array([0.,0.,.1325]),np.array([.001,0.,.1325]),np.array([.001,.0002,.1323])
    endpoints=[]
    for w,p,r in [((0,0,0),p0,np.eye(3)),((1,0,0),pc,rf),((1,1,0),pc,rg),((1,1,1),pa,rg)]:
        v=ChannelCredibility(*w,0.,0.,0.,1.,10.,'test')
        po,ro=se3_synthesize_pose(p0,np.eye(3),pc,rf,rg,pa,v)
        endpoints.append(max(float(np.max(np.abs(po-p))),float(np.max(np.abs(ro-r)))))
    assert max(endpoints)<1e-12
    return dict(weighted_schur_error=float(abs(schur-orth@(g*orth))),weighted_RSS_error=float(abs(reduction-pred)),
                unit_iid_score_variance=exact_var,precision_weight_score_variance=naive_var,
                box_coordinates_clip=clip.tolist(),box_exact_solution=exact.tolist(),box_objective=costs,
                SE3_endpoint_max_error=max(endpoints))


def implementation_probes():
    now=2_000_000_000
    empty=ClosedChainSubspaceVerifier().verify_at(now,0.)
    contaminated=ClosedChainSubspaceVerifier()
    for k in range(4):
        contaminated.observe(now+10+k,0.,0.,0.,1e-3,1e-3)
    future=contaminated.verify_at(now,0.)
    assert empty.w_rot==1. and future.w_rot<1.
    quant=ClosedChainSubspaceVerifier()
    for k in range(12):
        for _ in range(6):
            quant.observe(now-(12-k)*20_000_000,0.,-4e-6,-4e-6,-4e-6,-2e-6)
    q=quant.verify_at(now,0.)
    assert q.w_trans>0
    invalid=ClosedChainSubspaceVerifier()
    for k in range(4):
        invalid.observe(now-(4-k)*20_000_000,float('nan'),0.,0.,1e-6,1e-6)
    invalid_result=invalid.verify_at(now,0.)
    assert np.isnan(invalid_result.w_rot)
    flags=[ClosedChainSubspaceVerifier(CcsvConfig(use_residual_variance=x)) for x in (False,True)]
    for v in flags:
        for k in range(8):
            v.observe(now-(8-k)*20_000_000, 3e-5*(1+k%2), 0., 0., 0., 1.5e-5)
    assert flags[0].verify_at(now)==flags[1].verify_at(now)

    class StandInIK:
        def inverse_kinematics(self,y):
            return np.repeat(y[0],6)

    def row(axis, q_cv, label):
        return dict(ready_ns=now+30,anchor_ns=now,axis=axis,actual=label,
            q_hold=0.,q_cv=q_cv,p0=np.zeros(3),r0=np.eye(3),
            pcv=np.array([q_cv,0.,0.]),rcv=np.eye(3),rgyro=np.eye(3),pacc=np.array([q_cv,0.,0.]))

    rows=[row(0,5e-6,9e-6),row(1,40e-6,35e-6)]
    full, fullc=benchmark._score_se3_with_verifier(rows,rows,StandInIK(),CcsvConfig())
    shortened,shortc=benchmark._score_se3_with_verifier(rows[:1],rows[:1],StandInIK(),CcsvConfig())
    swapped=[dict(x,actual=1.) for x in rows]
    new,_=benchmark._score_se3_with_verifier(swapped,swapped,StandInIK(),CcsvConfig())
    assert fullc[0].w_cv!=shortc[0].w_cv and full[0]!=shortened[0] and np.array_equal(full,new)
    return dict(warmup=asdict(empty),future_observe_changes_w_rot=future.w_rot,
        constant_sub_bin_fixture=asdict(q),future_target_label_invariance=True,
        future_evaluable_set_affects_weight=dict(full=fullc[0].w_cv,with_second_axis_removed=shortc[0].w_cv,
            first_axis_full_um=float(1e6*full[0]), first_axis_reduced_um=float(1e6*shortened[0])),
        nonfinite_residual_propagates_nan=True,config_flag_identical_for_same_samples=True)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out',type=Path,required=True)
    parser.add_argument('--replay',type=Path)
    args=parser.parse_args()
    result=dict(geometry=geometry_audit(),math=math_probes(),implementation=implementation_probes(),
                archive=stored_case_audit(args.replay))
    modules=sorted({n.split('.')[0] for n in sys.modules} & {'serial','rclpy','pus6_motor_driver'})
    assert not modules
    result.update(hardware_write_count=0,imported_hardware_modules=modules)
    with args.out.open('x') as f:
        json.dump(result,f,indent=2,ensure_ascii=False,allow_nan=False)
        f.write('\n')


if __name__=='__main__':
    main()
