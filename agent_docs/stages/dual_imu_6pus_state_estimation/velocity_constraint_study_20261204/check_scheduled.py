"""Check gain scheduling, physical bias coordinates and frozen nuisance block."""
from argparse import ArgumentParser
from dataclasses import replace
from pathlib import Path

import numpy as np

from benchmark import QUIET, write_json
from evaluate_velocity import HOLDOUT, POSE_ONLY, acquisition, estimator_for, replay
from filter51 import BA, propagate
from scenarios import EPOCH, calibration
from v4_replay import bias_window
from v5_replay import feed_imu, observe_joint


def check_bias(cal):
    rng=np.random.default_rng(638)
    p=np.array([.001,-.002,.13])
    v=np.array([.01,-.015,.002])
    R=np.eye(3)
    b=rng.normal(0,.03,3)
    u=rng.normal(0,.2,(6,3))
    u[2:4,2]+=9.80665
    lever=(np.array(cal['l_B_m']),np.array(cal['l_P_m']))
    error=0.
    for gamma in (0.,.35,.58,.8):
        dt=.009
        _,F,_=propagate(p,v,R,gamma*b,u,lever,gamma,dt,True)
        F[:,BA]*=gamma
        F[BA,BA]=np.eye(3)
        def derived(x):
            pos,vel,*_=propagate(p,v,R,gamma*x,u,lever,gamma,dt,True,jacobians=False)
            return np.r_[pos,vel]
        h=1e-6
        numeric=np.column_stack([(derived(b+h*x)-derived(b-h*x))/(2*h) for x in np.eye(3)])
        error=max(error,float(np.max(abs(numeric-F[:6,BA]))))
    assert error<1e-9
    return error


def check(out):
    cal,geo=calibration()
    case=HOLDOUT['sweep_nominal']
    imu,joints,t,q,qb0,*_=acquisition(case,cal)
    constant=replace(POSE_ONLY,motion_accel_high=.35)
    candidate=replace(POSE_ONLY,motion_accel_high=.8)
    seq=replay(imu,joints,q,qb0,cal,geo,dict(pose=POSE_ONLY,constant=constant,E=candidate),QUIET)
    diffs=[]
    for a,b in zip(seq['pose'],seq['constant']):
        assert a['valid']==b['valid']
        if a['valid']:
            for key in ('r_bp','p_bp_m','v_bp_m_s'):
                err=np.max(abs(np.array(a[key])-b[key]))
                diffs.append(err)
                np.testing.assert_allclose(a[key],b[key],atol=2e-13,rtol=1e-10)
    g=np.array([r['accel_weight'] for r in seq['E'] if r['valid']])
    assert abs(g.min()-.35)<1e-12 and abs(g.max()-.8)<1e-12
    assert np.any((g>.35)&(g<.8))
    valid_t=t[np.array([r['valid'] for r in seq['E']])]
    assert np.allclose(g[valid_t>21],.35)
    e=estimator_for('E',cal,geo,candidate)
    events=[(r['receipt_ns'],0,r) for r in imu]+[(r['now_ns'],1,r) for r in joints]
    events.append((QUIET[1],2,bias_window(imu,*QUIET)))
    minimum=np.inf
    samples=0
    for stamp,kind,row in sorted(events,key=lambda x:(x[0],x[1])):
        if stamp>EPOCH+12_000_000_000:
            break
        if kind==0:
            feed_imu(e,row)
        elif kind==2:
            e.set_quiet_gyro_bias(row)
        else:
            observe_joint(e,row)
            if e.rotation is not None:
                np.testing.assert_allclose(e.P,e.P.T,atol=1e-14)
                minimum=min(minimum,np.linalg.eigvalsh(e.P)[0])
                np.testing.assert_allclose(e.P[12:,12:],np.eye(6)*.000025**2,atol=1e-19)
                samples+=1
    assert samples>500 and minimum>0.
    write_json(out,dict(hardware_write_count=0,covariance_updates=samples,
        covariance_min_eigenvalue=minimum, bias_jacobian_fd_max_error=check_bias(cal),
        constant_gain_max_coordinate_difference_to_pose_only=max(diffs), gain_endpoints=[g.min(),g.max()],
        gain_elevated_queries=int((g>.35).sum()), valid_queries=len(g)))


if __name__=='__main__':
    cli=ArgumentParser(description=__doc__)
    cli.add_argument('--out',required=True,type=Path)
    args=cli.parse_args()
    if args.out.exists():
        cli.error('output already exists')
    check(args.out)
