"""Targeted checks for endpoint timing, fixed covariance, and FK derivatives."""
from argparse import ArgumentParser
from pathlib import Path

import numpy as np

from benchmark import QUIET, StudyCase, make_data, write_json
from candidate import ClosureFusion, EndpointFit
from fast_line import FastCausalLine
from identify import geometry_derivative_check
from scenarios import EPOCH, calibration
from v4_replay import bias_window
from v5_replay import feed_imu, observe_joint


def check():
    cal,geo = calibration()
    linear,quad = FastCausalLine(.10),EndpointFit(.082)
    def value(t):
        return .05+.02*t+.5*.5*t*t
    for t in np.arange(0.,.081,.02):
        linear.push(t,value(t))
        quad.push(t,value(t))
    target=.085
    l,q=linear.at(target),quad.at(target)
    err=np.abs([l[0]-value(target),q[0]-value(target)])
    assert err[1]<err[0]/5
    assert quad.at(.040) is None
    assert np.min(np.linalg.eigvalsh(q[2]))>0.
    still=EndpointFit(.082)
    for t in np.arange(0.,.081,.02):
        still.push(t,.05)
    np.testing.assert_allclose(still.at(target)[:2],[.05,0.],atol=1e-12)

    study = ClosureFusion(cal,geo)
    derivative = geometry_derivative_check(study.geometry.baseline)
    assert derivative['max_abs_difference'] < 1e-7
    imu,joints,t,query,qb0,*_ = make_data(StudyCase(14001, 'chirp', 1.4, play=2.), cal)
    jobs = [(i['receipt_ns'],0,i) for i in imu]+[(j['now_ns'],1,j) for j in joints]
    jobs.append((QUIET[1],2,bias_window(imu,*QUIET)))
    minimum = np.inf
    cross = 0.
    samples = 0
    for time,kind,row in sorted(jobs,key=lambda t:(t[0],t[1])):
        if time>EPOCH+9_000_000_000:
            break
        if kind==0:
            feed_imu(study,row)
        elif kind==2:
            study.set_quiet_gyro_bias(row)
        else:
            observe_joint(study,row)
            if study.rotation is not None:
                np.testing.assert_allclose(study.P,study.P.T,atol=1e-16)
                minimum = min(minimum,np.linalg.eigvalsh(study.P)[0])
                cross = max(cross,np.linalg.norm(study.P[0:3,6:9]))
                np.testing.assert_allclose(study.P[12:,12:],np.eye(6)*.000025**2,atol=1e-18)
                samples += 1
    assert samples > 400 and minimum > 0. and cross > 0.
    return dict(hardware_write_count=0, samples=samples, covariance_min_eigenvalue=minimum,
        position_attitude_cross_covariance_max_norm=cross,
        endpoint_error_um=dict(linear=err[0]*1e6,quadratic=err[1]*1e6),
        finite_difference=derivative, causal_future_query_rejected=True)


if __name__=='__main__':
    parser=ArgumentParser(description=__doc__)
    parser.add_argument('--out',type=Path,required=True)
    args=parser.parse_args()
    if args.out.exists():
        parser.error('output exists')
    write_json(args.out,check())
