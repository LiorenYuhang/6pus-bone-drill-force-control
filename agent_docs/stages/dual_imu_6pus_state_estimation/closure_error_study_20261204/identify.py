"""Observable combinations from raw encoders and static dual-IMU gravity."""
from argparse import ArgumentParser
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial.transform import Rotation

from benchmark import RawFK, write_json
from reversal51 import PLAY_STEPS, make_data
from scenarios import STEP, calibration
from v5_filter import cross_matrix

SCALE = np.r_[np.full(6,STEP),np.full(5,.0002),np.full(6,STEP)]
LABELS = [*(f'zero{i}' for i in range(1,7)), 'rod', 'base_x','base_y','platform_x','platform_y',
          *(f'direction{i}' for i in range(1,7))]
G = 9.80665


def pose_rows(model, q):
    f = model.kin.forward_kinematics_with_metrics(q)
    if not f.converged:
        raise ValueError('FK did not converge')
    p, R = np.asarray(f.position_m), np.asarray(f.rotation_matrix)
    J, Jn = model.compute_constraint_jacobian(q, f.pose)
    pivots = p + np.asarray(model.platform_anchors)@R.T
    sliders = np.asarray(model.base_anchors).copy()
    sliders[:,2] = q
    link = pivots-sliders
    unit = link/link[:,2,None]
    geometry = np.column_stack((-model.strut_length/link[:,2], -unit[:,:2], (unit@R)[:,:2]))
    return f, J, Jn, geometry


def matrices(model, row, cal, uncertain_imu):
    q = .05+(np.asarray(row['q_steps'])-1000)*STEP
    f,J,Jn,Dg = pose_rows(model, q)
    R = np.asarray(f.rotation_matrix)
    direction = np.sign(row['q_steps']-np.asarray(row['preceding_steps']))
    u = [np.asarray(cal[key])@(raw-np.asarray(cal['biases'][f'accel_bias_{side}']))
         for raw,key,side in zip(row['imu_specific_force'],('C_B_IB','C_P_IP'),('B','P'))]
    ub,up = [v/np.linalg.norm(v) for v in u]
    v = R@up
    # Work in the gravity tangent plane and eliminate all per-visit poses.
    U,_,_ = np.linalg.svd(v[:,None],full_matrices=True)
    tangent = U[:,1:].T
    tilt_sigma = np.deg2rad(.05)
    local = np.vstack((J/STEP,np.column_stack((np.zeros((2,3)), -tangent@cross_matrix(v)))/tilt_sigma))
    nuisance = np.column_stack((np.eye(6),Dg,-np.diag(direction)))*SCALE
    A = np.vstack((nuisance/STEP,np.zeros((2,len(SCALE)))))
    if uncertain_imu:
        B = (.05/G)*np.column_stack((np.eye(3),-R))
        M = np.deg2rad(.2)*np.column_stack((cross_matrix(ub),-R@cross_matrix(up)))
        A = np.column_stack((A,np.vstack((np.zeros((6,12)),tangent@np.column_stack((B,M))/tilt_sigma))))
    rhs = np.r_[np.zeros(6),tangent@(ub-v)/tilt_sigma]
    u,s,_ = np.linalg.svd(local,full_matrices=True)
    Q = u[:,(s>1e-9*s[0]).sum():].T
    return Q@A, Q@rhs, np.linalg.cond(Jn), J


def spectral(A):
    _,s,Vt = np.linalg.svd(A,full_matrices=False)
    s_rel = s/s[0] if s[0] else s
    stable = s_rel >= .01
    null = Vt[~stable].T
    kept = Vt[stable].T
    weak = np.sum(null**2,axis=1)
    return dict(relative_singular_values=s_rel, numerical_rank=int((s_rel>=1e-3).sum()),
                retained_rank=int(stable.sum()), weak_or_null_fraction=weak,
                weakest_mode=Vt[-1], retained_condition=s[0]/s[stable][-1] if stable.any() else None,
                retained_projector=kept@kept.T)


def fit(A,b,rcond=.01):
    return np.linalg.lstsq(A,b,rcond=rcond)[0]


def calibrated_fixture(seed, span, mismatch, cal):
    rows = make_data(seed,span,mismatch,cal)
    # The frozen fixture generates raw-frame gravity without bias. Add the
    # nominal offsets and quantization-independent zero-mean IMU noise.
    rng = np.random.default_rng(seed+1)
    for row in rows:
        row['imu_specific_force'] = [v+np.asarray(cal['biases'][f'accel_bias_{side}'])+
                                      rng.normal(0,.004,3)
                                      for side,v in zip(('B','P'),row['imu_specific_force'])]
    return rows


def validate_protocol(label, rows, model, cal):
    blocks,targets,conds,J = zip(*(matrices(model,row,cal,False) for row in rows))
    A,b = np.vstack(blocks),np.concatenate(targets)
    imublocks = [matrices(model,row,cal,True)[0] for row in rows]
    U = np.vstack(imublocks)
    split = np.asarray([row['pose_tag']%3!=2 for row in rows])
    samples = np.repeat(split,[len(x) for x in targets])
    theta = fit(A[samples],b[samples])
    theta_imu = fit(U[samples],b[samples])
    shuffled = np.asarray([np.repeat([row['pose_tag']==i for row in rows],[len(x) for x in targets])
                           for i in sorted({row['pose_tag'] for row in rows if row['pose_tag']%3!=2})])
    rng = np.random.default_rng(814)
    draws = []
    for _ in range(150):
        weights = rng.multinomial(len(shuffled),np.full(len(shuffled),1/len(shuffled)))@shuffled
        draws.append(fit(A*np.sqrt(weights[:,None]),b*np.sqrt(weights)))
    scale = 0.025
    def norm_rms(x):
        return np.sqrt(np.mean(np.square(x)))
    unobserved = np.stack([np.linalg.solve(j,np.eye(6))*STEP for j in J])
    std = np.linalg.norm(unobserved,axis=2)/np.sqrt(12)
    return dict(protocol=label, visits=len(rows), calibration_poses=int(len(shuffled)),
        holdout_poses=len(set(row['pose_tag'] for row in rows))-len(shuffled),
        calibrated_mount_bias=spectral(A[samples]), free_mount_bias=spectral(U[samples]),
        validation_weighted_rms=dict(nominal=norm_rms(b[~samples]),
            frozen=norm_rms(b[~samples]-A[~samples]@theta),
            free_imu=norm_rms(b[~samples]-U[~samples]@theta_imu)),
        scaled_estimates=theta, coefficients_in_m=theta*SCALE,
        direction_steps_estimate=theta[11:], direction_truth_steps=PLAY_STEPS,
        direction_error_steps_rms=norm_rms(theta[11:]-PLAY_STEPS),
        direction_bootstrap_95_steps=np.percentile(np.asarray(draws)[:,11:],[2.5,97.5],axis=0),
        conditioning_p50_p95=np.percentile(conds,[50,95]),
        quantization_std_p50_p95_position_mm=np.percentile(1000*std[:,:3],[50,95],axis=0),
        quantization_std_p50_p95_angle_deg=np.percentile(np.rad2deg(std[:,3:]),[50,95],axis=0))


def geometry_derivative_check(model):
    q = np.asarray(model.kin.inverse_kinematics([.001,-.0015,.134,.08,-.09,.06]))
    f,J,_,Dg = pose_rows(model,q)
    p,R = np.asarray(f.position_m),Rotation.from_matrix(f.rotation_matrix)
    delta = 1e-6
    def ik(d):
        base = np.asarray(model.base_anchors).copy()
        plat = np.asarray(model.platform_anchors).copy()
        base[:,:2] += d[7:9]
        plat[:,:2] += d[9:11]
        pivots = p+d[:3]+(Rotation.from_rotvec(d[3:6])*R).apply(plat)
        xy = pivots[:,:2]-base[:,:2]
        return pivots[:,2]-np.sqrt((model.strut_length+d[6])**2-np.sum(xy**2,axis=1))
    deriv = np.stack([(ik(x)-ik(-x))/(2*delta) for x in delta*np.eye(11)],axis=1)
    return dict(max_abs_difference=float(np.max(abs(deriv-np.column_stack((J,Dg))))))


def run(out):
    cal,geo = calibration()
    model = RawFK(cal,geo).geometry.baseline
    results = {}
    for label,seed,span,mis in [('narrow',11207,1.,0.),('wide',11207,10.,0.),
                                ('wide_mismatch',11207,10.,.00012),
                                ('wide_new_draw',11221,10.,.00012)]:
        rows=calibrated_fixture(seed,span,mis,cal)
        results[label] = validate_protocol(label,rows,model,cal)
    jacobian=geometry_derivative_check(model)
    assert jacobian['max_abs_difference'] < 1e-7
    write_json(out/'identification.json', dict(hardware_write_count=0,
        parameters=LABELS, scales_m=SCALE, geometry_derivative_check=jacobian, protocols=results))
    fig,ax=plt.subplots(1,2,figsize=(11,4),layout='constrained')
    for label,result in results.items():
        for key,style in [('calibrated_mount_bias','-'),('free_mount_bias','--')]:
            ax[0].semilogy(np.maximum(result[key]['relative_singular_values'],1e-17),style,
                           label=label if style=='-' else '',alpha=.8)
    ax[0].axhline(.01,color='grey')
    ax[0].set(xlabel='Singular-value index',ylabel='Relative singular value')
    ax[0].legend()
    for i,(label,s) in enumerate(results.items()):
        ax[1].plot(np.arange(1,7),s['direction_steps_estimate'],'o-',label=label)
    ax[1].plot(np.arange(1,7),PLAY_STEPS,'ks--',label='injected half width')
    ax[1].set(xlabel='Actuator ID',ylabel='Direction coefficient (step)')
    ax[1].legend(fontsize=8)
    fig.savefig(out/'identification.png',dpi=155)


if __name__=='__main__':
    parser=ArgumentParser(description=__doc__)
    parser.add_argument('--out',type=Path,required=True)
    args=parser.parse_args()
    args.out.mkdir(parents=True,exist_ok=False)
    run(args.out)
