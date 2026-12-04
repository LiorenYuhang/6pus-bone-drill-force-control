"""Static reversal identification with unknown translation and optional unknown yaw."""
from argparse import ArgumentParser
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial.transform import Rotation

import evaluate_formal_disturbance as v1
from scenarios import calibration,GEOMETRY_PATH,STEP
from pus6_kinematics.analytical_6pus import Analytical6PusKinematics
from v5_replay import make_estimator
from v5_filter import Settings

# Fixed errors in the machine model, recorded separately from the observable data.
ZERO_STEPS = np.array([1.4,-1.1,.4,-1.2,1.8,-.55])
PLAY_STEPS = np.array([1.1,1.7,.6,1.25,1.85,.85])
GEOMETRY_M = np.array([.00030,.00015,-.00024,.0002,-.0001])
NAMES = ('encoder_zero_x6','rod_length','base_anchor_common_xy','platform_anchor_common_xy','signed_direction_x6')


def make_data(seed,span,offsets,cal):
    rng = np.random.default_rng(seed)
    kin = Analytical6PusKinematics(config_path=GEOMETRY_PATH)
    kin.strut_length += GEOMETRY_M[0]
    kin.base_anchors = np.asarray(kin.base_anchors)
    kin.base_anchors[:,:2] += GEOMETRY_M[1:3]
    kin.platform_anchors_body = np.asarray(kin.platform_anchors_body)
    kin.platform_anchors_body[:,:2] += GEOMETRY_M[3:5]
    mounts = [Rotation.from_matrix(cal[key]) for key in ('C_B_IB','C_P_IP')]
    output=[]
    for pose_id in range(18):
        pose = np.r_[rng.uniform(-.0015,.0015,3)+[0.,0.,.13261226796206452],
                     np.deg2rad(rng.uniform(-span,span,3))]
        rel = Rotation.from_euler('xyz',pose[3:])
        world_base = Rotation.from_rotvec(np.deg2rad(rng.uniform(-span,span,3)))
        quats = [(world_base*mounts[0]).as_quat(),(world_base*rel*mounts[1]).as_quat()]
        a = [(world_base*mounts[0]).inv().apply([0,0,9.80665]),
             (world_base*rel*mounts[1]).inv().apply([0,0,9.80665])]
        for pair in range(4):
            sign0 = rng.choice([-1.,1.],6)
            hidden_translation = offsets*rng.normal(size=3)
            for sign in (sign0,-sign0):
                f = pose.copy()
                f[:3] += hidden_translation * sign[0]
                raw = 1000+(np.array(kin.inverse_kinematics(f))-.05)/STEP+ZERO_STEPS-sign*PLAY_STEPS
                read = np.rint(raw+rng.normal(0,.12,(20,6)))
                # Prior actual readings indicate direction; command setpoint is not a pose measurement.
                prior = np.rint(raw-9*sign)
                output.append(dict(pose_tag=pose_id,pair=pair,port=sign[0],q_steps=read.mean(0),
                    preceding_steps=prior,imu_quaternion_xyzw=quats,imu_gyro_rad_s=np.zeros((2,3)),
                    imu_specific_force=a, synthetic_translation_truth=f[:3], synthetic_rotation_truth=rel.as_matrix()))
    return output


def projection(j, kind):
    if kind=='known_position':
        return np.eye(6)
    Q = j[:,:3]
    if kind=='gravity_only':
        Q = np.column_stack((Q,j[:,5]))
    return np.eye(6)-Q@np.linalg.pinv(Q)


def fit(rows,obs,cal,kind):
    model=obs.geometry.baseline
    kin=model.kin
    mount_b,mount_p=[Rotation.from_matrix(cal[key]) for key in ('C_B_IB','C_P_IP')]
    matrices,measurements,pair_diff,stats=[],[],[],[]
    for k in range(0,len(rows),2):
        samples=rows[k:k+2]
        q=[np.asarray(r['q_steps']) for r in samples]
        dir_mask=[np.sign(x-np.asarray(row['preceding_steps'])) for x,row in zip(q,samples)]
        meanq=.05+(np.mean(q,axis=0)-1000)*STEP
        ref=kin.forward_kinematics_with_metrics(meanq)
        assert ref.converged
        B,P=Rotation.from_quat(samples[0]['imu_quaternion_xyzw'])
        rel=(B*mount_b.inv()).inv()*P*mount_p.inv()
        pos=(samples[0]['synthetic_translation_truth'] if kind=='known_position' else np.asarray(ref.position_m))
        pose=np.r_[pos,rel.as_euler('xyz')]
        J,_=model.compute_constraint_jacobian(meanq,pose)
        predicted=np.asarray(kin.inverse_kinematics(pose))
        s=rel.apply(model.platform_anchors)
        leg=pos+s-(model.base_anchors+np.column_stack((np.zeros((6,2)),meanq-model.base_anchors[:,2])))
        g=leg/leg[:,2,None]
        D=np.column_stack((-model.strut_length/leg[:,2],-g[:,:2],(g@rel.as_matrix())[:,:2]))
        proj=projection(J,kind)
        for row,sample,sign in zip(samples,q,dir_mask):
            expected = (kin.inverse_kinematics(np.r_[row['synthetic_translation_truth'],rel.as_euler('xyz')])
                        if kind=='known_position' else predicted)
            # Dimensionless unknowns are measured in encoder steps or 0.2 mm for geometry.
            H=np.column_stack((np.eye(6),D*.0002/STEP,-np.diag(sign)))
            delta = proj@((.05+(sample-1000)*STEP-expected)/STEP)
            matrices.append(proj@H)
            measurements.append(delta)
        pair_diff.append(-(q[0]-q[1])*.5 * dir_mask[0])
        Dq=np.linalg.solve(J,np.eye(6))
        direction=dir_mask[0]
        mixed=[Dq@(ZERO_STEPS*STEP),Dq@(D@GEOMETRY_M),Dq@(-direction*PLAY_STEPS*STEP)]
        stats.append([np.r_[x[:3]*1000,np.rad2deg(x[3:])] for x in mixed])
    H=np.vstack(matrices)
    y=np.concatenate(measurements)
    u,s,v=np.linalg.svd(H, full_matrices=False)
    r=s/s[0]
    mask=r>1e-3
    latent=v[mask].T@((u[:,mask].T@y)/s[mask])
    # The diagonal of the projector onto the identifiable subspace equals one
    # for a parameter coordinate only if it has no component in the nullspace.
    sensitivity=np.sum(v[mask]**2,axis=0)
    return dict(rank=int(mask.sum()), normalized_singular_values=r,
                per_coordinate_identifiable_projection=sensitivity, truncated_estimate=latent,
                truncated_unobserved_vectors=v[~mask],
                median_raw_pair_reversal_steps=np.median(pair_diff,axis=0),
                projected_direction_rmse_steps=np.sqrt(np.mean((latent[-6:]-PLAY_STEPS)**2)),
                median_abs_pose_effect_mm_deg=np.median(abs(np.asarray(stats)),axis=0),
                max_abs_pose_effect_mm_deg=np.max(abs(np.asarray(stats)),axis=0))


def main(out):
    out.mkdir(parents=True,exist_ok=False)
    cal,geo=calibration()
    estimator=make_estimator('V3',cal,geo,Settings())
    cases={}
    inputs=dict(narrow_repeated=(5115,1.,0.),wide_repeated=(5137,9.,0.),
                wide_translation_mismatch=(5149,9.,.00010))
    for name,(seed,span,offset) in inputs.items():
        rows=make_data(seed,span,offset,cal)
        (out/f'{name}_sensor_data.json').write_text(json.dumps(v1.clean(rows),allow_nan=False)+'\n')
        cases[name]={kind:fit(rows,estimator,cal,kind) for kind in
                     ('known_position','orientation_only','gravity_only')}
    result=dict(hardware_write_count=0,dimension=17,columns=NAMES,synthetic_inputs=inputs,true_zero_steps=ZERO_STEPS,
                true_geometry_m=GEOMETRY_M,true_play_steps=PLAY_STEPS,rank_cutoff_relative=.001,
                scope='Known position is oracle upper bound. Orientation only assumes calibrated same-epoch relative quaternion. Gravity only leaves per-pose yaw free.',cases=cases)
    (out/'identifiability.json').write_text(json.dumps(v1.clean(result),indent=2,allow_nan=False)+'\n')
    fig,ax=plt.subplots(1,2,figsize=(12,4.2),layout='constrained')
    for case,data in cases.items():
        for kind,linestyle in [('known_position','--'),('orientation_only','-'),('gravity_only',':')]:
            sigma = np.maximum(1e-9,data[kind]['normalized_singular_values'])
            ax[0].semilogy(np.arange(1,len(sigma)+1),sigma,linestyle,label=f'{case} / {kind}')
        ax[1].plot(np.arange(1,7),data['orientation_only']['truncated_estimate'][-6:],'.-',label=case)
    ax[0].axhline(.001,c='k',lw=.7);ax[0].set(xlabel='Singular value index',ylabel='Normalized singular value')
    ax[1].plot(np.arange(1,7),PLAY_STEPS,'k--',label='Synthetic play truth')
    ax[1].set(xlabel='Leg',ylabel='Direction amplitude (step)')
    for a in ax:
        a.legend(fontsize=6)
        a.grid(alpha=.3)
    fig.savefig(out/'reversals.png',dpi=150)
    plt.close(fig)


if __name__=='__main__':
    p=ArgumentParser(description=__doc__)
    p.add_argument('--out',type=Path,required=True)
    main(p.parse_args().out)
