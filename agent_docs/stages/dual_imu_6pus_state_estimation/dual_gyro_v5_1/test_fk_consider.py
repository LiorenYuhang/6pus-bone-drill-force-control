"""Multi-pose closure derivatives and covariance behaviour under repeated FK."""
from argparse import ArgumentParser
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from filter51 import DualGyro51, Settings51
from scenarios import EPOCH, calibration
from test_jacobians import finite
from v5_replay import replay


def check():
    cal,geo=calibration()
    est=DualGyro51(cal,geo)
    ref=est.geometry.baseline
    kin=ref.kin
    rng=np.random.default_rng(5102)
    geometry_errors=[]
    pose_errors=[]
    for _ in range(18):
        pos=np.array([0.,0.,kin.nominal_height])+rng.uniform(-.001,.001,3)
        R=Rotation.from_rotvec(rng.uniform(-.14,.14,3))
        pose=np.r_[pos,R.as_euler('xyz')]
        q=np.asarray(kin.inverse_kinematics(pose))
        J,_=ref.compute_constraint_jacobian(q,pose)
        def change(x):
            return np.asarray(kin.inverse_kinematics(np.r_[pos+x[:3],
                                    (Rotation.from_rotvec(x[3:])*R).as_euler('xyz')]))
        pose_errors.append(np.max(abs(J-finite(change,6))))
        B=ref.base_anchors
        P=ref.platform_anchors
        leg=pos+R.apply(P)-np.column_stack((B[:,:2],q))
        g=leg/leg[:,2,None]
        analytic=np.column_stack((-ref.strut_length/leg[:,2],-g[:,:2],(g@R.as_matrix())[:,:2]))
        def shift(x):
            plate=np.column_stack(((P[:,:2]+x[3:]),P[:,2]))
            center=pos+R.apply(plate)
            horizontal=center[:,:2]-(B[:,:2]+x[1:3])
            return center[:,2]-np.sqrt((ref.strut_length+x[0])**2-np.sum(horizontal**2,axis=1))
        geometry_errors.append(np.max(abs(analytic-finite(shift,5))))
    assert max(pose_errors+geometry_errors)<2e-8
    t=np.arange(0.,14.,.005)
    imu=[]
    for index,(sensor,s) in enumerate((('base','B'),('platform','P'))):
        times=EPOCH+np.rint(t*1e9).astype(np.int64)+500_000*index
        q=Rotation.from_matrix(cal[f'C_{s}_I{s}']).as_quat()
        bias=cal['biases']['gyro_bias_'+s]
        for stamp in times:
            imu.append(dict(sensor=sensor,receipt_ns=stamp,receiver_ros_ns=stamp,header_ns=stamp-100_000,
                orientation_xyzw=q,gyro_rad_s=bias,orientation_covariance=[0.],angular_velocity_covariance=[0.]))
    clock=EPOCH+np.arange(20_000_000,14_000_000_000,20_000_000,dtype=np.int64)
    rows=[dict(now_ns=t,uart_cycle_sequence=i,actual_positions_steps=[1000]*6,
               per_axis_rx_done_monotonic_ns=[t-2_000_000]*6,fault_codes=[0]*6) for i,t in enumerate(clock)]
    obs={name:DualGyro51(cal,geo,Settings51(accel_weight=0.,fixed_fk_steps=steps))
         for name,steps in [('correlated',1.),('white_only',0.)]}
    times=clock[9:]+1_000_000
    traces=replay(imu,rows,times,Rotation.from_matrix(cal['C_B_IB']).as_quat(),obs)
    final={key:dict(yaw_std_deg=np.rad2deg(np.sqrt(f.P[8,8])),min_cov_eigenvalue=np.linalg.eigvalsh(f.P).min(),
                    valid=sum(r['valid'] for r in traces[key]),p_z_std_mm=1000*np.sqrt(f.P[2,2])) for key,f in obs.items()}
    C=obs['correlated'].P[12:,12:]
    np.testing.assert_allclose(C,np.eye(6)*.000025**2,rtol=0,atol=1e-18)
    assert final['correlated']['yaw_std_deg']>final['white_only']['yaw_std_deg']
    assert all(v['min_cov_eigenvalue']>0 and v['valid']==len(times) for v in final.values())
    return dict(hardware_write_count=0,fk_pose_jacobian_max=max(pose_errors),
                fk_geometry_jacobian_max=max(geometry_errors),identical_anchor_queries=len(times),
                final_covariance=final,fixed_covariance_preserved=True)


def test_repeated_fk_does_not_relearn_fixed_uncertainty():
    check()


if __name__=='__main__':
    a=ArgumentParser(description=__doc__)
    a.add_argument('--out',type=Path,required=True)
    out=a.parse_args().out
    report=check()
    print(json.dumps(report,indent=2))
    with out.open('x') as f:
        json.dump(report,f,indent=2)
