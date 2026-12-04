"""Exact open-loop aliases and finite-difference checks for 6PUS error propagation."""
from argparse import ArgumentParser
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

import evaluate_formal_disturbance as v1
from scenarios import calibration, GEOMETRY_PATH, STEP
from v5_filter import Settings
from v5_replay import make_estimator


def demonstrate():
    cal, geo = calibration()
    baseline = make_estimator('V3',cal,geo,Settings()).geometry.baseline
    kin = baseline.kin
    pose = np.array([0.,0.,kin.nominal_height,0.,0.,0.])
    second = pose.copy()
    second[5] = np.deg2rad(.7)
    q1,q2 = (np.asarray(kin.inverse_kinematics(p)) for p in (pose,second))
    bias = (q1-q2)/STEP
    # Static specific force in body coordinates is unchanged by yaw.
    P1,P2 = (Rotation.from_euler('xyz',p[3:]) for p in (pose,second))
    gravity = np.array([0.,0.,9.80665])
    cal_p = Rotation.from_matrix(cal['C_P_IP'])
    a1,a2 = ((p*cal_p).inv().apply(gravity) for p in (P1,P2))
    # A corresponding arbitrary constant yaw in the platform attitude service
    # makes its quaternion channel identical as well.
    q_sensor_alias = Rotation.from_euler('z',-.7,degrees=True)*P2*cal_p
    q_sensor_difference = (q_sensor_alias*(P1*cal_p).inv()).magnitude()
    J,Jn = baseline.compute_constraint_jacobian(q1,pose)
    unit = np.eye(6)
    numerical = []
    for k in range(6):
        step = unit[k]*(.000001 if k<3 else .00001)
        plus = np.array(kin.inverse_kinematics(pose+step))
        minus = np.array(kin.inverse_kinematics(pose-step))
        numerical.append((plus-minus)/(2*step[k]))
    np.testing.assert_allclose(np.array(numerical).T,J,atol=2e-10,rtol=5e-7)
    np.testing.assert_allclose(a1,a2,atol=5e-15,rtol=0)
    np.testing.assert_allclose(q1,q2+bias*STEP,atol=1e-15,rtol=0)
    assert q_sensor_difference<5e-15
    return dict(hardware_write_count=0, static_pose_yaw_separation_deg=.7, joint_zero_alias_steps=bias,
                observed_raw_encoder_difference_steps=(q1-q2-bias*STEP)/STEP,
                observed_platform_acceleration_difference_m_s2=a1-a2,
                observed_platform_quaternion_difference_rad=q_sensor_difference,
                gyro_difference_rad_s=[0.]*3,fk_condition_at_home=np.linalg.cond(Jn),
                fk_jacobian_max_numeric_difference=np.max(abs(np.array(numerical).T-J)),
                model=str(GEOMETRY_PATH))


if __name__=='__main__':
    p=ArgumentParser(description=__doc__)
    p.add_argument('--out',type=Path,required=True)
    a=p.parse_args()
    with a.out.open('x') as f:
        f.write(json.dumps(v1.clean(demonstrate()),indent=2,allow_nan=False)+'\n')
