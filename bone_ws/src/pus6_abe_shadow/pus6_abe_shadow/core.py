"""Run the preserved estimators on a shared causal input stream."""
from collections import Counter
from pathlib import Path
import sys

import numpy as np


METHODS = ('A','B','E')
KINEMATIC_MODEL = 'bone_ws/src/pus6_kinematics/config/6pus_geometry.yaml'
CALIBRATION = ('results/dual_imu_6pus_state_estimation/extrinsic_calibration/'
               'dual_imu_extrinsics_20261128_01.json')
STAGES = 'agent_docs/stages/dual_imu_6pus_state_estimation'
STATE_ORDER = ('p_bp_m', 'v_bp_m_s', 'left_rotation_rad', 'effective_accel_bias_m_s2', 'fixed_q_m')


def load_frozen_models(repo_root):
    """Use the research checkout in place, with no second algorithm copy."""
    root = Path(repo_root).resolve()
    stage = root / STAGES
    names = ('dual_gyro_attitude_feedback','dual_gyro_v5','dual_gyro_v5_1',
             'closure_error_study_20261204','velocity_constraint_study_20261204')
    needed = [stage/n for n in names]
    for path in needed:
        if not path.is_dir():
            raise FileNotFoundError(path)
        if str(path) not in sys.path:
            sys.path.insert(0,str(path))
    return root


def make_models(calibration, geometry):
    from candidate import CandidateSettings, ClosureFusion
    from filter51 import DualGyro51, Settings51
    from motion_weighted import MotionWeightedEndpoint

    return dict(
        A=DualGyro51(calibration,geometry,Settings51()),
        B=ClosureFusion(calibration,geometry,CandidateSettings(joint_velocity=False)),
        E=MotionWeightedEndpoint(calibration,geometry,
            CandidateSettings(joint_velocity=False,adaptive=False),high_gain=.8),
    )


def available(row, key):
    value=row[key][0]
    return value is not None and np.isfinite(value) and value>=0


def finite_vector(value, size):
    a = np.asarray(value, dtype=float)
    return a.shape == (size,) and np.isfinite(a).all()


class Shadow:
    def __init__(self, calibration, geometry, base_reference=None, platform_reference=None):
        from feedback import stamp_from_ros

        self.models=make_models(calibration,geometry)
        self.stamp_from_ros=stamp_from_ros
        self.counts=Counter()
        self.last_event_ns=-1
        self.last_joint=None
        self.last_joint_accepted=None
        self.last_imu={}
        self.latest_innovation={}
        self.base_reference=base_reference
        self.platform_reference=platform_reference
        self.first_state={}

    def event(self, kind, row):
        # Record arrival order. A late replay event cannot update any branch.
        self.counts[kind]+=1
        now=row['now_ns'] if kind=='joint' else row['receipt_ns']
        if now<self.last_event_ns:
            self.counts['nonmonotonic_event']+=1
            return
        self.last_event_ns=now
        if kind=='imu':
            self.imu(row)
        elif kind=='joint':
            self.joint(row)
        elif kind=='feedback_fault':
            self.latest_innovation.clear()
            self.last_joint_accepted=None
            for observer in self.models.values():
                observer.invalidate(row['reason'])
        elif kind=='gyro_bias':
            for observer in self.models.values():
                observer.set_quiet_gyro_bias(row['values'])
        else:
            raise ValueError(f'Unknown Shadow event {kind!r}')

    def imu(self, row):
        side = 'B' if row['sensor']=='base' else 'P'
        try:
            source=self.stamp_from_ros(row['header_ns'],row['receiver_ros_ns'],row['receipt_ns'])
        except ValueError:
            self.counts[f'imu_{side}_bad_clock']+=1
            for model in self.models.values():
                model.invalidate_imu(side,'invalid_imu_measurement_or_stamp')
            return
        g,f,q = row['gyro_rad_s'],row['acceleration_m_s2'],row['orientation_xyzw']
        gyro_good=available(row,'angular_velocity_covariance') and finite_vector(g,3)
        accel_good=available(row,'linear_acceleration_covariance') and finite_vector(f,3)
        quat_good=available(row,'orientation_covariance') and finite_vector(q,4) and np.linalg.norm(q)>1e-10
        if not gyro_good:
            self.counts[f'imu_{side}_missing_gyro']+=1
        if quat_good:
            self.last_imu[side]=dict(source_ns=source,orientation_xyzw=q)
        for model in self.models.values():
            try:
                model.imu(side,row['receipt_ns'],row['header_ns'],source,g if gyro_good else None,
                          q if side=='B' and quat_good else None)
            except ValueError:
                model.invalidate_imu(side,'invalid_imu_measurement_or_stamp')
            if accel_good:
                model.observe_accel(side,source,f)
        if self.base_reference is None and self.models['A'].base_q is not None:
            self.base_reference=self.models['A'].base_q[1].copy()
        if self.platform_reference is None and quat_good and side=='P':
            self.platform_reference=np.asarray(q).copy()

    def joint(self,row):
        self.last_joint=row
        accepted=True
        for name,model in self.models.items():
            model.joint(row['now_ns'],row['uart_cycle_sequence'],row['actual_positions_steps'],
                        row['per_axis_rx_done_monotonic_ns'],row['fault_codes'])
            if model.rotation is None:
                self.latest_innovation.pop(name,None)
                accepted=False
                continue
            if name not in self.first_state:
                self.first_state[name]=(model.state_ns,model.p.copy(),model.v.copy(),model.rotation.copy())
            info=model.anchor_info or {}
            self.latest_innovation[name]=dict(anchor_ns=model.anchor['stamp'],
                innovation_p_m=None if info.get('innovation') is None else info['innovation'][:3],
                innovation_theta_rad=None if info.get('innovation') is None else info['innovation'][3:6],
                jump_rad=info.get('jump'))
        if accepted:
            self.counts['joint_common_anchor']+=1
            self.last_joint_accepted=row

    def snapshot(self, now, record_covariance=False):
        branches={}
        for name,model in self.models.items():
            estimate=model.estimate(now,self.base_reference)
            if estimate['valid']:
                anchor=model.anchor
                estimate.update(covariance_ns=model.state_ns,
                    state_std=np.sqrt(np.diag(model.P)),
                    innovation=self.latest_innovation.get(name),
                    fk_q_m=anchor['q'], fk_v_m_s=anchor['v'], fk_omega_rad_s=anchor['omega'],
                    encoder_rx_ns=anchor['axis_rx_ns'], fk_condition=anchor['condition'],
                    accel_weight=model.inputs(now)[2],
                    relative_omega_rad_s=np.asarray(estimate['r_bp'])@model.gyros['P'][1]-model.gyros['B'][1])
                if record_covariance:
                    estimate['state_covariance']=model.P.copy()
            branches[name]=estimate
        return dict(schema=1, query_ns=now, branches=branches,
            common_valid=all(out['valid'] for out in branches.values()),
            base_reference_q=self.base_reference, platform_reference_q=self.platform_reference,
            counts=dict(self.counts), hardware_write_count=0)
