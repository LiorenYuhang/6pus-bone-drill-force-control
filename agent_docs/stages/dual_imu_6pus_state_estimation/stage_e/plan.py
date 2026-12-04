"""Stage E outer adapter; native attitude/PID/transport are retained."""
from core import *
from run_real import StageDPlan
from pus6_force_control.z_position_motion import slider_to_steps

class StageEPlan(StageDPlan):
    supports_runout=True
    runout_timeout_s=6.
    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs)
        old=self.governor;self.governor=CoordinatedReference(self.initial_q,self.kinematics,old.vmax,old.amax)
        self.governor.low=old.low.copy();self.governor.high=old.high.copy();self.runout_complete=False;self.stop_path=None
        self.runout_metadata=None
    def target(self,phase,elapsed_s):
        if phase=='runout':
            sample=self.source.snapshot(self.clock())
            if self.stop_path is None:
                self.runout_start_ns=self.last_target_clock;self.stop_path=TaskSpaceStop(self.governor)
                p,R=self.stop_path.endpoint
                self.runout_metadata=serializable(dict(incoming_pose=self.last_pose,incoming_reference_velocity_m_s=self.governor.v,
                    locked_stop_pose_m_rad=np.r_[p,Rotation.from_matrix(R).as_euler('xyz')],duration_s=self.stop_path.duration,
                    endpoint_semantics='reachable stop from current accepted pose/twist, no pursuit of old far-away raw target, no HOME'))
            now=self.clock();dt=(now-self.last_target_clock)*1e-9;elapsed=(now-self.runout_start_ns)*1e-9
            d=self.stop_path.update(elapsed,dt);pose=d['coordinated_pose'];q=d['q']
            self.runout_complete=elapsed>=self.stop_path.duration+.02 and max(abs(d['qd']))<=self.settings.velocity_tolerance_m_s
            self.last_target_clock=now;self.last_pose=pose.copy();self.last_q=q.copy();self.target_checks+=1
            self.target_request=dict(ns=now,phase=phase,phase_elapsed_s=elapsed_s,requested_pose_m_rad=pose.tolist(),target_reachable=True)
            self.control_diagnostics=serializable(dict(status=phase,imu=sample,stage_d_mode='runout',stage_e_mode='runout',stage_d_elapsed_s=elapsed_s,
                reference_velocity_m_s=d['qd'],reference_acceleration_m_s2=d['qdd'],reference_governor=d['policy'],runout_complete=self.runout_complete,runout=self.runout_metadata))
            return pose,q
        if phase not in ('initial_hold','final_hold'):
            packet=getattr(self.source,'latest',None) or getattr(self.source,'packet',None)
            actual=None if packet is None else packet.get('actuation')
            if actual is None:raise RuntimeError('causal measured six-axis position/velocity/acceleration unavailable')
            self.governor.observe(dict(actual,live_clock=self.source.kind.startswith('ROS_')))
        pose,q=super().target(phase,elapsed_s)
        self.control_diagnostics['stage_e_mode']=self.control_diagnostics['stage_d_mode']
        if phase not in ('initial_hold','final_hold'):
            d=self.governor.last_result
            self.control_diagnostics.update(coordinated_pose_m_rad=d['coordinated_pose'].tolist(),
                coordinated_progress=dict(rotation=d['rotation_progress'],translation=d['translation_progress'],coast=d['coast_scale'],common_xyz=d['common_xyz_progress']),
                task_reference_attitude_lag_rad=d['requested_rotation_error_rad'].tolist(),actual_actuator_state=self.governor.actual,
                actual_workspace_prediction_m=d['actual_workspace_prediction_m'].tolist(),coordinate_solver_iterations=d['solver_iterations'],
                coordinate_solver_candidate_evaluations=d['solver_candidate_evaluations'],coordinate_solver_feasible_fallback=d['solver_feasible_fallback'],
                coordinate_solver_fast_exact_target=d['exact_feasible_full_target'])
        elif phase=='final_hold':
            self.control_diagnostics.update(reference_velocity_m_s=self.governor.v.tolist(),runout=self.runout_metadata)
        return pose,q
    def summary(self):
        d=super().summary();d.update(trajectory='stage_e_coordinated_six_dof',full_controller='retained legacy attitude + dual IMU geometry_gyro + XYZ PD + pre-IK coordinated task reference',
            baseline_controller='same continuous legacy attitude + coordinated pre-IK reference',position_reference_mode='coordinated task pose before exact IK, no post-IK leg shaping',
            reference_policy='lexicographic attitude progress, common XYZ progress and common coast scale, exact nonlinear six-axis v/a/stroke constraints',
            supports_runout=True,runout=self.runout_metadata,final_hold_criteria='unchanged 4s continuous, original 20s timeout starts only after runout')
        d['phase_schedule']=[*d['phase_schedule'][:-1],['runout',None],d['phase_schedule'][-1]]
        d['target_constraint']='coordinated task progress before exact IK; accepted target within original limits; no independent joint clipping'
        d['final_hold_reference']='locked reachable task stop endpoint after smooth runout; no HOME'
        return d
    def console_plan(self):return 'STAGE_E source='+self.source.kind+' coordinated task reference; original PID/UART/limits; no HOME\nINITIAL_POSITIONS_STEPS: '+str(slider_to_steps(self.initial_q,self.geometry).tolist())
