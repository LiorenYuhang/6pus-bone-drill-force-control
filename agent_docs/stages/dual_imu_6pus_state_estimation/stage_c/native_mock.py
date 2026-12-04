"""Mock-only Parent reference adapter; no hardware option is exposed.

Latest FK feedback is read off-thread; no new I/O/estimation in UART Child.
This verifies the existing interface, not physical force-controller performance.
"""
import argparse,threading,time
from functools import partial
from reuse_c import *
from control import *
from simulation import disturbance
sys.path.insert(0,str(HERE.parent/'dynamic_experiments'))
from m1_native import DualImuPlan,DualImuMotionConfig,SyntheticImuSource,load_attitude_parameters,run,slider_to_steps
from tracking_tail import TrackingTail

class FeedbackView:
    def __init__(self,path):
        self.tail=TrackingTail(path,from_start=True);self.latest=None;self.stop=threading.Event();self.error=None
        self.baseline=Analytical6PusKinematicsBaseline();self.thread=threading.Thread(target=self.work,daemon=True);self.thread.start()
    def work(self):
        try:
            while not self.stop.wait(.02):
                for row in self.tail.poll():
                    if row.get('actual_pose_m_rad') is None:continue
                    pose=np.array(row['actual_pose_m_rad']);q=np.array(self.baseline.kin.geometry_config.operating_home_stroke_m)+(np.array(row['actual_positions_steps'])-1000)*25e-6
                    J,_=self.baseline.compute_constraint_jacobian(q,pose);v=np.linalg.solve(J,np.array(row['pid']['joint_velocity_m_s']))
                    self.latest=UnifiedState(int(row['ns']),time.monotonic_ns(),pose[:3],Rotation.from_euler('xyz',pose[3:]).as_matrix(),v[:3],v[3:],quality='normal',source='native_mock_existing_feedback')
        except Exception as exc:self.error=repr(exc)
    def close(self):self.stop.set();self.thread.join(timeout=2.)

class MockPlan(DualImuPlan):
    def __init__(self,*args,feedback,**kwargs):
        super().__init__(*args,**kwargs);self.feedback=feedback;self.governor=ReferenceGovernor(self.initial_q,self.kinematics);self.task_controller=TaskPD();self.mock_references=0
    def target(self,phase,elapsed_s):
        sample=self.source.snapshot(self.clock());p=self.initial_pose[:3].copy();R=Rotation.from_euler('xyz',self.initial_pose[3:]).as_matrix()
        if self.feedback.error:raise RuntimeError(self.feedback.error)
        if phase=='stabilize' and self.feedback.latest is not None:
            pb,Rb,vb,wb,_=disturbance(elapsed_s,.25)
            base=BaseReference(self.clock(),Rb,pb,vb,Rb.T@wb,'external_reference')
            p,R=self.task_controller.reference(p,R,base,self.feedback.latest);self.mock_references+=1
        governed=self.governor.update(p,R,.020);q=governed['q']
        f=self.kinematics.forward_kinematics_with_metrics(q);pose=np.asarray(f.pose)
        self.target_checks+=1;self.last_pose=pose.copy();self.target_request=dict(ns=self.clock(),phase=phase,phase_elapsed_s=elapsed_s,requested_pose_m_rad=pose.tolist(),target_reachable=True)
        self.control_diagnostics=dict(status=phase,imu=sample,stage_c_mock_only=True,world_base_source='analytic simulated disturbance',reference_saturated=governed['saturated'])
        return pose,q
    def summary(self):
        d=super().summary();d.update(stage_c=True,mode='MOCK_ONLY',trajectory='stage_c_six_dof_reference_adapter',
            axes=['x','y','z','roll','pitch','yaw'],attitude_parameters='inherited controller not called by Stage C target()',
            translation_reference='synthetic world target converted to relative XYZ, then task-space PD',
            final_hold_reference='captured initial pose, Mock only',
            controller='task-space feedforward + PD reference correction + actuator reference governor',closed_loop_reference_count=self.mock_references);return d

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--out',required=True,type=Path);a=p.parse_args();a.out.mkdir(parents=True,exist_ok=False)
    view=FeedbackView(a.out/'tracking.jsonl')
    try:
        config=dict(epoch=int(time.time()),hardware_mode='mock',output_dir=str(a.out.resolve()),execute=True,dry_run=False,hardware_write_enabled=True,
            is_hardware_qualified=True,control_mode='force',maintenance_only=True,force_fault_recovery='position_reanchor',max_force_handover_displacement_steps=6,
            mock_initial_positions=[1000]*6,experiment_hold_velocity='encoder_cell_velocity_interval_v1')
        report=run(config,DualImuMotionConfig(hold_seconds=.1,settle_seconds=.1,settle_timeout_s=10.),source=SyntheticImuSource(4.),
            parameters=load_attitude_parameters(ROOT/'bone_ws/src/pus6_force_control/config/mode3_dual_imu.yaml'),axes=('roll','pitch','yaw'),duration=4.,plan_factory=partial(MockPlan,feedback=view))
        save(a.out/'stage_c_mock_report.json',report)
        assert report['hardware_write_count']==0 and report['all_mode0_exit_confirmed'] and report['outcome']=='motion_complete'
        assert report['plan']['closed_loop_reference_count']>0
    finally:view.close()
