"""Stage A reference adapter: native Parent -> Child PID -> UART, unchanged.

Explicit --hardware starts this task's existing control path. Default is Mock.
No direct motor command generation or protocol/PID changes here.
"""
import argparse,json,sys,time,subprocess,signal,os
from pathlib import Path
from functools import partial
import numpy as np
HERE=Path(__file__).resolve().parent;ROOT=HERE.parents[3]
sys.path.insert(0,str(HERE.parent/'dynamic_experiments'))
from m1_native import DualImuPlan,DualImuMotionConfig,RosDualImuSource,SyntheticImuSource,load_attitude_parameters,run,slider_to_steps,CheckedSource
from trajectory import SPEC,offset,predict,validate_spec
from common import save,json_value


class CalibrationPlan(DualImuPlan):
    def __init__(self,*args,spec=SPEC,output=None,**kwargs):
        started=time.monotonic_ns()
        super().__init__(*args,**kwargs);self.spec=spec
        # The native scheduler starts BEFORE this factory is called. Full
        # prediction/Jacobians/CSV here starved the first reference in real run
        # A_real_20261127_193432. Keep ONLY a lightweight existing-IK bound check.
        # Full 200Hz prediction is already planned offline and recomputed AFTER
        # native exit; every actual target retains the native device-limit check.
        bounds=[]
        for t in np.arange(0.,spec['duration_s']+.05,.1):
            pose=self.initial_pose+offset(t,spec)
            q=self.initial_q+np.asarray(self.kinematics.inverse_kinematics(pose))-self.ik_start
            bounds.append(slider_to_steps(q,self.geometry))
        bounds=np.asarray(bounds)
        if not np.isfinite(bounds).all() or np.any(bounds<self.target_min_steps) or np.any(bounds>self.target_max_steps):raise ValueError('calibration IK outside existing device/native limits')
        self.prediction=dict(raw_min_steps=bounds.min(0).tolist(),raw_max_steps=bounds.max(0).tolist(),
            method='startup 0.1s sampled existing IK + exact online check per reference; full offline nominal plan separately saved',
            full_derivative_prediction_deferred_until_native_closed=True)
        self.construction_ns=time.monotonic_ns()-started
    def target(self,phase,elapsed_s):
        sample=self.source.snapshot(self.clock());pose=self.initial_pose.copy()
        if phase=='stabilize':pose+=offset(elapsed_s,self.spec)
        # Native initial/final holds, no world stabilization and no HOME.
        q=self.initial_q+np.asarray(self.kinematics.inverse_kinematics(pose))-self.ik_start
        steps=slider_to_steps(q,self.geometry)
        if not np.isfinite(steps).all() or np.any(steps<self.target_min_steps) or np.any(steps>self.target_max_steps):raise ValueError('calibration reference outside existing workspace')
        self.target_checks+=1;self.last_pose=pose.copy()
        self.target_request=dict(ns=self.clock(),phase=phase,phase_elapsed_s=elapsed_s,requested_pose_m_rad=pose.tolist(),target_reachable=True)
        self.control_diagnostics=dict(status=phase,imu=sample,calibration_stage='A',m1_trial='CAL-A-6DOF' if any(self.spec['amplitudes_m_rad']) else 'CAL-A-STATIC',m1_trial_elapsed_s=elapsed_s,
            calibration_spec=self.spec,outer_attitude_observer='disabled: explicit six-DOF mechanical reference, native inner PID unchanged')
        return pose,q
    def summary(self):
        d=super().summary();d.update(trajectory='six_dof_stage_A_calibration',spec=self.spec,prediction=self.prediction,
            adapter_construction_ns=self.construction_ns,
            translation_reference='captured measured FK plus smooth multisine XYZ',rotation_reference='captured FK plus distinct-frequency smooth RPY',
            final_hold_reference='captured start, no HOME',world_stabilization=False)
        return d


def main():
    p=argparse.ArgumentParser();p.add_argument('--hardware',action='store_true');p.add_argument('--out',required=True,type=Path);p.add_argument('--spec',type=Path);p.add_argument('--mock-seconds',type=float);p.add_argument('--static-hold-seconds',type=float);a=p.parse_args()
    if a.hardware and a.mock_seconds:p.error('mock duration cannot be used on hardware')
    spec=json.loads(a.spec.read_text()) if a.spec else dict(SPEC)
    if a.mock_seconds:spec=dict(spec,duration_s=a.mock_seconds,hold_s=.2,ramp_s=.3,amplitudes_m_rad=[.0001]*3+[.001]*3)
    if a.static_hold_seconds:
        if a.static_hold_seconds<2:p.error('static hold must be at least two seconds')
        spec=dict(spec,duration_s=a.static_hold_seconds,hold_s=.2,ramp_s=.3,amplitudes_m_rad=[0.]*6)
    validate_spec(spec)
    if a.hardware and a.spec is None:p.error('hardware requires the specific reviewed trajectory JSON')
    out=a.out.resolve();out.mkdir(parents=True,exist_ok=False);control=out/'control';control.mkdir();source=collector=log=None
    params=load_attitude_parameters(ROOT/'bone_ws/src/pus6_force_control/config/mode3_dual_imu.yaml');duration=spec['duration_s'];report=None
    try:
        if a.hardware:
            if subprocess.run(['fuser','-s','/dev/ttyUSB0'],capture_output=True).returncode!=1:raise RuntimeError('motor UART occupied or unknown: no second owner')
            source=RosDualImuSource(params,start_imus=True,output_dir=out)
        else:source=SyntheticImuSource(duration)
        log=(out/'collector.log').open('x');env=dict(os.environ)
        if not a.hardware:env['ROS_DOMAIN_ID']='224'
        collector=subprocess.Popen([sys.executable,str(HERE.parent/'dynamic_experiments/collect_dynamic.py'),'--ros-args','-p','experiment:='+('CAL_A_STATIC' if a.static_hold_seconds else 'CAL_A_6DOF'),'-p','data_source:='+('hardware' if a.hardware else 'mock'),'-p',f'duration_s:={duration+60.}', '-p','output_root:='+str(out/'raw'),'-p','tracking_path:='+str(control/'tracking.jsonl'),'-p','tracking_from_start:=true'],stdout=log,stderr=subprocess.STDOUT,env=env)
        deadline=time.monotonic()+10
        while not list((out/'raw').glob('*/metadata.json')):
            if collector.poll() is not None or time.monotonic()>deadline:raise RuntimeError('collector failed before motor owner startup')
            time.sleep(.05)
        config=dict(realtime_diagnostics=True,epoch=int(time.time()),hardware_mode='active' if a.hardware else 'mock',port='/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0',baudrate=921600,output_dir=str(control),report_filename='dual_imu_report.json',execute=True,dry_run=False,hardware_write_enabled=True,is_hardware_qualified=True,control_mode='force',maintenance_only=True,force_fault_recovery='position_reanchor',max_force_handover_displacement_steps=6,mock_initial_positions=[1000]*6)
        config['experiment_hold_velocity']='encoder_cell_velocity_interval_v1'
        if a.static_hold_seconds:
            config['static_hold_max_displacement_steps']=DualImuMotionConfig().tolerance_steps
        save(out/'run_request.json',dict(hardware=a.hardware,static_hold_s=a.static_hold_seconds,
            trajectory_spec=spec,spec_path=str(a.spec.resolve()) if a.spec else None,
            static_max_displacement_steps=config.get('static_hold_max_displacement_steps')))
        report=run(config,DualImuMotionConfig(),source=CheckedSource(source,collector,out/'imu_snapshot_events.jsonl'),parameters=params,axes=('roll','pitch','yaw'),duration=duration,plan_factory=partial(CalibrationPlan,spec=spec,output=out))
        save(out/'experiment_report.json',report)
    finally:
        if collector and collector.poll() is None:
            time.sleep(1.);collector.send_signal(signal.SIGINT)
            try:collector.wait(timeout=10.)
            except subprocess.TimeoutExpired:collector.terminate();collector.wait(timeout=3.)
        if source:source.close()
        if log:log.close()
    # Never perform this CPU/file-I/O workload while a native owner is alive.
    if report and report.get('plan'):
        prediction,table=predict(report['plan']['initial_steps'],spec)
        save(out/'actual_start_prediction.json',prediction)
        np.savetxt(out/'actual_start_reference.csv',table,delimiter=',')
    return 0 if report and report.get('outcome')=='motion_complete' and report.get('all_mode0_exit_confirmed') else 2


if __name__=='__main__':raise SystemExit(main())
