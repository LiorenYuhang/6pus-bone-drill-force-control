"""Stage D real-hardware outer reference adapter. UART/PID remain native.

One native control instance. No restart, HOME, direct UART command, or driver duplication.
"""
import argparse,json,os,signal,subprocess,sys,threading,time
from datetime import datetime
from functools import partial
from pathlib import Path
from live_core import *
from control import TaskPD,BaseReference,compose_world
from control_adapter import BrakingReferenceGovernor,IncrementalTranslation,TranslationHandover
sys.path.insert(0,str(HERE.parent/'dynamic_experiments'))
from m1_native import DualImuPlan,DualImuMotionConfig,RosDualImuSource,load_attitude_parameters,run,CheckedSource,slider_to_steps
from tracking_tail import TrackingTail

class LiveSource:
    kind='ROS_H30_DUAL_IMU_STAGE_D'
    def __init__(self,source,collector,estimator,parameters):
        from std_msgs.msg import String
        from rclpy.qos import QoSProfile,ReliabilityPolicy
        self.original=source;self.checked=CheckedSource(source,collector);self.collector=collector;self.estimator=estimator
        self.latest=None;self.error=None;self.timeout_ns=round(min(parameters['max_base_imu_age_s'],parameters['max_platform_imu_age_s'])*1e9)
        self.sub=source.node.create_subscription(String,'/pus6/stage_d/task_state',self.receive,QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT))
    def receive(self,msg):
        try:
            p=json.loads(msg.data)
            if p.get('error'):self.error=p['error']
            else:self.latest=p
        except Exception as exc:self.error=repr(exc)
    def snapshot(self,now):
        if self.estimator.poll() is not None:raise RuntimeError('read-only estimator process exited')
        return self.checked.snapshot(now)
    def task(self):
        if self.error:raise RuntimeError('state estimator: '+self.error)
        p=self.latest;now=time.monotonic_ns()
        if p is None:raise RuntimeError('six-axis mechanical state not initialized')
        stamps=[p['state_stamp_ns'],p['base']['stamp_ns'],p['base_quaternion_stamp_ns']]
        if any(not 0<=now-t<=self.timeout_ns for t in stamps):raise RuntimeError('state or Base disturbance exceeds existing 100ms IMU freshness interval')
        u=relative_from_packet(p)
        if u.quality in (StateQuality.MISSING_PROPAGATION,StateQuality.FAILED):raise RuntimeError('mechanical feedback unavailable')
        b=p['base'];base=BaseReference(b['stamp_ns'],np.asarray(b['R_WB']),np.asarray(b['p_WB']),np.asarray(b['v_WB']),np.asarray(b['omega_B']),'band_limited')
        return p,u,base

class StageDPlan(DualImuPlan):
    translation_origin_factory=IncrementalTranslation
    use_coordinated_pose=False
    def __init__(self,*args,baseline_s=8.,**kwargs):
        super().__init__(*args,**kwargs);self.baseline_s=baseline_s;self.outer=TaskPD();self.governor=BrakingReferenceGovernor(self.initial_q,self.kinematics)
        self.governor.low=np.maximum(self.governor.low,np.asarray(self.geometry.operating_home_stroke_m)+(self.target_min_steps-np.asarray(self.geometry.operating_home_raw_steps))*self.geometry.meters_per_step)
        self.governor.high=np.minimum(self.governor.high,np.asarray(self.geometry.operating_home_stroke_m)+(self.target_max_steps-np.asarray(self.geometry.operating_home_raw_steps))*self.geometry.meters_per_step)
        self.world_target_p=self.initial_pose[:3].copy();self.world_target_R=Rotation.from_euler('xyz',self.initial_pose[3:]).as_matrix()
        self.last_target_clock=None;self.full_cycles=0;self.baseline_cycles=0
        self.rest_acceleration={};self.translation_origin=None;self.handover=None
    def target(self,phase,elapsed_s):
        now=self.clock();sample=self.source.snapshot(now);packet=None;requested=None;extra={}
        if phase=='initial_hold':
            self.controller.last_ns=sample['sample_ns'];pose=self.initial_pose.copy();q=self.initial_q.copy();mode='initial_hold'
            # This already-existing pre-prompt hold is stationary. Measure the DC
            # input used by the translation filter; never alter sensor calibration.
            pending=getattr(self.source,'latest',None) or getattr(self.source,'packet',None)
            if pending is not None and 'a_W' in pending['base']:
                b=pending['base'];a=np.asarray(b['a_W'],float)
                if a.shape==(3,) and np.isfinite(a).all():self.rest_acceleration[b['stamp_ns']]=a
        elif phase=='final_hold':
            pose=self.last_pose.copy();q=self.last_q.copy();mode='final_hold'
        else:
            mode='legacy_attitude' if elapsed_s<self.baseline_s else 'six_dof'
            packet,u,base=self.source.task()
            now=self.clock()
            # Preserve the SAME legacy attitude loop, including its LESO states,
            # on both sides of XYZ enable. Do not hot-swap an FK-based R controller.
            legacy_pose,legacy=self.controller.update(sample)
            requested_R=Rotation.from_euler('xyz',legacy_pose[3:]).as_matrix();extra['legacy']=legacy
            if mode=='legacy_attitude':
                requested_p=legacy_pose[:3];self.baseline_cycles+=1
            else:
                if self.translation_origin is None:
                    if not self.rest_acceleration:raise RuntimeError('initial-hold translation DC reference unavailable')
                    a_ref=np.mean(list(self.rest_acceleration.values()),axis=0)
                    self.translation_origin=self.translation_origin_factory(packet['base'],a_ref)
                    base=self.translation_origin.get(packet['base'])
                    self.world_target_p=base.p_WB+base.R_WB@u.r_BP_m
                    self.translation_enable_ns=now
                else:base=self.translation_origin.get(packet['base'])
                task_p,task_R=self.outer.reference(self.world_target_p,self.world_target_R,base,u)
                if self.handover is None:self.handover=TranslationHandover(self.last_pose[:3],task_p,now)
                requested_p=self.handover.apply(task_p,now);self.full_cycles+=1
                extra.update(task_pd_p_m=task_p.tolist(),task_pd_R_shadow=task_R.tolist(),
                    translation_enable_ns=self.translation_enable_ns,handover_offset_m=self.handover.offset.tolist(),
                    translation_handover_complete=now-self.translation_enable_ns>=round(self.handover.duration*1e9),
                    initial_hold_acceleration_W_m_s2=self.translation_origin.reference.tolist())
            requested=np.r_[requested_p,Rotation.from_matrix(requested_R).as_euler('xyz')]
            dt=.020 if self.last_target_clock is None else (now-self.last_target_clock)*1e-9
            governed=self.governor.update(requested_p,requested_R,dt);q=governed['q']
            if self.use_coordinated_pose:
                # The coordinated governor has already evaluated exact IK of
                # this accepted task pose. Actual feedback FK remains separate.
                pose=np.asarray(governed['coordinated_pose']).copy()
            else:
                fk=self.kinematics.forward_kinematics_with_metrics(q)
                if not fk.converged:raise ValueError('governed reference FK failed')
                pose=np.asarray(fk.pose)
            steps=slider_to_steps(q,self.geometry)
            if np.any(steps<self.target_min_steps) or np.any(steps>self.target_max_steps):raise ValueError('Stage D reference exceeds native/device position bounds')
            extra.update(reference_saturated=governed['saturated'],requested_q_m=governed['requested_q'].tolist(),reference_velocity_m_s=governed['qd'].tolist(),
                reference_acceleration_m_s2=governed['qdd'].tolist(),reference_governor=governed['policy'],
                state_sequence=packet['sequence'],state_stamp_ns=packet['state_stamp_ns'],state_age_ms=(now-packet['state_stamp_ns'])*1e-6,
                relative_p_m=u.r_BP_m.tolist(),relative_v_m_s=u.rdot_BP_m_s.tolist(),relative_R=u.R_BP.tolist(),relative_omega_B_rad_s=u.omega_rel_B_rad_s.tolist(),
                base_raw=packet['base'],base=serializable(dict(stamp_ns=base.stamp_ns,R_WB=base.R_WB,p_WB=base.p_WB,v_WB=base.v_WB,omega_B=base.omega_B)),
                world_estimate=serializable(compose_world(u,base)),desired_world_p_m=self.world_target_p.tolist(),desired_world_R=self.world_target_R.tolist())
        self.last_target_clock=now;self.last_pose=np.array(pose).copy();self.last_q=np.array(q).copy();self.target_checks+=1
        self.target_request=dict(ns=now,phase=phase,phase_elapsed_s=elapsed_s,requested_pose_m_rad=(requested if requested is not None else pose).tolist(),target_reachable=True)
        self.control_diagnostics=dict(status=phase,imu=sample,stage_d_mode=mode,stage_d_elapsed_s=elapsed_s,
            translation_reference='finite_band_Base_IMU_not_absolute_world',**extra)
        return pose,q
    def summary(self):
        d=super().summary();d.update(trajectory='stage_d_live_six_dof',axes=['x','y','z','roll','pitch','yaw'],
            baseline_seconds=self.baseline_s,baseline_controller='continuous PositionLadrcAttitude + braking reference governor',
            full_controller='same legacy attitude + incremental finite-band XYZ feedforward/PD + braking IK reference governor',
            handover='actual-pose world target capture; 1s quintic XYZ offset; attitude/PID/governor velocity never reset',
            translation_dc_reference='measured initial hold, no calibration change',
            full_reference_cycles=self.full_cycles,baseline_reference_cycles=self.baseline_cycles,
            translation_reference='finite_band_Base_IMU; world absolute XYZ unobservable',final_hold_reference='last dispatched six-axis target, no HOME',
            outer_parameters=dict(kp=self.outer.kp,kd_s=self.outer.kd,reference_speed_m_s=self.governor.vmax,reference_acceleration_m_s2=self.governor.amax))
        return d
    def console_plan(self):return 'STAGE_D_ADAPTER v2 source='+self.source.kind+': continuous legacy attitude + bumpless XYZ enable; no HOME\nINITIAL_POSITIONS_STEPS: '+str(slider_to_steps(self.initial_q,self.geometry).tolist())

class OperatorPrompts:
    """Prompt only after a real Child PID/TX row reaches the existing Bridge log."""
    def __init__(self,path):
        self.tail=TrackingTail(path,True);self.done=threading.Event();self.modes=set();self.thread=threading.Thread(target=self.work,daemon=True);self.thread.start()
    def work(self):
        while not self.done.wait(.05):
            for r in self.tail.poll():
                if r.get('source')!='REAL_HARDWARE' or not r.get('tx_end_ns'):continue
                mode=r.get('attitude',{}).get('stage_d_mode')
                if mode=='six_dof' and not r['attitude'].get('translation_handover_complete',False):continue
                if mode in self.modes:continue
                self.modes.add(mode)
                if mode=='legacy_attitude':print('三轴姿态控制已接管：请保持基座静止，等待XYZ补偿接入提示。',flush=True)
                elif mode=='six_dof':print('六自由度主动稳定已启动，请开始手持基座扰动。\n请依次进行短程XYZ平移、三轴旋转及组合扰动，避免甩动；末段按提示停止扰动。',flush=True)
                elif mode=='final_hold':print('动态采集已结束，请停止扰动并保持机构静止，等待原生退出确认。',flush=True)
    def close(self):self.done.set();self.thread.join(timeout=2.)

def main():
    p=argparse.ArgumentParser();p.add_argument('--hardware',action='store_true',required=True);p.add_argument('--out',type=Path,required=True)
    p.add_argument('--duration',type=float,default=25.);p.add_argument('--baseline-seconds',type=float,default=8.)
    p.add_argument('--calibration',type=Path,default=ROOT/'results/dual_imu_6pus_state_estimation/extrinsic_calibration/dual_imu_extrinsics_20261128_01.json');a=p.parse_args()
    if not 20<=a.duration<=30 or not 0<=a.baseline_seconds<=10:p.error('full experiment20..30s; legacy baseline0..10s')
    out=a.out.resolve();out.mkdir(parents=True,exist_ok=False);control=out/'control';control.mkdir();processes=[];logs=[];source=None;prompts=None;report=None
    def spawn(name,args):
        log=(out/(name+'.log')).open('x');logs.append(log);proc=subprocess.Popen(args,stdout=log,stderr=subprocess.STDOUT);processes.append(proc);return proc
    def motor_idle():
        port='/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0'
        if subprocess.run(['fuser','-s',port],capture_output=True).returncode!=1:raise RuntimeError('motor UART unavailable/occupied; no second owner')
    try:
        motor_idle();json.loads(a.calibration.read_text())
        params=load_attitude_parameters(ROOT/'bone_ws/src/pus6_force_control/config/mode3_dual_imu.yaml')
        source=RosDualImuSource(params,start_imus=True,output_dir=out)
        time.sleep(.5)
        if source.node.count_publishers('/pus6/joint_feedback/timed')!=0:raise RuntimeError('existing motor feedback publisher detected; control owner not started')
        estimator=spawn('estimator',[sys.executable,str(HERE/'live_estimator.py'),'--out',str(out/'estimator'),'--calibration',str(a.calibration.resolve())])
        collector=spawn('collector',[sys.executable,str(HERE.parent/'dynamic_experiments/collect_dynamic.py'),'--ros-args','-p','experiment:=Stage_D_real','-p','data_source:=hardware',
            '-p','duration_s:=120.0','-p','output_root:='+str(out/'raw'),'-p','tracking_path:='+str(control/'tracking.jsonl'),'-p','tracking_from_start:=true'])
        live=LiveSource(source,collector,estimator,params);deadline=time.monotonic()+10.
        while not list((out/'raw').glob('*/metadata.json')) or source.node.count_publishers('/pus6/stage_d/task_state')==0:
            if collector.poll() is not None or estimator.poll() is not None or time.monotonic()>deadline:raise RuntimeError('subscriber/estimator startup failed before motor connection')
            time.sleep(.05)
        if source.node.count_publishers('/pus6/stage_d/task_state')!=1:raise RuntimeError('ambiguous estimator publishers')
        motor_idle();prompts=OperatorPrompts(control/'tracking.jsonl')
        save(out/'request.json',dict(calibration_path=str(a.calibration.resolve()),calibration=json.loads(a.calibration.read_text()),
            duration_s=a.duration,baseline_s=a.baseline_seconds,real_hardware=True,world_translation='finite_band_only',automatic_home=False,automatic_retry=False))
        config=dict(epoch=int(time.time()),hardware_mode='active',port='/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0',baudrate=921600,
            realtime_diagnostics=True,output_dir=str(control),execute=True,dry_run=False,hardware_write_enabled=True,is_hardware_qualified=True,
            control_mode='force',maintenance_only=True,force_fault_recovery='position_reanchor',max_force_handover_displacement_steps=6,
            experiment_hold_velocity='encoder_cell_velocity_interval_v1')
        report=run(config,DualImuMotionConfig(),source=live,parameters=params,axes=('roll','pitch','yaw'),duration=a.duration+a.baseline_seconds,
            plan_factory=partial(StageDPlan,baseline_s=a.baseline_seconds))
        save(out/'experiment_report.json',report)
    finally:
        if prompts:prompts.close()
        # Native run() has already performed its one safe exit, never kill its UART Child here.
        for proc in reversed(processes):
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                try:proc.wait(timeout=10.)
                except subprocess.TimeoutExpired:proc.terminate();proc.wait(timeout=3.)
        if source:source.close()
        for log in logs:log.close()
    print('STAGE_D_RESULT',out,flush=True)
    return 0 if report and report['outcome']=='motion_complete' and report['all_mode0_exit_confirmed'] else 2

if __name__=='__main__':raise SystemExit(main())
