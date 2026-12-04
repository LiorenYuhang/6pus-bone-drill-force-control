"""M1 reference adapter for the existing formal three-process Parent.
No PID/UART implementation here. All motor ownership and exit operations remain native.
"""
import argparse,json,sys,time,threading,subprocess,signal
from datetime import datetime
from pathlib import Path
from functools import partial
import numpy as np
import os
HERE=Path(__file__).resolve().parent;ROOT=HERE.parents[3]
for package in ('pus6_force_control','pus6_motor_driver','pus6_kinematics','pus6_control','pus6_state_estimation'):sys.path.insert(0,str(ROOT/'bone_ws/src'/package))
os.environ['PYTHONPATH']=os.pathsep.join([str(ROOT/'bone_ws/src'/p) for p in ('pus6_force_control','pus6_motor_driver','pus6_kinematics','pus6_control','pus6_state_estimation')]+[os.environ.get('PYTHONPATH','')])
from pus6_force_control.mode3_dual_imu import DualImuPlan,DualImuMotionConfig,RosDualImuSource,SyntheticImuSource,load_attitude_parameters
from pus6_force_control.mode3_process_runtime import run
from pus6_force_control.z_position_motion import slider_to_steps
from tracking_tail import TrackingTail
from parent_realtime_diagnosis.aggregate_quality import QualityStatistics

def smooth(x):
    x=np.clip(x,0.,1.);return x*x*x*(10+x*(-15+6*x))
def schedule(short=False):
    if short:return [dict(id='MOCK_ONLY',axis=0,amplitude_m=.0001,duration_s=2.,ramp_s=.5,start_s=0.,end_s=2.)]
    result=[];t=0.
    for group,amps,duration,ramp in [('A',[.001]*3,10.,1.),('B',[.005,.005,.002],60.,5.)]:
        for axis,amplitude in enumerate(amps):
            result.append(dict(id=f'M1-{group}-{"XYZ"[axis]}',axis=axis,amplitude_m=amplitude,duration_s=duration,ramp_s=ramp,start_s=t,end_s=t+duration))
            t+=duration+(5. if axis==2 or group=='B' else 3.)
    return result

def reference_elapsed(elapsed,stages):
    for s in stages:
        if s['start_s']<=elapsed<s['end_s']:
            u=elapsed-s['start_s'];w=smooth(u/s['ramp_s'])*smooth((s['duration_s']-u)/s['ramp_s'])
            return s,s['amplitude_m']*w*np.sin(2*np.pi*.5*u),u
    return None,0.,None

class MotionQuality:
    """Read existing async FK tracking off the Parent thread, never touches hardware."""
    def __init__(self,path):
        self.tail=TrackingTail(path,from_start=True);self.stop=threading.Event();self.statistics=QualityStatistics();self.rows=self.statistics.rows;self.error=None;self.lock=threading.Lock();self.thread=threading.Thread(target=self.work,daemon=True);self.thread.start()
    def work(self):
        try:
            while not self.stop.wait(.1):
                for r in self.tail.poll():
                    trial=r.get('attitude',{}).get('m1_trial');actual=r.get('actual_pose_m_rad')
                    if max(map(abs,r.get('position_error_steps',[0]))) *.000025>.0025:
                        self.error='M1 tracking error exceeds existing MotionConfig 0.0025 m experiment setting'
                    if not trial or actual is None:continue
                    with self.lock:self.statistics.observe(r)
        except Exception as exc:self.error=str(exc)
    def a_verdict(self):
        report={};ok=True
        with self.lock:
            for axis in range(3):
                key=f'M1-A-{"XYZ"[axis]}';stats=self.rows.get(key);count=0 if stats is None else stats['samples']
                span=0. if stats is None else float(stats['maximum'][axis]-stats['minimum'][axis]);error=float('inf') if stats is None else stats['max_error_m']
                # Experiment progression checks, not replacement motor protection limits.
                good=count>0 and span>=.0004 and error<=.0025
                report[key]=dict(samples=count,actual_axis_peak_to_peak_m=span,max_joint_tracking_error_m=error,continue_to_B=good);ok &= good
        return bool(ok and not self.error),report
    def close(self):self.stop.set();self.thread.join(timeout=2.)

class M1Plan(DualImuPlan):
    def __init__(self,*args,stages,quality=None,**kwargs):
        deadline=time.monotonic()+.5
        while True:
            try:kwargs['source'].snapshot(time.monotonic_ns());break
            except ValueError:
                if time.monotonic()>=deadline:raise
                time.sleep(.01)
        super().__init__(*args,**kwargs);self.stages=stages;self.quality=quality;self.a_checked=not any(s['id'].startswith('M1-A') for s in stages)
        # Compute all six IK references offline before entering Mode3.
        checks=[]
        for stage in stages:
            for fraction in np.linspace(-1.,1.,401):
                pose=self.initial_pose.copy();pose[stage['axis']]+=stage['amplitude_m']*fraction
                q=self.initial_q+np.asarray(self.kinematics.inverse_kinematics(pose))-self.ik_start;steps=slider_to_steps(q,self.geometry)
                if np.any(steps<self.target_min_steps) or np.any(steps>self.target_max_steps):raise ValueError('M1 IK outside existing native/device limits')
                checks.append(steps)
        self.precomputed_bounds=[np.min(checks,axis=0).tolist(),np.max(checks,axis=0).tolist()]
    def target(self,phase,elapsed_s):
        if self.quality and self.quality.error:raise RuntimeError(self.quality.error)
        sample=self.source.snapshot(self.clock());stage,delta,u=reference_elapsed(elapsed_s,self.stages) if phase=='stabilize' else (None,0.,None)
        if stage and stage['id'].startswith('M1-B') and not self.a_checked and self.quality:
            ok,verdict=self.quality.a_verdict();self.a_checked=True
            (self.quality.tail.path.parent/'m1_a_progression.json').write_text(json.dumps(dict(continue_to_B=ok,trials=verdict,error=self.quality.error),indent=2))
            if not ok:raise RuntimeError('M1_A_NOT_NORMAL: stop using existing native exit; B not started')
        pose=self.initial_pose.copy()
        if stage:pose[stage['axis']]+=delta
        q=self.initial_q+np.asarray(self.kinematics.inverse_kinematics(pose))-self.ik_start;steps=slider_to_steps(q,self.geometry)
        if np.any(steps<self.target_min_steps) or np.any(steps>self.target_max_steps):raise ValueError('M1 target outside existing native/device limits')
        self.target_checks+=1;self.last_pose=pose.copy();self.target_request=dict(ns=self.clock(),phase=phase,phase_elapsed_s=elapsed_s,requested_pose_m_rad=pose.tolist(),target_reachable=True)
        self.control_diagnostics=dict(status=phase,imu=sample,m1_trial=None if stage is None else stage['id'],m1_trial_elapsed_s=u,frequency_hz=.5,outer_attitude_observer='not used: prescribed 6DoF task reference; native inner PID unchanged')
        return pose,q
    def summary(self):
        d=super().summary();d.update(trajectory='M1_smooth_sine_native_parent',m1_stages=self.stages,predicted_steps_bounds=self.precomputed_bounds,translation_reference='single-axis sine about measured current FK',rotation_reference='captured measured FK RPY fixed',final_hold_reference='measured start, not HOME');return d

class CheckedSource:
    def __init__(self,source,collector,event_path=None):self.source=source;self.collector=collector;self.kind=source.kind;self.event_path=event_path
    def snapshot(self,now):
        if self.collector.poll() is not None:raise RuntimeError('independent collector exited during experiment')
        for attempt in range(3):
            try:return self.source.snapshot(now)
            except ValueError as exc:
                buffer=getattr(self.source,'buffer',None)
                if buffer is None:raise
                with buffer.lock:
                    latest={k:(h[-1][0] if h else 0) for k,h in buffer.history.items()}
                current=time.monotonic_ns()
                race=(any(t>now for t in latest.values()) and all(0<=current-t<=buffer.timeout_ns for t in latest.values()))
                if self.event_path:
                    with Path(self.event_path).open('a') as f:f.write(json.dumps(dict(query_ns=now,latest_rx_ns=latest,observed_ns=current,error=str(exc),proven_query_receipt_race=race))+'\n')
                if not race:raise
                now=time.monotonic_ns() # retain native age threshold; only fix an already-old query timestamp
        raise RuntimeError('IMU query-time race did not resolve in bounded snapshot retry')

def main():
    p=argparse.ArgumentParser();p.add_argument('--hardware',action='store_true');p.add_argument('--mock-short',action='store_true');p.add_argument('--perf',action='store_true');p.add_argument('--trials',nargs='+');p.add_argument('--out',required=True);a=p.parse_args()
    if a.hardware and a.mock_short:p.error('mock-short cannot use hardware')
    out=Path(a.out).resolve();out.mkdir(parents=True,exist_ok=False);control=out/'control';control.mkdir();stages=schedule(a.mock_short);
    if a.trials:
        original={s['id']:s for s in stages}
        if any(name not in original for name in a.trials):p.error('unknown trial ID')
        stages=[];offset=0.
        for name in a.trials:
            row=dict(original[name],start_s=offset,end_s=offset+original[name]['duration_s']);stages.append(row);offset=row['end_s']+5.
    duration=stages[-1]['end_s'];params=load_attitude_parameters(ROOT/'bone_ws/src/pus6_force_control/config/mode3_dual_imu.yaml');source=None;collector=None;quality=None;log=None;report=None
    try:
        if a.hardware:
            for port in ['/dev/ttyUSB0']:
                if subprocess.run(['fuser','-s',port],capture_output=True).returncode!=1:raise RuntimeError('motor UART occupied; no second owner started')
            source=RosDualImuSource(params,start_imus=True,output_dir=out)
        else:source=SyntheticImuSource(duration)
        log=(out/'collector.log').open('w');env=dict(__import__('os').environ)
        if not a.hardware:env['ROS_DOMAIN_ID']='223'
        collector=subprocess.Popen([sys.executable,str(HERE/'collect_dynamic.py'),'--ros-args','-p','experiment:=M1_suite','-p','data_source:='+('hardware' if a.hardware else 'mock'),'-p',f'duration_s:={duration+45.}', '-p','output_root:='+str(out/'raw'),'-p','tracking_path:='+str(control/'tracking.jsonl'),'-p','tracking_from_start:=true'],stdout=log,stderr=subprocess.STDOUT,env=env)
        # DDS discovery and collector subscription before any motor owner is created.
        deadline=time.monotonic()+10
        while not list((out/'raw').glob('*/metadata.json')):
            if collector.poll() is not None or time.monotonic()>deadline:raise RuntimeError('collector startup failed; no motor owner started')
            time.sleep(.05)
        if a.hardware:quality=MotionQuality(control/'tracking.jsonl')
        config=dict(realtime_diagnostics=a.perf,epoch=int(time.time()),hardware_mode='active' if a.hardware else 'mock',port='/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0',baudrate=921600,output_dir=str(control),report_filename='dual_imu_report.json',execute=True,dry_run=False,hardware_write_enabled=True,is_hardware_qualified=True,control_mode='force',maintenance_only=True,force_fault_recovery='position_reanchor',max_force_handover_displacement_steps=6,mock_initial_positions=[1000]*6)
        report=run(config,DualImuMotionConfig(),source=CheckedSource(source,collector,out/'imu_snapshot_events.jsonl'),parameters=params,axes=('roll','pitch','yaw'),duration=duration,plan_factory=partial(M1Plan,stages=stages,quality=quality))
        (out/'experiment_report.json').write_text(json.dumps(report,indent=2))
    finally:
        if quality:quality.close()
        if collector and collector.poll() is None:
            time.sleep(1.);collector.send_signal(signal.SIGINT)
            try:collector.wait(timeout=10.)
            except subprocess.TimeoutExpired:collector.terminate();collector.wait(timeout=3.)
        if source:source.close()
        if log:log.close()
    print('M1_RESULT_DIRECTORY:',out,flush=True)
    return 0 if report and report.get('outcome')=='motion_complete' and report.get('all_mode0_exit_confirmed') else 2
if __name__=='__main__':raise SystemExit(main())
