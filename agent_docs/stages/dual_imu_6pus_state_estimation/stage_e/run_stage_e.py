"""Stage E real entry: reuse Stage D drivers, observer, collector and native run."""
import argparse,signal,subprocess,sys,time,threading,json
from functools import partial
from pathlib import Path
from plan import *
import run_real as retained
E=Path(__file__).resolve().parent
STAGE='E'
FIXED_PARENT_CADENCE=False
COMPACT_REFERENCE_DIAGNOSTICS=False

class Prompts(retained.OperatorPrompts):
    def __init__(self,path,stop_at):self.stop_at=stop_at;super().__init__(path)
    def work(self):
        while not self.done.wait(.03):
            for r in self.tail.poll():
                if r.get('source')!='REAL_HARDWARE' or not r.get('tx_end_ns'):continue
                d=r.get('attitude',{});mode=d.get('stage_e_mode');elapsed=d.get('stage_d_elapsed_s',0.)
                if mode=='legacy_attitude' and mode not in self.modes:
                    self.modes.add(mode);print('Stage E姿态控制已接管，请保持基座静止，等待六自由度接入。',flush=True)
                if mode=='six_dof' and d.get('translation_handover_complete') and mode not in self.modes:
                    self.modes.add(mode);print('六自由度主动稳定已启动，请开始手持基座扰动。\n请平稳进行短程XYZ、三轴旋转及组合扰动，末段按提示停止。',flush=True)
                if mode=='six_dof' and elapsed>=self.stop_at and 'stop_notice' not in self.modes:
                    self.modes.add('stop_notice');print('请现在停止手持扰动并保持基座静止；3秒后进入协调减速收尾。',flush=True)
                if mode in ('runout','final_hold') and mode not in self.modes:
                    self.modes.add(mode);print('Stage E '+mode+': 请继续保持基座静止，等待原生退出确认。',flush=True)

def main():
    p=argparse.ArgumentParser();p.add_argument('--hardware',action='store_true',required=True);p.add_argument('--out',type=Path,required=True)
    p.add_argument('--duration',type=float,default=25.);p.add_argument('--baseline-seconds',type=float,default=8.)
    p.add_argument('--calibration',type=Path,default=ROOT/'results/dual_imu_6pus_state_estimation/extrinsic_calibration/dual_imu_extrinsics_20261128_01.json');a=p.parse_args()
    if not 20<=a.duration<=30 or not 0<=a.baseline_seconds<=10:p.error('duration20..30s; baseline0..10s')
    out=a.out.resolve();out.mkdir(parents=True,exist_ok=False);control=out/'control';control.mkdir();processes=[];logs=[];source=None;prompts=None;report=None
    def spawn(name,args):
        log=(out/(name+'.log')).open('x');logs.append(log);proc=subprocess.Popen(args,stdout=log,stderr=subprocess.STDOUT);processes.append(proc);return proc
    def motor_idle():
        port='/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0'
        if subprocess.run(['fuser','-s',port],capture_output=True).returncode!=1:raise RuntimeError('motor UART unavailable/occupied; no second owner')
    try:
        motor_idle();json.loads(a.calibration.read_text());params=retained.load_attitude_parameters(ROOT/'bone_ws/src/pus6_force_control/config/mode3_dual_imu.yaml')
        source=retained.RosDualImuSource(params,start_imus=True,output_dir=out);time.sleep(.5)
        if source.node.count_publishers('/pus6/joint_feedback/timed')!=0:raise RuntimeError('existing motor feedback publisher; no second controller')
        estimator=spawn('estimator',[sys.executable,str(E/'estimator.py'),'--out',str(out/'estimator'),'--calibration',str(a.calibration.resolve())])
        collector=spawn('collector',[sys.executable,str(E.parent/'dynamic_experiments/collect_dynamic.py'),'--ros-args','-p','experiment:=Stage_'+STAGE+'_real','-p','data_source:=hardware',
            '-p','duration_s:=120.0','-p','output_root:='+str(out/'raw'),'-p','tracking_path:='+str(control/'tracking.jsonl'),'-p','tracking_from_start:=true'])
        live=retained.LiveSource(source,collector,estimator,params);deadline=time.monotonic()+10.
        while not list((out/'raw').glob('*/metadata.json')) or source.node.count_publishers('/pus6/stage_d/task_state')==0:
            if collector.poll() is not None or estimator.poll() is not None or time.monotonic()>deadline:raise RuntimeError('subscriber/estimator startup failed before motor connection')
            time.sleep(.05)
        if source.node.count_publishers('/pus6/stage_d/task_state')!=1:raise RuntimeError('ambiguous estimator publishers')
        motor_idle();prompts=Prompts(control/'tracking.jsonl',a.baseline_seconds+a.duration-3.)
        save(out/'request.json',dict(calibration_path=str(a.calibration.resolve()),calibration=json.loads(a.calibration.read_text()),duration_s=a.duration,baseline_s=a.baseline_seconds,
            stage=STAGE,real_hardware=True,world_translation='finite_band_only',automatic_home=False,automatic_retry=False,stop_notice_before_s=3.))
        config=dict(epoch=int(time.time()),hardware_mode='active',port='/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0',baudrate=921600,
            realtime_diagnostics=True,output_dir=str(control),execute=True,dry_run=False,hardware_write_enabled=True,is_hardware_qualified=True,
            control_mode='force',maintenance_only=True,force_fault_recovery='position_reanchor',max_force_handover_displacement_steps=6,
            experiment_hold_velocity='encoder_cell_velocity_interval_v1',fixed_parent_cadence=FIXED_PARENT_CADENCE,
            compact_reference_diagnostics=COMPACT_REFERENCE_DIAGNOSTICS)
        report=retained.run(config,retained.DualImuMotionConfig(),source=live,parameters=params,axes=('roll','pitch','yaw'),duration=a.duration+a.baseline_seconds,
            plan_factory=partial(StageEPlan,baseline_s=a.baseline_seconds));save(out/'experiment_report.json',report)
    finally:
        if prompts:prompts.close()
        # Native run() has already performed its one safe exit; never kill its UART Child.
        for proc in reversed(processes):
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                try:proc.wait(timeout=10.)
                except subprocess.TimeoutExpired:proc.terminate();proc.wait(timeout=3.)
        if source:source.close()
        for log in logs:log.close()
    print('STAGE_E_RESULT',out,flush=True)
    return 0 if report and report['outcome']=='motion_complete' and report['all_mode0_exit_confirmed'] else 2

if __name__=='__main__':raise SystemExit(main())
