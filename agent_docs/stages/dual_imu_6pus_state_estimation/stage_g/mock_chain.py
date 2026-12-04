"""Native 3-process FakeBus plus real ROS 200Hz IMU/observer/collector chain."""
from g_adapter import *
import run_real as retained
import argparse,subprocess,signal,os,time,sys
from functools import partial

def main():
    p=argparse.ArgumentParser();p.add_argument('--out',type=Path,required=True);p.add_argument('--dynamic',action='store_true');a=p.parse_args();out=a.out.resolve();out.mkdir(parents=True,exist_ok=False)
    (out/'control').mkdir();E1=Path(__file__).resolve().parent.parent/'stage_e1';G=Path(__file__).resolve().parent;procs=[];logs=[];source=None
    def spawn(name,args):
        f=(out/(name+'.log')).open('x');logs.append(f);proc=subprocess.Popen(args,stdout=f,stderr=subprocess.STDOUT);procs.append(proc);return proc
    try:
        save(out/'mock_input.json',dict(imu_hz=200,encoder_plant='native fixed FakeBus, no dynamic plant response',imu_input='existing small quaternion-only software profile' if a.dynamic else 'stationary',hardware_write_count=0))
        spawn('mock_imus',[sys.executable,str(E1/'mock_imus.py')]+(['--dynamic'] if a.dynamic else []));time.sleep(.5)
        params=retained.load_attitude_parameters(ROOT/'bone_ws/src/pus6_force_control/config/mode3_dual_imu.yaml')
        source=retained.RosDualImuSource(params,start_imus=False,output_dir=out)
        calibration=ROOT/'results/dual_imu_6pus_state_estimation/extrinsic_calibration/dual_imu_extrinsics_20261128_01.json'
        estimator=spawn('estimator',[sys.executable,str(G/'estimator.py'),'--out',str(out/'estimator'),'--calibration',str(calibration)])
        collector=spawn('collector',[sys.executable,str(E1.parent/'dynamic_experiments/collect_dynamic.py'),'--ros-args','-p','experiment:=Stage_G_mock','-p','data_source:=mock',
            '-p','duration_s:=60.0','-p','output_root:='+str(out/'raw'),'-p','tracking_path:='+str(out/'control/tracking.jsonl'),'-p','tracking_from_start:=true'])
        live=retained.LiveSource(source,collector,estimator,params)
        deadline=time.monotonic()+10
        while not list((out/'raw').glob('*/metadata.json')) or source.node.count_publishers('/pus6/stage_d/task_state')!=1:
            if estimator.poll() is not None or collector.poll() is not None or time.monotonic()>deadline:raise RuntimeError('mock subscriber startup failed')
            time.sleep(.02)
        config=dict(epoch=int(time.time()),hardware_mode='mock',output_dir=str(out/'control'),execute=True,dry_run=False,hardware_write_enabled=True,
            is_hardware_qualified=True,control_mode='force',maintenance_only=True,force_fault_recovery='position_reanchor',max_force_handover_displacement_steps=6,
            mock_initial_positions=[1000]*6,experiment_hold_velocity='encoder_cell_velocity_interval_v1',realtime_diagnostics=True,fixed_parent_cadence=True,compact_reference_diagnostics=True,mock_ros_domain_id=int(os.environ['ROS_DOMAIN_ID']))
        report=retained.run(config,retained.DualImuMotionConfig(),source=live,parameters=params,axes=('roll','pitch','yaw'),duration=2. if a.dynamic else 4.,plan_factory=partial(StageGPlan,baseline_s=1.))
        save(out/'experiment_report.json',report)
        assert report['hardware_write_count']==0 and report['all_mode0_exit_confirmed'] and report['serial_closed'] and report['outcome']=='motion_complete'
        print('G_FULL_CHAIN_MOCK_COMPLETE hardware_write_count=0',flush=True)
    finally:
        for proc in reversed(procs):
            if proc.poll() is None:proc.send_signal(signal.SIGINT);proc.wait(timeout=10.)
        if source:source.close()
        for f in logs:f.close()
if __name__=='__main__':main()
