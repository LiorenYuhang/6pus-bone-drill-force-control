"""Reuse existing IMU source, legacy read-only feedback and Stage B subscriber.

No control runtime is invoked. Whole-body hand motion is performed by operator.
"""
import argparse,json,signal,subprocess,sys,time
from pathlib import Path
HERE=Path(__file__).resolve().parent;ROOT=HERE.parents[3]
sys.path.insert(0,str(HERE.parent/'dynamic_experiments'))
from m1_native import RosDualImuSource,load_attitude_parameters
from common import save


def main():
    p=argparse.ArgumentParser();p.add_argument('--out',type=Path,required=True);p.add_argument('--duration',type=float,default=60.);p.add_argument('--rigid-pair-confirmed',action='store_true');a=p.parse_args()
    if not a.rigid_pair_confirmed or a.duration<=0:p.error('operator-confirmed rigid relative configuration required')
    out=a.out.resolve();out.mkdir(parents=True,exist_ok=False);procs=[];logs=[];source=None
    def spawn(name,args):
        log=(out/(name+'.log')).open('x');logs.append(log)
        proc=subprocess.Popen(args,stdout=log,stderr=subprocess.STDOUT);procs.append(proc);return proc
    try:
        source=RosDualImuSource(load_attitude_parameters(ROOT/'bone_ws/src/pus6_force_control/config/mode3_dual_imu.yaml'),start_imus=True,output_dir=out)
        time.sleep(.5);topic='/pus6/joint_feedback/timed';n=source.node.count_publishers(topic)
        if n>1:raise RuntimeError('multiple motor feedback publishers; no additional owner')
        if n==0:
            motor=spawn('readonly_motor',[sys.executable,'-c','from pus6_state_estimation.read_only_feedback import main; raise SystemExit(main())',
                '--duration',str(a.duration+20.),'--poll-rate','50','--static-confirmed','--output-dir',str(out/'driver')])
            end=time.monotonic()+8.
            while source.node.count_publishers(topic)==0:
                if motor.poll() is not None or time.monotonic()>end:raise RuntimeError('read-only publisher unavailable')
                time.sleep(.1)
        save(out/'session_request.json',dict(operator_confirmed_rigid_pair=True,world_stabilization=False,duration_s=a.duration,
            control_started=False,stage_A_anchor=str(ROOT/'results/dual_imu_6pus_state_estimation/extrinsic_calibration/A_rx_batch_fit_20261127_223600/result.json')))
        collector=spawn('collector',[sys.executable,str(HERE/'stage_b_collect.py'),'--ros-args','-p','experiment:=CAL_B_rigid_pair','-p','data_source:=hardware',
            '-p',f'duration_s:={a.duration}','-p',f'minimum_overlap_s:={max(0.,a.duration-5.)}',
            '-p','output_root:='+str(out/'raw')])
        print('STAGE_B_COLLECTION_STARTED',out,flush=True)
        return collector.wait()
    finally:
        for proc in reversed(procs):
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                try:proc.wait(timeout=5.)
                except subprocess.TimeoutExpired:proc.terminate();proc.wait(timeout=3.)
        if source:source.close()
        for log in logs:log.close()
        report=out/'driver/driver_report.json'
        if report.exists():
            r=json.loads(report.read_text());print('MOTOR_READONLY_RESULT',r.get('motor_register_write_count'),r.get('register_write_count_after_close'),flush=True)


if __name__=='__main__':raise SystemExit(main())
