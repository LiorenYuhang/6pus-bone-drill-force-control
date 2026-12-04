"""Isolated real-rate ROS 200Hz + native Mock Parent/Child/Bridge 50Hz.
No serial/H30 driver startup; native hardware_mode is fixed to mock.
"""
import argparse,sys,time,threading,json,os
from pathlib import Path
from functools import partial
HERE=Path(__file__).resolve().parent;ROOT=HERE.parents[4]
sys.path.insert(0,str(HERE.parent));from m1_native import M1Plan,MotionQuality,CheckedSource
from pus6_force_control.mode3_dual_imu import RosDualImuSource,DualImuMotionConfig,load_attitude_parameters
from pus6_force_control.mode3_process_runtime import run
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Imu

class MockImus:
    def __init__(self):
        self.context=Context();rclpy.init(context=self.context,signal_handler_options=SignalHandlerOptions.NO);self.node=Node('realtime_mock_imus',context=self.context);self.stop=threading.Event();self.count=0
        self.pubs=[self.node.create_publisher(Imu,'/pus6/imu_'+n+'/data',qos_profile_sensor_data) for n in ['base','platform']]
        self.node.create_timer(.005,self.publish);self.executor=SingleThreadedExecutor(context=self.context);self.executor.add_node(self.node);self.thread=threading.Thread(target=self.work,daemon=True);self.thread.start()
    def publish(self):
        for pub in self.pubs:
            msg=Imu();msg.header.stamp=self.node.get_clock().now().to_msg();msg.orientation.w=1.;msg.linear_acceleration.z=9.80665;pub.publish(msg)
        self.count+=1
    def work(self):
        while not self.stop.is_set():self.executor.spin_once(timeout_sec=.005)
    def close(self):self.stop.set();self.thread.join();self.executor.shutdown();self.node.destroy_node();self.context.shutdown()
class RetainedMotionQuality(MotionQuality):
    """Pre-fix baseline only, to reproduce the original unbounded retention."""
    def __init__(self,path):
        self.tail=__import__('tracking_tail').TrackingTail(path,from_start=True);self.stop=threading.Event();self.rows={};self.error=None;self.lock=threading.Lock();self.thread=threading.Thread(target=self.work,daemon=True);self.thread.start()
    def work(self):
        try:
            while not self.stop.wait(.1):
                for row in self.tail.poll():
                    trial=row.get('attitude',{}).get('m1_trial')
                    if trial and row.get('actual_pose_m_rad') is not None:
                        with self.lock:self.rows.setdefault(trial,[]).append(row)
        except Exception as exc:self.error=str(exc)
class Alive:
    def poll(self):return None

def main():
    p=argparse.ArgumentParser();p.add_argument('--out',required=True);p.add_argument('--seconds',type=float,default=125);p.add_argument('--quality',choices=['retained','aggregate'],required=True);a=p.parse_args();out=Path(a.out);out.mkdir(parents=True,exist_ok=False);control=out/'control';control.mkdir();os.environ['ROS_DOMAIN_ID']='223'
    imus=MockImus();source=None;quality=None;report=None
    try:
        params=load_attitude_parameters(ROOT/'bone_ws/src/pus6_force_control/config/mode3_dual_imu.yaml');source=RosDualImuSource(params,start_imus=False);quality=(RetainedMotionQuality if a.quality=='retained' else MotionQuality)(control/'tracking.jsonl')
        stages=[dict(id='STRESS',axis=0,amplitude_m=.005,duration_s=a.seconds,ramp_s=5.,start_s=0.,end_s=a.seconds)]
        config=dict(epoch=int(time.time()),hardware_mode='mock',output_dir=str(control.resolve()),report_filename='dual_imu_report.json',execute=True,dry_run=False,hardware_write_enabled=True,is_hardware_qualified=True,control_mode='force',maintenance_only=True,force_fault_recovery='position_reanchor',max_force_handover_displacement_steps=6,mock_initial_positions=[1000]*6,realtime_diagnostics=True)
        report=run(config,DualImuMotionConfig(),source=CheckedSource(source,Alive(),out/'snapshot_races.jsonl'),parameters=params,axes=('roll','pitch','yaw'),duration=a.seconds,plan_factory=partial(M1Plan,stages=stages,quality=None))
    finally:
        if quality:quality.close()
        if source:source.close()
        imus.close()
    (out/'stress_summary.json').write_text(json.dumps(dict(evidence='SOFTWARE_MOCK_ONLY',duration_requested_s=a.seconds,imu_callback_count_per_device=imus.count,quality_mode=a.quality,native_report=report,hardware_write_count=report['hardware_write_count'],quality_stats='see tracked output'),indent=2))
    print('MOCK_RESULT',a.out,report['outcome'],report['hardware_write_count'])
if __name__=='__main__':main()
