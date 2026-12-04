"""Reuse independent ROS collector; append existing Mode3 tracking log read-only.
This executable contains no driver startup, command publisher or serial access.
"""
import sys,time
from pathlib import Path
HERE=Path(__file__).resolve().parent;ROOT=HERE.parents[3]
for package in ('pus6_state_estimation','pus6_kinematics'):sys.path.insert(0,str(ROOT/'bone_ws/src'/package))
import rclpy
from pus6_state_estimation.collector import Collector
from pus6_state_estimation.recording import save_json
from tracking_tail import TrackingTail,tracking_event

class DynamicCollector(Collector):
    def __init__(self):
        super().__init__()
        self.tracking_path=self.declare_parameter('tracking_path','').value
        self.from_start=self.declare_parameter('tracking_from_start',False).value
        if not self.tracking_path:raise ValueError('tracking_path of the existing Bridge is required')
        self.tail=TrackingTail(self.tracking_path,self.from_start);self.timer=self.create_timer(.02,self.poll_tracking)
        self.metadata.update(dynamic=dict(tracking_path=str(Path(self.tracking_path).resolve()),tracking_from_start=self.from_start,control_data_source='existing asynchronous Bridge tracking.jsonl; no Mode3 task-reference ROS publisher exists',expected_rates_hz=dict(base_imu=200,platform_imu=200,joint_feedback=50,current_repository_control=50),mode3_timed_joint_command='intentionally not published for force mode; do not infer 0x29 command',motor_owner_started=False))
        save_json(self.session/'metadata.json',self.metadata)
    def poll_tracking(self):
        try:
            for raw in self.tail.poll():
                stream='control_tracking';mono=time.monotonic_ns();n=self.counts[stream];self.counts[stream]+=1;self.first.setdefault(stream,mono);self.maximum_gap_ns[stream]=max(self.maximum_gap_ns[stream],mono-self.last.get(stream,mono));self.last[stream]=mono
                row=tracking_event(raw,n,mono,time.time_ns(),self.get_clock().now().nanoseconds)
                if row['derived']['missing_fields']:self.issues['incomplete_tracking_row']+=1
                if self.parameters['data_source']=='hardware' and raw.get('source')!='REAL_HARDWARE':self.issues['tracking_source_not_hardware']+=1
                self.writer.submit(row)
        except Exception as exc:
            self.issues['tracking_tail_error']+=1;self.get_logger().error(str(exc));self.timer.cancel()
    def finish(self,reason):
        self.poll_tracking()
        if self.tail.errors:self.issues['tracking_json_errors']+=len(self.tail.errors)
        if not self.counts['control_tracking']:self.issues['missing_control_tracking']+=1
        summary=super().finish(reason);summary['dynamic_recording_complete']=summary['recording_complete'] and self.counts['control_tracking']>0
        summary['tracking_pending_bytes']=len(self.tail.pending);summary['tracking_source_errors']=self.tail.errors
        if self.tail.pending:summary['dynamic_recording_complete']=False
        save_json(self.session/'summary.json',summary);return summary

def main(args=None):
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(args=args,signal_handler_options=SignalHandlerOptions.NO);node=None;reason='duration_elapsed'
    try:
        node=DynamicCollector();end=time.monotonic()+node.parameters['duration_s']
        while rclpy.ok() and time.monotonic()<end:
            rclpy.spin_once(node,timeout_sec=min(.05,max(0.,end-time.monotonic())))
            if node.writer.error:reason='writer_error';break
    except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):reason='interrupted'
    finally:
        summary=node.finish(reason) if node else None
        if node:node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
    return 0 if summary and summary['dynamic_recording_complete'] and reason=='duration_elapsed' else 2
if __name__=='__main__':raise SystemExit(main())
