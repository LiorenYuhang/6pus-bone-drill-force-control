"""Read-only ROS estimator. Never starts a driver or opens a serial port."""
import argparse,json,signal,time,sys
from pathlib import Path
from live_core import *
import rclpy,yaml
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data,QoSProfile,ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Imu
from std_msgs.msg import String
from pus6_msgs.msg import TimedJointFeedback
from rosidl_runtime_py.convert import message_to_ordereddict
from pus6_state_estimation.recording import event,AsyncJsonlWriter

TOPIC='/pus6/stage_d/task_state'

class LiveEstimator(Node):
    def __init__(self,out,calibration):
        super().__init__('stage_d_read_only_estimator');self.directory=out
        self.geometry_config=yaml.safe_load((ROOT/'bone_ws/src/pus6_kinematics/config/6pus_geometry.yaml').read_text())
        self.core=LiveCore(calibration,self.geometry_config);self.writer=AsyncJsonlWriter(out);self.counts={};self.error=None
        qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)
        self.publisher=self.create_publisher(String,TOPIC,qos)
        for sensor,name in [('B','base'),('P','platform')]:
            self.create_subscription(Imu,'/pus6/imu_'+name+'/data',lambda msg,sensor=sensor:self.imu(sensor,msg),qos_profile_sensor_data)
        self.create_subscription(TimedJointFeedback,'/pus6/joint_feedback/timed',self.joint,qos_profile_sensor_data)
        self.create_timer(.005,self.tick)
        save(out/'configuration.json',dict(calibration=calibration,geometry=self.geometry_config,method='geometry_gyro',hardware_access=False,
            world_frame='initial Base mechanical orientation, manufacturer quaternion increment through measured mount',
            gravity='initial 40 valid Base accel samples set local static specific-force reference including measured magnitude; fixed calibration/bias retained, not a gravity/accelerometer recalibration',
            time_offsets='original host arrival retained; no negative offset backdating',topic=TOPIC))
    def converted(self,stream,msg):
        stamp=time.monotonic_ns();n=self.counts.get(stream,0);self.counts[stream]=n+1
        return event(stream,message_to_ordereddict(msg),n,stamp,time.time_ns(),self.get_clock().now().nanoseconds,self.geometry_config)
    def imu(self,sensor,msg):self.core.imu(sensor,self.converted('base_imu' if sensor=='B' else 'platform_imu',msg))
    def joint(self,msg):self.core.joint(self.converted('joint_feedback',msg))
    def tick(self):
        try:
            if self.error is not None:return
            packet=self.core.step(time.monotonic_ns())
            if packet is None:return
            packet['stream']='estimator_state';self.writer.submit(packet)
            self.publisher.publish(String(data=json.dumps(packet,allow_nan=False,separators=(',',':'))))
        except Exception as exc:
            self.error=repr(exc);self.publisher.publish(String(data=json.dumps(dict(error=self.error,stamp_ns=time.monotonic_ns()))))
            self.get_logger().error(self.error)

def main():
    p=argparse.ArgumentParser();p.add_argument('--out',type=Path,required=True);p.add_argument('--calibration',type=Path,required=True);a=p.parse_args();a.out.mkdir(parents=True,exist_ok=False)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO);node=LiveEstimator(a.out,json.loads(a.calibration.read_text()));stop=[False]
    for sig in (signal.SIGINT,signal.SIGTERM):signal.signal(sig,lambda *_:stop.__setitem__(0,True))
    try:
        while not stop[0] and rclpy.ok():rclpy.spin_once(node,timeout_sec=.02)
    finally:
        save(a.out/'health.json',dict(writer=node.writer.close(),error=node.error,input_counts=node.counts,output_count=node.core.sequence,hardware_write_count=0))
        node.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
