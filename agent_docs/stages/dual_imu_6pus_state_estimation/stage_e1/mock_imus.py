"""Software-only 200Hz IMU publishers; no drivers/ports/commands."""
from adapter import *
import rclpy,signal,argparse
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

def main():
    p=argparse.ArgumentParser();p.add_argument('--dynamic',action='store_true');args=p.parse_args()
    rclpy.init();node=Node('stage_e1_mock_imus');cal=bundle();start=time.monotonic();stop=[False]
    pubs={k:node.create_publisher(Imu,'/pus6/imu_'+name+'/data',qos_profile_sensor_data) for k,name in [('B','base'),('P','platform')]}
    def tick():
        t=time.monotonic()-start;u=np.clip((t-4.)/4.,0,1);envelope=np.sin(np.pi*u)**2
        # The native FakeBus has fixed encoder feedback and no plant response.
        # Static default tests transport/timing/exit; dynamic input is explicit
        # and does not imply a closed-loop plant simulation or a hold PASS.
        rot=np.deg2rad(.04)*envelope*np.sin(np.array([1.3,1.7,2.1])*t) if args.dynamic else np.zeros(3);R=exp(rot)
        for k in ['B','P']:
            C=np.array(cal['C_B_IB' if k=='B' else 'C_P_IP']);m=Imu();m.header.stamp=node.get_clock().now().to_msg();q=Rotation.from_matrix(C.T@R@C).as_quat()
            m.orientation.x,m.orientation.y,m.orientation.z,m.orientation.w=map(float,q)
            w=np.asarray(cal['biases']['gyro_bias_'+k]);a=C.T@R.T@np.array([0,0,9.80665])+np.asarray(cal['biases']['accel_bias_'+k])
            m.angular_velocity.x,m.angular_velocity.y,m.angular_velocity.z=map(float,w)
            m.linear_acceleration.x,m.linear_acceleration.y,m.linear_acceleration.z=map(float,a)
            pubs[k].publish(m)
    node.create_timer(.005,tick)
    for sig in [signal.SIGINT,signal.SIGTERM]:signal.signal(sig,lambda *_:stop.__setitem__(0,True))
    try:
        while not stop[0]:rclpy.spin_once(node,timeout_sec=.005)
    finally:node.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
