"""Unchanged native LADRC gains/math; adapt its fixed-C interface to measured C."""
import numpy as np
from scipy.spatial.transform import Rotation
from pus6_force_control.dual_imu_attitude import PositionLadrcAttitude


class MeasuredMountAttitude(PositionLadrcAttitude):
    def __init__(self,parameters,calibration,axes=('roll','pitch','yaw')):
        super().__init__(parameters,axes);legacy=Rotation.from_euler('z',90,degrees=True).as_matrix()
        self.right={key:np.array(calibration[C]).T@legacy for key,C in [('base','C_B_IB'),('platform','C_P_IP')]}
    def proxy(self,sample):
        d=dict(sample)
        for name,C in self.right.items():d[name+'_q_xyzw']=Rotation.from_matrix(Rotation.from_quat(sample[name+'_q_xyzw']).as_matrix()@C).as_quat().tolist()
        return d
    def capture(self,pose,sample):
        super().capture(pose,self.proxy(sample))
        # Public log/interface retains ORIGINAL sensor quaternions. Only the
        # private qb0/qp0 used by native math are proxy-frame values.
        self.reference['native_proxy_sample']=self.reference['sample']
        self.reference['sample']=sample;self.reference['raw_sample']=sample
        self.diagnostics=dict(self.diagnostics,imu=sample)
    def update(self,sample):
        pose,d=super().update(self.proxy(sample));d=dict(d,imu=sample,mount_mapping='fixed native C90 adapter to saved measured B/P mounts; LADRC math/gains unchanged')
        self.diagnostics=d;return pose,d
