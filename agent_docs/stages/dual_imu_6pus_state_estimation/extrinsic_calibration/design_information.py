"""Conditional planned-excitation information, never a measured calibration."""
import numpy as np
from scipy.spatial.transform import Rotation
from scipy.optimize._numdiff import approx_derivative
from continuous import PoseSpline
from stage_a import predict,SCALES,LABELS


def analyze(reference_table,knot_s=.15):
    rows=reference_table[::4];t=rows[:,0];poses=rows[:,1:7]
    spline=PoseSpline(t,poses[:,:3],Rotation.from_euler('xyz',poses[:,3:]).as_matrix(),knot_s)
    q=np.arange(spline.start+1,spline.end-1,.02);output=[]
    for lever in [[0.,0.,0.],[.02,-.02,.03]]:
        # Unknown values are explicit hypothetical design scenarios, NOT exports.
        z=np.r_[[0.]*3,lever,[0.]*6,[0.,0.,-9.80665],0.]
        def y(x):return np.r_[(predict(x,spline,q,'gyro')/.004).ravel(),(predict(x,spline,q,'accel')/.08).ravel()]
        J=approx_derivative(y,z,method='3-point');Jn=J*SCALES;_,s,V=np.linalg.svd(Jn,full_matrices=False);rank=int(np.sum(s>s[0]*1e-6))
        covariance=None;std=None
        if rank==16:
            covariance=(V.T*(1/s**2))@V*np.outer(SCALES,SCALES);std=np.sqrt(np.diag(covariance))
        output.append(dict(hypothetical_lever_m=lever,hypothetical_sensor_rotation='identity only as an isotropic-noise design gauge; not a mounting value',hypothetical_gravity_B=[0,0,-9.80665],
            assumed_independent_sample_hz=50,gyro_residual_sigma_rad_s=.004,accel_residual_sigma_m_s2=.08,
            labels=LABELS,normalized_singular_values=s,normalized_fisher=Jn.T@Jn,rank=rank,
            conditional_parameter_std=std,conditional_parameter_covariance=covariance,
            status='planned-motion conditional information only; native tracking/quantization/physical geometry will change it'))
    return output
