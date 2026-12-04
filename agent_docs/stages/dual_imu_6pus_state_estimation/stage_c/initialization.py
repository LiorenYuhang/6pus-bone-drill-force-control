"""Physical endpoint state initialization from measured mechanical velocity."""
from reuse_c import *
from model import State,mechanical

def endpoint_from_mechanical(p,R,v,raw,b):
    e=extrinsics(b);bias=b['biases'];p=np.asarray(p);R=np.asarray(R);v=np.asarray(v)
    wB=e.C_B_IB@(raw['gB']-np.array(bias['gyro_bias_B']));wP=e.C_P_IP@(raw['gP']-np.array(bias['gyro_bias_P']))
    d=p+R@e.l_P_m-e.l_B_m
    transport=v+np.cross(wB,d)+R@np.cross(wP,e.l_P_m)-np.cross(wB,R@e.l_P_m)
    return State(d,transport,R.copy(),*[np.array(bias[k]) for k in ['gyro_bias_B','gyro_bias_P','accel_bias_B','accel_bias_P']])
