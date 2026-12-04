"""Known world motion -> two non-coincident IMUs + asynchronous P-US sliders.
All numbers here describe a synthetic apparatus, never real calibration values.
"""
import numpy as np
from scipy.spatial.transform import Rotation
from reuse import Analytical6PusKinematicsBaseline,exp,log
from model import Extrinsics
from data import Dataset


def smooth(t,T):
    def s(x):x=np.clip(x,0,1);return x**3*(10-15*x+6*x*x)
    return s(t/2)*s((T-t)/2)


def configuration(t,T,rich=True,base_motion=True):
    e=smooth(t,T)
    p=np.array([.004*np.sin(2*np.pi*.5*t),.003*np.sin(2*np.pi*.37*t),.13261226796206452+.002*np.sin(2*np.pi*.61*t)])
    home=np.array([0.,0.,.13261226796206452]);p=home+e*(p-home)
    rel=exp(e*np.array([.035*np.sin(2*np.pi*.31*t),.025*np.sin(2*np.pi*.43*t),.04*np.sin(2*np.pi*.23*t)])) if rich else np.eye(3)
    rb=exp(e*np.array([.09*np.sin(2*np.pi*.27*t),.07*np.sin(2*np.pi*.19*t),.1*np.sin(2*np.pi*.33*t)])) if rich and base_motion else np.eye(3)
    b=e*np.array([.02*np.sin(2*np.pi*.24*t),.015*np.sin(2*np.pi*.29*t),.01*np.sin(2*np.pi*.17*t)]) if rich and base_motion else np.zeros(3)
    return b,rb,p,rb@rel,rel


def make(static,seconds=12.,seed=7,stress=True,base_motion=True):
    rng=np.random.default_rng(seed);base=Analytical6PusKinematicsBaseline()
    e=Extrinsics(exp([.08,-.06,.12]),exp([-.11,.04,-.15]),np.array([.012,-.007,.009]),np.array([-.006,.010,.018]),'synthetic_known')
    biases=dict(gB=np.array(static['base']['gyro_bias'])+np.array([.0003,-.0002,.0001]),
        gP=np.array(static['platform']['gyro_bias'])+np.array([-.0003,.0004,-.0002]),
        aB=np.array([.008,-.012,.006]),aP=np.array([-.010,.007,.013]))
    def centers(t):
        b,rb,p,rp,rel=configuration(t,seconds,base_motion=base_motion)
        return b+rb@e.l_B_m,b+rb@p+rp@e.l_P_m,rb,rp,rel,p
    def truth(t):
        h=1e-4;ib,ip,rb,rp,R,p=centers(t);bm,pm,rbm,rpm,_,pminus=centers(t-h);bp,pp,rbp,rpp,_,pplus=centers(t+h)
        wb=log(rbm.T@rbp)/(2*h);wp=log(rpm.T@rpp)/(2*h)
        aB=(bp-2*ib+bm)/h**2;aP=(pp-2*ip+pm)/h**2;g=np.array([0.,0.,-9.80665])
        raw=dict(gB=e.C_B_IB.T@wb,gP=e.C_P_IP.T@wp,aB=e.C_B_IB.T@(rb.T@(aB-g)),aP=e.C_P_IP.T@(rp.T@(aP-g)))
        return dict(p=p,R=R,v=(pplus-pminus)/(2*h),omega=R@wp-wb,
            w_endpoint=rb.T@((pp-pm-bp+bm)/(2*h)),raw=raw)
    epoch=1_000_000_000_000;B=[];P=[];true=[]
    cov={key:np.array(static['base' if key.endswith('B') else 'platform']['angular_velocity' if key.startswith('g') else 'linear_acceleration']['sample_covariance']) for key in ['gB','gP','aB','aP']}
    for i,t in enumerate(np.arange(0,seconds,.005)):
        sample=truth(float(t));stamp=epoch+int(round(t*1e9));true.append(dict(stamp=stamp,**sample))
        for sensor,dest,cs in [('B',B,e.C_B_IB),('P',P,e.C_P_IP)]:
            raw={'orientation':dict(x=0.,y=0.,z=0.,w=1.),'orientation_covariance':[-1.]+[0.]*8}
            for code,name in [('g','angular_velocity'),('a','linear_acceleration')]:
                values=sample['raw'][code+sensor]+biases[code+sensor]+rng.multivariate_normal(np.zeros(3),cov[code+sensor])
                raw[name]=dict(zip('xyz',values.tolist()));raw[name+'_covariance']=[0.]*9
            # Gyro-only frame: accelerometer explicitly absent, never held over it.
            if stress and sensor=='P' and 7.2<t<7.25:raw['linear_acceleration_covariance'][0]=-1.
            dest.append(dict(sequence=i,monotonic_ns=stamp,raw=raw))
    joints=[]
    for k,t in enumerate(np.arange(.0,seconds-.01,.02)):
        if stress and 5.<t<5.5:continue
        steps=[];rx=[]
        for axis in range(6):
            ti=float(t+axis*.0005);_,_,p,_,R=configuration(ti,seconds)
            pose=np.r_[p,Rotation.from_matrix(R).as_euler('xyz')];q=base.kin.inverse_kinematics(pose)
            step=1000+(q[axis]-.05)/.000025+rng.normal(0,.6)
            if stress and 3.98<t<4.04 and axis==1:step+=350
            steps.append(int(round(step)));rx.append(epoch+int(round(ti*1e9)))
        joints.append(dict(sequence=k,monotonic_ns=epoch+int(round((t+.006)*1e9)),raw=dict(raw_steps=steps,per_axis_rx_done_monotonic_ns=rx,fault_codes=[0]*6)))
    geometry=base.kin.geometry_config
    # The metadata shape and q conversion are reused from the actual E0 input.
    return Dataset('synthetic',B,P,joints,{},'synthetic_known_world_motion',{}),e,true,biases
