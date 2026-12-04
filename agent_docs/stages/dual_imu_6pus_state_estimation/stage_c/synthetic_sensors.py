"""Known-truth offline rigid body sensor generator, including both lever arms."""
from reuse_c import *

class SyntheticPair:
    def __init__(self,b,seed=47):
        self.e=extrinsics(b);self.bias=b['biases'];self.random=np.random.default_rng(seed);self.prev=None
    def sample(self,t,pB,RB,vB,wB_W,aB_W,p,R,v,w_rel):
        e=self.e;RP=RB@R;pP=pB+RB@p;wP_W=wB_W+RB@w_rel;vP=vB+RB@(v+np.cross(RB.T@wB_W,p))
        if self.prev is None:alphaB=alphaP=aP=np.zeros(3)
        else:
            dt=t-self.prev[0];alphaB=(wB_W-self.prev[1])/dt;alphaP=(wP_W-self.prev[2])/dt;aP=(vP-self.prev[3])/dt
        self.prev=(t,wB_W.copy(),wP_W.copy(),vP.copy());gravity=np.array([0.,0.,-9.80665])
        out={}
        for key,worldR,worldW,alpha,a,lever,C in [('B',RB,wB_W,alphaB,aB_W,e.l_B_m,e.C_B_IB),('P',RP,wP_W,alphaP,aP,e.l_P_m,e.C_P_IP)]:
            r=worldR@lever;accel=a+np.cross(alpha,r)+np.cross(worldW,np.cross(worldW,r))
            out['g'+key]=C.T@worldR.T@worldW+np.asarray(self.bias['gyro_bias_'+key])+self.random.normal(0,.0005,3)
            out['a'+key]=C.T@worldR.T@(accel-gravity)+np.asarray(self.bias['accel_bias_'+key])+self.random.normal(0,.004,3)
        return out
