"""Numerically differentiate the same held-input and left-retraction maps."""
import json
import sys

import numpy as np
from scipy.spatial.transform import Rotation

from filter51 import I, POS, VEL, ROT, BA, cross, inertial, jl, propagate, residual


def finite(fun, n, step=1e-6):
    basis = np.eye(n)
    return np.column_stack([(fun(step*d)-fun(-step*d))/(2*step) for d in basis])


def check():
    rng = np.random.default_rng(5101)
    errors = {k:0. for k in ('F','G','H','H_observation','reset','A','lever','orthogonality',
                            'v5_F','v5_H','v5_reset','v5_bias_block','exact_v5_bias_block')}
    for case in range(28):
        R = Rotation.from_rotvec(rng.normal(0,.4,3)).as_matrix()
        pos,vel,bias = np.array([.003,-.006,.133]),rng.normal(0,.08,3),rng.normal(0,.03,3)
        u = rng.normal(0,.55,(6,3))
        u[2:4,2] += 9.8
        lever = rng.normal(0,.015,(2,3))
        nominal,F,G = propagate(pos,vel,R,bias,u,lever,.35,.008,True)
        def step(x,z):
            return propagate(pos+x[POS],vel+x[VEL],Rotation.from_rotvec(x[ROT]).as_matrix()@R,bias+x[BA],
                             u+z.reshape(6,3),lever,.35,.008,True,jacobians=False)
        def difference(state):
            return np.r_[state[0]-nominal[0],state[1]-nominal[1],
                         Rotation.from_matrix(state[2]@nominal[2].T).as_rotvec(),state[3]-nominal[3]]
        Fd = finite(lambda x:difference(step(x,np.zeros(18))),12)
        Gd = finite(lambda z:difference(step(np.zeros(12),z)),18)
        v5 = np.eye(12)
        dt = .008
        v5[POS,VEL] = I*dt
        v5[VEL,POS] = -.35*dt*(cross(u[4])+cross(u[0])@cross(u[0]))
        v5[VEL,VEL] -= .70*dt*cross(u[0])
        v5[VEL,BA] = -I*dt
        v5[ROT,ROT] -= dt*cross(u[0])
        observed = Rotation.from_rotvec(rng.normal(0,.12,3)).as_matrix()@R
        e,H = residual(R,observed)
        Hd = -finite(lambda d:residual(Rotation.from_rotvec(d).as_matrix()@R,observed)[0],3)
        Hz = finite(lambda d:residual(R,Rotation.from_rotvec(d).as_matrix()@observed)[0],3)
        bg = np.array([.01,-.008,.005])
        angle = -(u[0]+bg)*dt
        reference = Rotation.from_rotvec(angle)
        bias_fd = finite(lambda d:(Rotation.from_rotvec(angle-d*dt)*reference.inv()).as_rotvec(),3)
        update = e*.75
        Q = Rotation.from_rotvec(update)
        Rd = finite(lambda d:(Rotation.from_rotvec(update+d)*Q.inv()).as_rotvec(),3)
        _,A,_ = inertial(pos,vel,R,u,lever,.35,bias)
        Ad = finite(lambda d:inertial(pos+d[:3],vel+d[3:6],
                  Rotation.from_rotvec(d[6:]).as_matrix()@R,u,lever,.35,bias)[0],9)
        b,p,_,_,ab,ap = u
        Ld = finite(lambda d:inertial(pos,vel,R,u,lever+d.reshape(2,3),.35,bias)[0],6)
        L = .35*np.column_stack((cross(ab)+cross(b)@cross(b),-R@(cross(ap)+cross(p)@cross(p))))
        for name,diff in dict(F=F-Fd,G=G-Gd,H=H-Hd,H_observation=np.linalg.solve(jl(e),I)-Hz,
                              reset=jl(update)-Rd,A=np.column_stack(A)-Ad,
                              lever=L-Ld,orthogonality=nominal[2].T@nominal[2]-I,
                              v5_F=v5-Fd,v5_H=I-Hd,v5_reset=I+.5*cross(update)-Rd,
                              v5_bias_block=-I*dt-bias_fd,exact_v5_bias_block=-dt*jl(angle)-bias_fd).items():
            errors[name] = max(errors[name],float(np.max(abs(diff))))
    # Known trajectory: relative coordinate is static while Base rotates.
    R = Rotation.from_rotvec([.28,-.18,.1]).as_matrix()
    b, ab = np.array([.3,.4,.1]),np.array([-.4,.6,.24])
    pos = np.array([.004,.003,.13])
    lb,lp = np.array([.005,-.003,.01]),np.array([.001,.002,.03])
    B = cross(ab)+cross(b)@cross(b)
    fg = np.array([.1,.2,9.8])
    u = np.array([b,R.T@b,fg+B@lb,R.T@(fg+B@(pos+R@lp)),ab,R.T@ab])
    a = inertial(pos,np.zeros(3),R,u,(lb,lp),1.,np.zeros(3))[0]
    errors['stationary_relative_acceleration'] = float(np.linalg.norm(a))
    assert max(v for k,v in errors.items() if not k.startswith('v5_')) < 5e-8
    assert errors['v5_F'] > .01
    return dict(hardware_write_count=0,perturbations=28,max_errors=errors)


def test_held_input_and_measurement_jacobians():
    check()


if __name__=='__main__':
    report = check()
    print(json.dumps(report,indent=2))
    if len(sys.argv)>1:
        with open(sys.argv[1],'x') as f:
            json.dump(report,f,indent=2)
