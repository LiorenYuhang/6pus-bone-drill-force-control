"""Conditional local linearized observability; no extrinsic identifiability claim."""
import numpy as np
from model import State,linearize,pose_H,discretize
from reuse import hat


def spectrum(matrix,tolerance=1e-6):
    s=np.linalg.svd(matrix,compute_uv=False);rank=int(np.sum(s>s[0]*tolerance))
    return dict(rank=rank,columns=matrix.shape[1],relative_threshold=tolerance,singular_values=s.tolist(),
        condition=float(s[0]/s[-1]) if s[-1]>s[0]*1e-14 else None)


def endpoint_gram(extrinsics,truth):
    scale=np.diag([.01]*3+[.1]*3+[.1]*3+[.01]*6+[.1]*6)
    Phi=np.eye(21);rows=[];previous=None
    for r in truth[::4]:
        dt=.02 if previous is None else (r['stamp']-previous)*1e-9;previous=r['stamp']
        s=State(r['p']+r['R']@extrinsics.l_P_m-extrinsics.l_B_m,r['w_endpoint'],r['R'])
        F,_=linearize(s,extrinsics,r['raw']);Phi=discretize(F,np.zeros((21,21)),dt)[0]@Phi
        rows.append(np.diag([1/.0001]*3+[1/.002]*3)@pose_H(s,extrinsics)@Phi@scale)
    return spectrum(np.vstack(rows))


def conditional_bias_regression(observations):
    # Proper but unknown installation rotations change column coordinates,
    # not algebraic rank of this accelerometer bias subproblem.
    A=np.vstack([np.column_stack([r['R'],-np.eye(3)]) for r in observations[::10]])
    result=spectrum(A,1e-3)
    result['semantics']='conditional [R,-I] bias subproblem only; frame rotations/lever arms/gravity not jointly identified'
    return result
