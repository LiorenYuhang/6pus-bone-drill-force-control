"""Pure offline shared conventions. T_A_C maps C coordinates to A."""
from pathlib import Path
import json,sys
import numpy as np
from scipy.spatial.transform import Rotation

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[3]
sys.path.append(str(HERE.parent/'eskf_v1'))
from reuse import hat,exp,log,Analytical6PusKinematicsBaseline,SixAxisAsynchronousAligner,channel,load_jsonl
from data import load as load_session


def transform(C,r):
    T=np.eye(4);T[:3,:3]=C;T[:3,3]=r;return T


def compose_base(T_P_IP,T_B_P,T_IB_IP):
    """T_B_IB = T_B_P T_P_IP inv(T_IB_IP)."""
    return np.asarray(T_B_P)@np.asarray(T_P_IP)@np.linalg.inv(T_IB_IP)


def rows_channel(rows,name,origin_ns,stride=1):
    values=[];times=[]
    for row in rows:
        value,valid=channel(row,name)
        if valid:
            times.append((int(row['monotonic_ns'])-origin_ns)*1e-9);values.append(value)
    return np.asarray(times)[::stride],np.asarray(values)[::stride]


def json_value(value):
    if isinstance(value,np.ndarray):return json_value(value.tolist())
    if isinstance(value,dict):return {str(k):json_value(v) for k,v in value.items()}
    if isinstance(value,(list,tuple)):return [json_value(v) for v in value]
    if isinstance(value,(np.floating,float)):return float(value) if np.isfinite(value) else None
    if isinstance(value,np.integer):return int(value)
    if isinstance(value,np.bool_):return bool(value)
    return value


def save(path,value):
    Path(path).write_text(json.dumps(json_value(value),ensure_ascii=False,indent=2,allow_nan=False)+'\n')


def information(result,scales,data_residual,labels):
    """Conditional local information. No prior-induced rank is called data information.

    Jacobian of whitened data residual in normalized physical parameters. The
    robust optimizer's effective weights are not independent measurements.
    """
    from scipy.optimize._numdiff import approx_derivative
    J=approx_derivative(data_residual,result.x,method='3-point')
    Jn=J*np.asarray(scales)[None,:];_,s,V=np.linalg.svd(Jn,full_matrices=False)
    tol=(s[0] if len(s) else 1)*1e-6;rank=int(np.sum(s>tol));null=V[rank:].T
    projection=np.sum(null*null,axis=1) if null.size else np.zeros(len(scales))
    observable=projection<1e-4
    sigma2=float(np.sum(data_residual(result.x)**2)/max(1,len(J)-rank))
    covariance=None;std=None;corr=None
    if rank==len(scales):
        cn=(V.T*(1/s**2))@V*sigma2
        covariance=cn*np.outer(scales,scales);std=np.sqrt(np.maximum(0,np.diag(covariance)))
        corr=covariance/np.outer(std,std)
    return dict(parameter_labels=labels,parameter_scales=scales,normalized_singular_values=s,
        normalized_fisher=Jn.T@Jn,fisher=J.T@J,rank=rank,dimension=len(scales),relative_rank_threshold=1e-6,
        condition_number=float(s[0]/s[-1]) if s[-1]>0 else None,
        nullspace_projection_per_parameter=projection,locally_identifiable=observable,
        covariance=covariance,standard_deviation=std,correlation=corr,
        reduced_residual_variance=sigma2,
        covariance_scope='conditional linearized residual model only; ignores FK geometry, spline errors, correlated samples and timing proxies; not physical installation accuracy')
