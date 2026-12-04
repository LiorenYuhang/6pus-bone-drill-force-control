"""Platform mounting, lever, biases, gravity and effective host time offset."""
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
from common import exp,log,transform,information
from continuous import lever_matrix

SCALES=np.r_[[.1]*3,[.05]*3,[.01]*3,[.1]*3,[.1]*3,.01]
LABELS=[f'{kind}_{axis}' for kind in ['rotation_rad','lever_m','gyro_bias_rad_s','accel_bias_m_s2','gravity_B_m_s2'] for axis in 'xyz']+['time_offset_s']


def predict(parameters,trajectory,t,kind):
    C=exp(parameters[:3]);r=parameters[3:6];bg=parameters[6:9];ba=parameters[9:12];g=parameters[12:15]
    q=trajectory(np.asarray(t)+parameters[15])
    if kind=='gyro':return q['omega']@C+bg
    specific=np.einsum('nji,nj->ni',q['R'],q['a']-g)+np.einsum('nij,j->ni',lever_matrix(q['omega'],q['alpha']),r)
    return specific@C+ba


def fit(trajectory,gyro,accel,train=(.15,.65),validation=(.72,.95),gyro_sigma=.004,accel_sigma=.08,max_offset=.08):
    """gyro/accel=(t_s, raw Nx3); t_kinematic=t_record+dt, no resampling fill.

    Splines are fixed from feedback alone, never adapted to inertial residuals.
    Fractions select disjoint time blocks with a gap larger than spline support.
    """
    begin=trajectory.start+max_offset+.5;end=trajectory.end-max_offset-.5
    if end-begin<5:raise ValueError('insufficient valid continuous FK support')
    def select(pair,block):
        t,y=pair;lo=begin+block[0]*(end-begin);hi=begin+block[1]*(end-begin)
        ok=(t>=lo)&(t<=hi)&np.isfinite(y).all(axis=1);return t[ok],y[ok]
    tg,yg=select(gyro,train);ta,ya=select(accel,train)
    if min(len(tg),len(ta))<100:raise ValueError('insufficient independent channel samples')
    x=np.zeros(16);w=trajectory(tg)['omega'];U,_,V=np.linalg.svd((w-w.mean(0)).T@(yg-yg.mean(0)))
    C=U@np.diag([1,1,np.linalg.det(U@V)])@V;x[:3]=log(C);x[6:9]=np.mean(yg-w@C,axis=0)
    q=trajectory(ta);g=-np.median(np.einsum('nij,nj->ni',q['R'],ya@C.T)-q['a'],axis=0)
    x[12:15]=g/(np.linalg.norm(g) or 1)*9.80665
    def residual(z,tg=tg,yg=yg,ta=ta,ya=ya):
        return np.r_[((predict(z,trajectory,tg,'gyro')-yg)/gyro_sigma).ravel(),((predict(z,trajectory,ta,'accel')-ya)/accel_sigma).ravel()]
    def with_gravity(z):return np.r_[residual(z),(np.linalg.norm(z[12:15])-9.80665)/.02]
    bounds=(np.r_[[ -np.inf]*15,-max_offset],np.r_[[np.inf]*15,max_offset])
    # Profile initialization avoids choosing a local time-lag basin blindly.
    candidates=[]
    for delta in np.linspace(-max_offset*.9,max_offset*.9,7):
        seed=x.copy();seed[15]=delta;candidates.append((np.mean(residual(seed)**2),seed))
    x=min(candidates,key=lambda pair:pair[0])[1]
    result=least_squares(with_gravity,x,bounds=bounds,x_scale=SCALES,loss='soft_l1',f_scale=1.,max_nfev=160,ftol=1e-9,xtol=1e-9,gtol=1e-9)
    info=information(result,SCALES,residual,LABELS);z=result.x;validation_rows={};residuals={}
    for label,block in [('train',train),('validation',validation)]:
        for kind,pair in [('gyro',gyro),('accel',accel)]:
            t,y=select(pair,block);pred=predict(z,trajectory,t,kind);e=pred-y
            validation_rows[label+'_'+kind]=dict(count=len(t),vector_rmse=float(np.sqrt(np.mean(np.sum(e*e,axis=1)))),axis_rmse=np.sqrt(np.mean(e*e,axis=0)))
            residuals[label+'_'+kind]=np.column_stack([t,y,pred,e])
    # Candidates remain candidates: real FK is nominal geometry, not ground truth.
    output=dict(stage='A',status='candidate_not_independently_measured',optimizer_success=bool(result.success),message=result.message,
        parameters=z,T_P_IP=transform(exp(z[:3]),z[3:6]),C_P_IP=exp(z[:3]),l_P_m=z[3:6],gyro_bias_P=z[6:9],accel_bias_P=z[9:12],gravity_B=z[12:15],
        effective_host_offset_P_to_FK_s=float(z[15]),device_sampling_clock_offset='unavailable; host reception and derivative filtering are confounded',
        information=info,metrics=validation_rows,train_fraction=train,validation_fraction=validation,
        sigma_assumptions=dict(gyro_rad_s=gyro_sigma,accel_m_s2=accel_sigma,gravity_magnitude_prior_m_s2=.02),
        time_offset_at_search_bound=bool(abs(z[15])>.98*max_offset),base_extrinsics_used=False,
        unidentifiable_parameter_indices=np.flatnonzero(~np.asarray(info['locally_identifiable'])).tolist(),
        source_of_motion='measured encoder FK only; no desired trajectory fitted')
    # Never present a null-direction coordinate as an identified installation.
    if not np.all(info['locally_identifiable'][:3]):output['C_P_IP']=None
    if not np.all(info['locally_identifiable'][3:6]):output['l_P_m']=None
    for key,slice_ in [('gyro_bias_P',slice(6,9)),('accel_bias_P',slice(9,12)),('gravity_B',slice(12,15))]:
        if not np.all(info['locally_identifiable'][slice_]):output[key]=None
    if not info['locally_identifiable'][15]:output['effective_host_offset_P_to_FK_s']=None
    if output['C_P_IP'] is None or output['l_P_m'] is None:output['T_P_IP']=None
    return output,residuals
