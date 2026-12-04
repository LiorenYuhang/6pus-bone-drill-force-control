"""Rigid pair relative-IMU calibration, with explicit bias gauges and anchors."""
import numpy as np
from scipy.optimize import least_squares
from common import exp,log,transform,compose_base,information
from continuous import VectorSpline,lever_matrix


def shared_continuous(channels,max_gap_s=.03):
    """Select common continuous input support; never bridge a missing IMU block."""
    lo=max(x[0][0] for x in channels);hi=min(x[0][-1] for x in channels);intervals=[(lo,hi)]
    for t,_ in channels:
        for i in np.flatnonzero(np.diff(t)>max_gap_s):
            left,right=t[i],t[i+1];next_intervals=[]
            for a,b in intervals:
                if right<=a or left>=b:next_intervals.append((a,b));continue
                if left>a:next_intervals.append((a,min(left,b)))
                if right<b:next_intervals.append((max(right,a),b))
            intervals=next_intervals
    if not intervals:raise ValueError('no common continuous dual-IMU support')
    start,end=max(intervals,key=lambda x:x[1]-x[0])
    if end-start<6:raise ValueError('shared continuous IMU segment too short')
    return [(t[(t>=start)&(t<=end)],y[(t>=start)&(t<=end)]) for t,y in channels],dict(start_s=float(start),end_s=float(end),
        intervals_s=intervals,max_channel_gap_s=max_gap_s,longest_only=True)


def fit(base_gyro,platform_gyro,base_accel,platform_accel,*,anchor=None,static_bgB=None,max_offset=.08,knot_s=.10):
    """Time convention t_B=t_P+dt. C=R_IB_IP, r=IB-origin to IP-origin in IB.

    With A-stage bgP/baP anchors, estimates bgB/baB. Without these, holds
    a supplied stationary bgB prior and estimates only relative bias combinations.
    Never invent two individual acceleration biases from their difference.
    """
    channels,support=shared_continuous([base_gyro,platform_gyro,base_accel,platform_accel])
    (tb,gb),(tp,gp),(ta,ab),(tpa,ap)=channels
    gs=VectorSpline(tb,gb,knot_s);acc=VectorSpline(ta,ab,knot_s)
    lo=max(tb[0],ta[0],tp[0],tpa[0])+max_offset+.3;hi=min(tb[-1],ta[-1],tp[-1],tpa[-1])-max_offset-.3
    if hi-lo<5:raise ValueError('insufficient shared IMU support')
    if anchor is None and static_bgB is None:raise ValueError('supply A bias anchor or explicit static Base gyro bias prior')
    anchored=anchor is not None
    if anchored and any(anchor.get(k) is None for k in ['gyro_bias_P','accel_bias_P']):raise ValueError('Stage A biases are not identified; cannot anchor B')
    bgP=None if not anchored else np.asarray(anchor['gyro_bias_P']);baP=None if not anchored else np.asarray(anchor['accel_bias_P'])
    fixed_bgB=None if anchored else np.asarray(static_bgB)
    def select(t,y,fraction):
        use=(t>lo+fraction[0]*(hi-lo))&(t<lo+fraction[1]*(hi-lo));return t[use],y[use]
    train=(.05,.65);valid=(.75,.95);tg,yg=select(tp,gp,train);tt,ya=select(tpa,ap,train)
    U,_,V=np.linalg.svd((gs(tg)-gs(tg).mean(0)).T@(yg-yg.mean(0)))
    C=U@np.diag([1,1,np.linalg.det(U@V)])@V;x=np.zeros(13);x[:3]=log(C)
    if anchored:
        x[6:9]=np.mean(gs(tg)-(yg-bgP)@C.T,axis=0)
        x[9:12]=np.mean(acc(tt)-(ya-baP)@C.T,axis=0)
    else:
        x[6:9]=np.mean(yg@C.T-gs(tg),axis=0);x[9:12]=np.mean(ya@C.T-acc(tt),axis=0)
    scales=np.r_[[.1]*3,[.1]*3,[.01]*3,[.1]*3,.01]
    labels=[f'{key}_{axis}' for key in ['rotation_rad','relative_lever_m','bgB_rad_s' if anchored else 'gyro_bias_difference_rad_s','baB_m_s2' if anchored else 'accel_bias_difference_m_s2'] for axis in 'xyz']+['relative_host_offset_s']
    def errors(z,tg,yg,tt,ya):
        C=exp(z[:3]);r=z[3:6];shift=z[12];w=gs(tt+shift)-(z[6:9] if anchored else fixed_bgB);alpha=gs(tt+shift,1)
        A=lever_matrix(w,alpha)
        if anchored:
            eg=(yg-bgP)@C.T-(gs(tg+shift)-z[6:9])
            ea=(ya-baP)@C.T-(acc(tt+shift)-z[9:12])-np.einsum('nij,j->ni',A,r)
        else:
            eg=yg@C.T-gs(tg+shift)-z[6:9]
            ea=ya@C.T-acc(tt+shift)-np.einsum('nij,j->ni',A,r)-z[9:12]
        return eg,ea
    def residual(z):
        eg,ea=errors(z,tg,yg,tt,ya);return np.r_[(eg/.004).ravel(),(ea/.08).ravel()]
    result=least_squares(residual,x,x_scale=scales,bounds=(np.r_[[-np.inf]*12,-max_offset],np.r_[[np.inf]*12,max_offset]),loss='soft_l1',max_nfev=150,ftol=1e-9,xtol=1e-9,gtol=1e-9)
    info=information(result,scales,residual,labels);z=result.x;C=exp(z[:3]);r=z[3:6];metrics={};residuals={}
    for label,block in [('train',train),('validation',valid)]:
        t1,y1=select(tp,gp,block);t2,y2=select(tpa,ap,block);eg,ea=errors(z,t1,y1,t2,y2)
        for kind,t,e in [('gyro',t1,eg),('accel',t2,ea)]:
            metrics[label+'_'+kind]=dict(count=len(t),vector_rmse=float(np.sqrt(np.mean(np.sum(e*e,axis=1)))))
            residuals[label+'_'+kind]=np.column_stack([t,e])
    output=dict(stage='B',status='candidate_not_independently_measured',optimizer_success=bool(result.success),parameters=z,
        T_IB_IP=transform(C,r),C_IB_IP=C,r_IB_IP_m=r,information=info,metrics=metrics,
        gyro_bias_B=z[6:9] if anchored else None,accel_bias_B=z[9:12] if anchored else None,
        gyro_bias_P=bgP,accel_bias_P=baP,
        relative_gyro_bias_combination=None if anchored else z[6:9],relative_accel_bias_combination=None if anchored else z[9:12],
        bias_anchor='Stage A Platform prior held; conditional covariance excludes anchor uncertainty' if anchored else 'Base static gyro prior held; individual accel biases remain a 3D gauge',
        effective_host_offset_P_to_B_s=float(z[12]),time_offset_at_search_bound=bool(abs(z[12])>.98*max_offset),
        T_B_IB=None,device_clock_offset='unavailable',world_stabilization='must be disabled externally; this module never commands the robot')
    output['continuous_imu_support']=support
    if not np.all(info['locally_identifiable'][:6]):output.update(T_IB_IP=None,r_IB_IP_m=None)
    if anchored:
        for key,slice_ in [('gyro_bias_B',slice(6,9)),('accel_bias_B',slice(9,12))]:
            if not np.all(info['locally_identifiable'][slice_]):output[key]=None
    if not info['locally_identifiable'][12]:output['effective_host_offset_P_to_B_s']=None
    if anchored and info['rank']==13:
        # Implicit first-order propagation of Stage A bias anchor uncertainty.
        # The A/B sessions must be independent conditional on constant biases.
        from scipy.optimize._numdiff import approx_derivative
        J=approx_derivative(residual,z,method='3-point');Janchor=np.zeros((len(J),6));C=exp(z[:3])
        Janchor[:3*len(tg),:3]=np.tile(-C,(len(tg),1))/.004
        Janchor[3*len(tg):,3:]=np.tile(-C,(len(tt),1))/.08
        weights=(1+residual(z)**2)**(-.25)
        sensitivity=-np.linalg.pinv(J*weights[:,None])@(Janchor*weights[:,None])
        output['parameter_sensitivity_to_A_bias_anchor']=sensitivity
        anchor_cov=anchor.get('information',{}).get('covariance')
        if anchor_cov is not None:
            anchor_cov=np.asarray(anchor_cov);indices=[6,7,8,9,10,11]
            total=np.asarray(info['covariance'])+sensitivity@anchor_cov[np.ix_(indices,indices)]@sensitivity.T
            output['covariance_including_A_bias_prior']=total
            output['cross_covariance_A_B']=anchor_cov[:,indices]@sensitivity.T
    return output,residuals


def derive_base(stage_a,stage_b,T_B_P):
    if stage_a.get('T_P_IP') is None or stage_b.get('T_IB_IP') is None:raise ValueError('unidentified transform cannot be composed')
    return compose_base(stage_a['T_P_IP'],T_B_P,stage_b['T_IB_IP'])


def derive_base_uncertainty(stage_a,stage_b,T_B_P):
    """Propagate A/B covariance and their shared-anchor correlation to Base pose.

    Does not include unknown physical FK geometry error or bias drift between runs.
    """
    T=derive_base(stage_a,stage_b,T_B_P);ca=stage_a['information']['covariance'];cb=stage_b.get('covariance_including_A_bias_prior')
    output=dict(T_B_IB=T,covariance=None,
        effective_host_offset_B_to_FK_s=stage_a['effective_host_offset_P_to_FK_s']-stage_b['effective_host_offset_P_to_B_s'],
        uncertainty_scope='first-order conditional A/B covariance, shared anchor correlation; excludes actual FK/extrinsic geometry error and inter-session bias drift')
    if ca is None or cb is None:return output
    from scipy.optimize._numdiff import approx_derivative
    xa=np.asarray(stage_a['parameters']);xb=np.asarray(stage_b['parameters']);cross=np.asarray(stage_b['cross_covariance_A_B'])
    joint=np.block([[np.asarray(ca,float),cross],[cross.T,np.asarray(cb,float)]])
    def output_error(x):
        A=transform(exp(x[:3]),x[3:6]);B=transform(exp(x[16:19]),x[19:22]);t=compose_base(A,T_B_P,B)
        return np.r_[log(t[:3,:3]@T[:3,:3].T),t[:3,3]-T[:3,3],x[15]-x[28]]
    J=approx_derivative(output_error,np.r_[xa,xb],method='3-point');cov=J@joint@J.T
    output.update(covariance=cov,covariance_order='left_rotation_B_rad,lever_B_m,effective_host_offset_s',standard_deviation=np.sqrt(np.maximum(0,np.diag(cov))))
    return output
