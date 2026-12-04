"""E0 statistics and conditional identifiability checks, no calibration fiction."""
import csv,json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from scipy.signal import savgol_filter
from reuse import load_jsonl,channel


def static_statistics(session,seconds=30.):
    session=Path(session);result={'training_session':str(session.resolve()),'training_seconds':seconds,
        'accel_bias_status':'unidentifiable from one static attitude; never subtract the gravity-bearing mean',
        'continuous_density_status':'effective Cov_sample*median_dt only under independent sample assumption; not identified physical white PSD',
        'extrinsics':{'C_B_IB':None,'C_P_IP':None,'l_B_m':None,'l_P_m':None,'status':'unavailable'}}
    for name in ['base','platform']:
        rows,issues=load_jsonl(session/(name+'_imu.jsonl'));start=rows[0]['monotonic_ns'];stop=start+int(seconds*1e9)
        result[name]={'read_issues':issues}
        for c in ['angular_velocity','linear_acceleration']:
            values=[];stamps=[]
            for r in rows:
                if r['monotonic_ns']>stop:break
                v,ok=channel(r,c)
                if ok:values.append(v);stamps.append(r['monotonic_ns'])
            x=np.array(values);dt=float(np.median(np.diff(stamps))*1e-9);cov=np.cov(x,rowvar=False,ddof=1)
            result[name][c]=dict(count=len(x),mean=x.mean(0).tolist(),sample_covariance=cov.tolist(),
                median_dt_s=dt,effective_psd_under_iid=(cov*dt).tolist(),
                lag1=[float(np.corrcoef(x[:-1,i],x[1:,i])[0,1]) for i in range(3)])
        result[name]['gyro_bias']=result[name]['angular_velocity']['mean']
        result[name]['accel_bias']=None
        result[name]['gravity_plus_bias_norm_m_s2']=float(np.linalg.norm(result[name]['linear_acceleration']['mean']))
    return result


def gyro_pairs(csv_path,bias):
    rows=list(csv.DictReader(Path(csv_path).open()));x=[];y=[];stamp=[]
    for r in rows:
        try:
            g=np.array([float(r['platform_angular_velocity_'+a]) for a in 'xyz'])-bias
            R=Rotation.from_euler('xyz',[float(r['pose_'+str(i)]) for i in [4,5,6]]).as_matrix()
            w=R.T@np.array([float(r['omega_B_rad_s_'+str(i)]) for i in [1,2,3]])
            if np.isfinite(g).all() and np.isfinite(w).all():x.append(g);y.append(w);stamp.append(int(r['state_stamp_ns']))
        except (ValueError,KeyError):continue
    # Explicitly noncausal calibration diagnostic, never used by causal replay.
    return np.array(stamp,np.int64),savgol_filter(np.array(x),61,3,axis=0),savgol_filter(np.array(y),61,3,axis=0)


def installation_diagnostic(old,new,stats):
    bias=np.array(stats['platform']['gyro_bias']);suffix='analysis/derivatives/dynamic_comparison.csv'
    t,x,y=gyro_pairs(Path(old)/'trials/M1-B-X'/suffix,bias)
    U,s,V=np.linalg.svd(y.T@x);C=U@np.diag([1,1,np.linalg.det(U@V)])@V
    fisher=sum(np.dot(a,a)*np.eye(3)-np.outer(a,a) for a in y)
    output=dict(training='old M1-B-X only; 305ms centered smoothing; conditional stationary Base',
        candidate_C_P_IP=C.tolist(),singular_values_cross=s.tolist(),rotation_information_eigenvalues=np.linalg.eigvalsh(fisher).tolist(),
        training_rmse_rad_s=float(np.sqrt(np.mean(np.sum((x@C.T-y)**2,axis=1)))),heldout={},
        C_B_IB_status='unidentifiable: Base not independently rotated; common heading/mounting gauge unresolved',
        lever_arm_status='not identifiable independently of gravity, mounting, bias and nominal FK from these translation trials',
        candidate_used_by_estimator=False,acceptance='REJECTED_AS_CALIBRATION: large held-out residual and no independent frame/lever-arm validation')
    # Timing profile is diagnostic only: do not silently shift raw replay timestamps.
    elapsed=(t-t[0])*1e-9;profiles=[]
    for shift in np.linspace(-.05,.05,21):
        query=elapsed+shift;mask=(query>=elapsed[0])&(query<=elapsed[-1])
        xx=np.column_stack([np.interp(query[mask],elapsed,x[:,i]) for i in range(3)])
        profiles.append(dict(shift_s=float(shift),rmse_rad_s=float(np.sqrt(np.mean(np.sum((xx@C.T-y[mask])**2,axis=1))))))
    output['timing_profile_no_shift_applied']=profiles
    for trial in ['M1-B-X','M1-B-Y','M1-B-Z']:
        _,xx,yy=gyro_pairs(Path(new)/'trials'/trial/suffix,bias)
        rms=float(np.sqrt(np.mean(np.sum((xx@C.T-yy)**2,axis=1))));signal=float(np.sqrt(np.mean(np.sum(yy*yy,axis=1))))
        output['heldout'][trial]=dict(rmse_rad_s=rms,fk_signal_rms_rad_s=signal,relative_residual=rms/signal)
    return output
