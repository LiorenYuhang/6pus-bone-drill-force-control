"""Offline stage A/B real-log entry. Raw logs and control source stay read-only."""
import argparse,json
from pathlib import Path
import numpy as np
from common import save,rows_channel,load_session,log,transform
from prepare import prepare,check_rigid_fk
from stage_a import fit as fit_a
from stage_b import fit as fit_b,derive_base,derive_base_uncertainty


def plots(out,result,residuals):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axes=plt.subplots(2,2,figsize=(12,6),sharex=False)
    for row,kind in enumerate(['gyro','accel']):
        for col,label in enumerate(['train','validation']):
            data=residuals[label+'_'+kind];axes[row,col].plot(data[:,0],data[:,-3:]);axes[row,col].set_title(label+' '+kind+' residual');axes[row,col].set_ylabel('rad/s' if kind=='gyro' else 'm/s²');axes[row,col].grid(alpha=.3)
    fig.suptitle('Nominal FK consistency residuals; not installation accuracy');fig.tight_layout();fig.savefig(out/'residuals.png',dpi=160);plt.close(fig)
    info=result['information'];fig,axes=plt.subplots(1,2,figsize=(10,4))
    axes[0].semilogy(info['normalized_singular_values'],'o-');axes[0].set_title('Normalized data information spectrum');axes[0].grid(alpha=.3)
    corr=info['correlation']
    if corr is not None:
        im=axes[1].imshow(corr,vmin=-1,vmax=1,cmap='coolwarm');fig.colorbar(im,ax=axes[1]);axes[1].set_title('Conditional parameter correlation')
    else:axes[1].text(.1,.5,'Rank deficient: full covariance unavailable');axes[1].axis('off')
    fig.tight_layout();fig.savefig(out/'information.png',dpi=160);plt.close(fig)


def run(session,out,stage='A',anchor_path=None,knot_s=.15,stride=4):
    out=Path(out);out.mkdir(parents=True,exist_ok=False)
    if stage=='A':
        data,origin,spline=prepare(session,out,knot_s)
        g=rows_channel(data.platform,'angular_velocity',origin,stride);a=rows_channel(data.platform,'linear_acceleration',origin,stride)
        result,residuals=fit_a(spline,g,a)
        result['frame_support']=dict(start_s=spline.start,end_s=spline.end,knot_spacing_s=knot_s,fit_imu_stride=stride,
            selected_continuous_segment_only=True,smoothing_noncausal=True,validation_gap_scope='fixed encoder-only spline crosses segment boundary locally; separated inertial fit/validation, not independent FK truth')
        bg=rows_channel(data.base,'angular_velocity',origin)[1];ba=rows_channel(data.base,'linear_acceleration',origin)[1]
        result['base_stationarity_diagnostic']=dict(gyro_mean_rad_s=bg.mean(0),gyro_std_rad_s=bg.std(0),accel_mean_m_s2=ba.mean(0),accel_std_m_s2=ba.std(0),
            mechanical_fixation='requires onsite confirmation; Base raw IMU extrinsics not treated as known')
        result['gyro_bias_B_under_fixed_base_assumption']=bg.mean(0)
        result['accel_bias_B']=None
        result['Base_bias_limit']='only stationary gyro mean; static accel bias/gravity projection cannot be separated without Base mounting'
    else:
        data,origin,spline=prepare(session,out,knot_s)
        anchor=None if anchor_path is None else json.loads(Path(anchor_path).read_text())
        channels=[rows_channel(rows,name,origin,stride) for rows,name in [(data.base,'angular_velocity'),(data.platform,'angular_velocity'),(data.base,'linear_acceleration'),(data.platform,'linear_acceleration')]]
        channels=[(t[(t>=spline.start)&(t<=spline.end)],y[(t>=spline.start)&(t<=spline.end)]) for t,y in channels]
        if anchor is None:raise ValueError('real B requires accepted A bias anchor; synthetic script separately exercises relative-only gauge')
        # FK checks are necessary: the rigid-pair model is invalid if the robot moves internally.
        # Check every unsmoothed FK snapshot, so smoothing cannot hide internal motion.
        with np.load(out/'fk_continuous.npz') as z:q=dict(p=z['p_fk'],R=z['R_fk'])
        p0=np.median(q['p'],axis=0);R0=q['R'][0]
        rigid=dict(position_peak_to_peak_m=np.ptp(q['p'],axis=0),rotation_max_from_start_rad=max(np.linalg.norm(log(R@R0.T)) for R in q['R']))
        result,residuals=fit_b(*channels,anchor=anchor,knot_s=knot_s)
        result['rigid_configuration_diagnostic']=rigid
        result['raw_encoder_rigidity_diagnostic']=check_rigid_fk(session)
        # 0.5 mm/0.5deg are model-use tolerances, not motor protections. Do not fit nonrigid data as rigid.
        if np.linalg.norm(rigid['position_peak_to_peak_m'])>.0005 or rigid['rotation_max_from_start_rad']>np.deg2rad(.5):
            result.update(status='INVALID_RIGID_PAIR_MODEL',T_IB_IP=None,T_B_IB=None)
        else:
            R=RotationMean(q['R']);T_B_P=transform(R,p0);result['T_B_P_measured']=T_B_P
            if result['T_IB_IP'] is not None and anchor.get('T_P_IP') is not None:
                result['T_B_IB']=derive_base(anchor,result,T_B_P)
                result['base_composition']=derive_base_uncertainty(anchor,result,T_B_P)
    result.update(input_source=data.source,time_origin_ns=origin,raw_read_issues=data.issues,raw_data_modified=False,
        hardware_write_count=0,source='historical real hardware data offline analysis',calibration_applied_to_eskf=False)
    save(out/'result.json',result)
    candidate=dict(status='candidate_not_measured_do_not_enable_full_eskf',C_P_IP=None,l_P_m=None,C_B_IB=None,l_B_m=None,
        calibration_result_path=str((out/'result.json').resolve()))
    if stage=='A':candidate.update(C_P_IP=result['C_P_IP'],l_P_m=result['l_P_m'])
    else:
        candidate.update(C_P_IP=anchor.get('C_P_IP'),l_P_m=anchor.get('l_P_m'))
        if result.get('T_B_IB') is not None:
            T=np.asarray(result['T_B_IB']);candidate.update(C_B_IB=T[:3,:3],l_B_m=T[:3,3])
    save(out/'eskf_extrinsics_candidate.json',candidate)
    for key,value in residuals.items():np.savetxt(out/(key+'_residual.csv'),value,delimiter=',',header='t_s,'+','.join(f'column_{i}' for i in range(1,value.shape[1])),comments='')
    plots(out,result,residuals)
    if result['information']['covariance'] is not None:np.savetxt(out/'parameter_covariance.csv',result['information']['covariance'],delimiter=',')
    np.savetxt(out/'fisher.csv',result['information']['fisher'],delimiter=',')
    print('CALIBRATION_RESULT',out.resolve(),flush=True)
    return result


def RotationMean(R):
    from scipy.spatial.transform import Rotation
    return Rotation.from_matrix(R).mean().as_matrix()


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('session',type=Path);p.add_argument('--out',required=True,type=Path);p.add_argument('--stage',choices=['A','B'],default='A');p.add_argument('--anchor',type=Path);p.add_argument('--knot-s',type=float,default=.15);p.add_argument('--stride',type=int,default=4);a=p.parse_args()
    if a.stride<1 or not .06<=a.knot_s<=1.:p.error('positive stride and 0.06..1s knot spacing required')
    run(a.session,a.out,a.stage,a.anchor,a.knot_s,a.stride)
