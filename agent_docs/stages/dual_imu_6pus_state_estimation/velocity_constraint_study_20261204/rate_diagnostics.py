"""Error temporal correlation, covariance scale and FK differential checks."""
from argparse import ArgumentParser
from pathlib import Path
from unittest.mock import patch

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

from benchmark import QUIET, RawFK, axis_rms, write_json
from candidate import CandidateSettings
from evaluate_formal_disturbance import read_json
from evaluate_velocity import HOLDOUT, acquisition, read_variant, replay
from identify import pose_rows
from scenarios import STEP, calibration
from velocity_fusion import VelocityFusion


def lag1(z, adjacent):
    before,after=z[:-1][adjacent].copy(),z[1:][adjacent].copy()
    before-=before.mean(0)
    after-=after.mean(0)
    var=np.sqrt(np.sum(before**2,axis=0)*np.sum(after**2,axis=0))
    return np.divide(np.sum(before*after,axis=0),var,out=np.full(3,np.nan),where=var>0.)


def regime_diagnostics(truth):
    outputs={}
    for label in HOLDOUT:
        with np.load(truth/f'{label}.npz') as z:
            time=z['query_ns']
            result={}
            for phase in ('dynamic','reversal','low_speed','cruise','accelerating','quiet'):
                mask=z[f'phase_{phase}']
                if mask.sum()<10:
                    continue
                keep=mask[1:]&mask[:-1]&(np.diff(time)==20_000_000)
                row={}
                for key in ('A','B','C','D'):
                    rate=z[f'{key}_anchor_velocity']
                    nominal=z[f'{key}_anchor_velocity_sigma_mm_s']
                    state=z[f'{key}_velocity']
                    posterior=z[f'{key}_velocity_sigma_mm_s']
                    row[key]=dict(lag1_velocity_error_corr=lag1(rate,keep) if keep.sum()>5 else None,
                       empirical_anchor_rmse_mm_s=axis_rms(rate[mask]),
                       nominal_anchor_sd_rms_mm_s=axis_rms(nominal[mask]),
                       anchor_scaled_rms_with_4mm_s_floor=axis_rms(rate[mask]/np.hypot(nominal[mask],4.)),
                       posterior_scaled_rms=axis_rms(state[mask]/posterior[mask]),
                       anchor_angular_rmse_deg_s=axis_rms(z[f'{key}_anchor_angular_velocity'][mask]),
                       gyro_angular_rmse_deg_s=axis_rms(z[f'{key}_gyro_angular_velocity'][mask]),
                       posterior_rate_p95_mm_s=np.percentile(np.linalg.norm(state[mask],axis=1),95))
                result[phase]=dict(samples=int(mask.sum()),branches=row)
            outputs[label]=result
    return outputs


def differential():
    cal,geo=calibration()
    model=RawFK(cal,geo).geometry.baseline
    q=np.asarray(model.kin.inverse_kinematics([.001,-.002,.132,.035,-.065,.09]))
    qd=np.array([.004,-.005,.006,.003,-.004,.005])
    offset=np.array([-.6,.5,1.,-.6,.1,.35])*STEP
    h=1e-4
    results=[]
    for time in (-h,0.,h):
        qi=q+qd*time
        f,j,*_=pose_rows(model,qi)
        perturbed,*_=pose_rows(model,qi+offset)
        results.append((np.linalg.solve(j,np.eye(6)), np.asarray(perturbed.position_m)-f.position_m,
                        np.asarray(f.position_m)))
    D=results[1][0]
    predicted=D@qd
    direct=(results[2][2]-results[0][2])/(2*h)
    np.testing.assert_allclose(predicted[:3],direct,atol=3e-8)
    raw_deviation=(results[2][1]-results[0][1])/(2*h)
    correction=((results[2][0]-results[0][0])@offset/(2*h))[:3]
    assert np.linalg.norm(raw_deviation-correction)<1e-7
    return dict(v_fd_error_m_s=np.linalg.norm(direct-predicted[:3]),
        constant_joint_error_fd_velocity_mm_s=1000*raw_deviation,
        constant_joint_error_dDdt_velocity_mm_s=1000*correction,
        model_error_mm_s=np.linalg.norm(raw_deviation-correction)*1000)


def same_reduced_path(selection):
    cal,geo=calibration()
    selected=read_variant(read_json(selection)['selected'])
    if selected.policy.use_rate:
        return None
    case=HOLDOUT['nominal']
    imu,joints,t,q,qb0,*_=acquisition(case,cal)
    q=q[t<8]
    choice={'D':selected}
    fresh=replay(imu,joints,q,qb0,cal,geo,choice,QUIET)['D']
    setting=CandidateSettings(accel_weight=selected.accel_weight,fixed_fk_steps=selected.fixed_fk_steps,
                             accel_bias=selected.accel_bias,lever_arms=selected.lever_arms)
    with patch('evaluate_velocity.estimator_for',
               side_effect=lambda *_:VelocityFusion(cal,geo,setting,selected.policy)):
        experimental=replay(imu,joints,q,qb0,cal,geo,choice,QUIET)['D']
    largest=0.
    for a,b in zip(fresh,experimental):
        assert a['valid']==b['valid']
        if a['valid']:
            for key in ('r_bp','p_bp_m','v_bp_m_s'):
                diff=np.abs(np.asarray(a[key])-b[key])
                largest=max(largest,float(np.max(diff)))
                np.testing.assert_allclose(a[key],b[key],atol=1e-14,rtol=1e-12)
    return dict(queries=len(q),max_output_coordinate_difference=largest)


def run(out,truth,selection):
    phases=regime_diagnostics(truth)
    write_json(out/'rate_diagnostics.json',dict(hardware_write_count=0,regimes=phases,
        differential=differential(),reduced_implementation_equivalence=same_reduced_path(selection)))
    fig,axs=plt.subplots(2,1,figsize=(10,7),sharex=True,layout='constrained')
    # Keep both panels aligned to the full fixed-case list, including empty phases.
    for ax,phase in zip(axs,('reversal','cruise')):
        for name in ('A','B','C','D'):
            ax.plot(range(len(phases)),[v[phase]['branches'][name]['posterior_rate_p95_mm_s']
                    if phase in v else np.nan for v in phases.values()],'o-',label=name)
        ax.set_ylabel(f'{phase.capitalize()} error P95 (mm/s)')
        ax.grid(alpha=.2)
    axs[0].legend(ncols=4)
    axs[-1].set_xticks(range(len(phases)),list(phases),rotation=25,ha='right')
    fig.savefig(out/'reversal_velocity_p95.png',dpi=155)
    plt.close(fig)


if __name__=='__main__':
    cli=ArgumentParser(description=__doc__)
    cli.add_argument('--out',required=True,type=Path)
    cli.add_argument('--truth',required=True,type=Path)
    cli.add_argument('--selection',required=True,type=Path)
    args=cli.parse_args()
    args.out.mkdir(parents=True,exist_ok=False)
    run(args.out,args.truth,args.selection)
