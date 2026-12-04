"""Write machine-readable comparisons; no new hardware outcomes are inferred."""
import bootstrap21
from bootstrap21 import ROOT
from replay21 import A
import argparse,csv,json
from pathlib import Path
import numpy as np
from scipy.signal import welch
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


def main():
    p=argparse.ArgumentParser();p.add_argument('--root',type=Path,required=True);a=p.parse_args();out=a.root/'analysis';out.mkdir(exist_ok=False)
    replay=A.load(a.root/'replay/metrics.json');sim=A.load(a.root/'simulation/metrics.json');rows=[]
    baseline=next(x for x in replay if x['method']=='G2')
    for r in replay:
        for i,axis in enumerate('XYZ'):
            lag=r['request_to_reference_lag'][i]
            rows.append(dict(method=r['method'],axis=axis,reference_RMSE_mm=r['request_to_reference_RMSE_mm'][i],
                change_vs_G2_percent=100*(1-r['request_to_reference_RMSE_mm'][i]/baseline['request_to_reference_RMSE_mm'][i]),
                reference_std_ratio=r['request_to_reference_std_ratio'][i],lag_ms=lag['lag_ms'],lag_corr=lag['correlation'],
                future_uses=r['future_uses'],peak_velocity_mm_s=r['peak_velocity_mm_s'],peak_acceleration_mm_s2=r['peak_acceleration_mm_s2'],
                acceleration_over95_fraction=r['acceleration_over95_fraction'],qmin_m=r['qmin_m'],qmax_m=r['qmax_m'],
                max_compute_ms=r['compute_ms']['max'],measured_hardware_outcome_changed=False))
    A.csvsave(out/'axis_ablation.csv',rows)
    fig,axs=plt.subplots(2,3,figsize=(16,8));methods=[r['method'] for r in replay]
    for i,axis in enumerate('XYZ'):
        axs[0,i].bar(methods,[r['request_to_reference_RMSE_mm'][i] for r in replay]);axs[0,i].set_title(axis+' original-request/reference RMSE mm')
        axs[1,i].bar(methods,[r['R_request_to_reference_RMS_deg'][i] for r in replay]);axs[1,i].set_title(['Roll','Pitch','Yaw'][i]+' reference error deg')
    for ax in axs.flat:ax.tick_params(axis='x',rotation=60);ax.grid(axis='y',alpha=.3)
    fig.tight_layout();fig.savefig(out/'ablation_metrics.png',dpi=150);plt.close(fig)
    # Recorded G2 FK is plotted independently at its actual feedback timestamp.
    session=ROOT/'results/dual_imu_6pus_state_estimation/Stage_G2_real_20261129_170402'
    tracking=A.read(session/'control/tracking.jsonl');details=A.read(session/'control/parent_reference_details.jsonl');by={x['command_seq']:x for x in details}
    measured=[]
    for r in tracking:
        aa=by[r['command_seq']]['attitude']
        if aa.get('stage_e_mode')!='six_dof':continue
        measured.append(dict(feedback_host_ns=r['ns'],command_seq=r['command_seq'],original_G2_FK_m_rad=r['actual_pose_m_rad'],
            original_G2_dispatched_m_rad=r['target_pose_m_rad'],input_source='encoder-based FK estimate, original G2 hardware only'))
    A.csvsave(out/'original_measured_FK_context.csv',measured)
    acc=[]
    for r in sim:
        x=np.load(a.root/'simulation'/(r['method']+'.npz'))['values'];dt=np.diff(x[:,0]);
        avB=np.diff(x[:,1:4],axis=0)/dt[:,None];avP=np.diff(x[:,7:10],axis=0)/dt[:,None]
        accelerationB=np.diff(avB,axis=0)/(.5*(dt[1:]+dt[:-1]))[:,None];accelerationP=np.diff(avP,axis=0)/(.5*(dt[1:]+dt[:-1]))[:,None]
        select=(x[2:,0]>=10)&(x[2:,0]<=31)
        for i,axis in enumerate('XYZ'):
            f,b=welch(accelerationB[select,i],fs=50,nperseg=400);_,v=welch(accelerationP[select,i],fs=50,nperseg=400);band=(f>=.2)&(f<2)
            acc.append(dict(method=r['method'],axis=axis,model_world_RMS_mm=r['world_platform_RMS_mm'][i],
                model_acceleration_output_input_ratio_02_2Hz=float(np.sqrt(sum(v[band])/sum(b[band]))),scope='known synthetic truth, NOT measured new IMU response'))
    A.csvsave(out/'simulation_inertial_response.csv',acc)
    real=A.load(session/'analysis_20261129_review02/summary.json')
    A.csvsave(out/'original_measured_IMU_acceleration_context.csv',real['acceleration'])
    A.save(out/'scope_and_results.json',dict(replay_source=str(session),training_prefix_seconds=12.5,held_out_cycles=623,
        software_complete=all(r['complete'] for r in replay),replay_future_uses=sum(r['future_uses'] for r in replay),
        actual_G2_hold_result=real['hold_and_origin'],new_real_hardware_trial=False,hardware_write_count=0,
        measured_IMU_response_under_new_commands='UNAVAILABLE: no new hardware, frozen replay cannot provide it',
        translation_truth='unavailable for real runs; synthetic truth applies only to simulation',
        negative_results_preserved=['Stage_G21_offline_20261129_01','Stage_G21_offline_20261129_02','Stage_G21_offline_20261129_03','Stage_G21_offline_20261129_04']))

if __name__=='__main__':main()
