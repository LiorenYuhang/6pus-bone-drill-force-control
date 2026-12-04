"""Offline entry point. No ROS imports, subprocess drivers, or serial access."""
import argparse,csv,json,os,time
from pathlib import Path
import numpy as np
from reuse import ROOT,serializable
from data import load,prepare_fk
from calibration import static_statistics,installation_diagnostic
from replay import run,METHODS,noise_from_static
from synthetic import make
from evaluate import analyze,plots,windows_from_run
from observability import endpoint_gram,conditional_bias_regression
from model import Extrinsics


def save_fk(path,obs,info):
    (path/'fk_preparation.json').write_text(json.dumps(serializable(info),indent=2)+'\n')
    with (path/'fk_observations.jsonl').open('x') as f:
        for r in obs:f.write(json.dumps(serializable(r))+'\n')


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--out',required=True,type=Path)
    parser.add_argument('--mode',choices=['causal','offline_linear'],default='causal')
    parser.add_argument('--synthetic-seconds',type=float,default=12.)
    parser.add_argument('--extrinsics-json',type=Path,help='Real measured C_B_IB,C_P_IP,l_B_m,l_P_m,status=measured; never generated from the rejected diagnostic')
    parser.add_argument('--only',nargs='+',choices=['synthetic_nominal','synthetic','e0','m1_original','m1_regression'])
    args=parser.parse_args();out=args.out.resolve();out.mkdir(parents=True,exist_ok=False)
    root=ROOT/'results/dual_imu_6pus_state_estimation'
    e0path=root/'e0_20261126_140308_600495';old=root/'M1_real_20261126_200236';new=root/'M1_regression_20261127_123150'
    e0=load(e0path,'e0');stats=static_statistics(e0path,30.)
    supplied=None
    if args.extrinsics_json:
        supplied=Extrinsics(**json.loads(args.extrinsics_json.read_text()))
        if supplied.status!='measured':raise ValueError('real input requires measured extrinsics')
        stats['extrinsics']=serializable(vars(supplied))
    (out/'initialization.json').write_text(json.dumps(stats,indent=2)+'\n')
    (out/'parameters.json').write_text(json.dumps(serializable(dict(
        calibrated_effective_noise=vars(noise_from_static(stats)),nis_pose_threshold=22.4577444848,
        nis_scalar_norm_threshold=16.,gyro_norm_low_snr_sigma=3.,max_imu_age_ms=25.,
        real_fk_student_t_nu=5.,
        degraded_acceleration_model_density=.20,degraded_angular_acceleration_model_density=.50,
        degraded_gyro_norm_model_sigma=.01,pose_model_floor_m=.00010,pose_model_floor_deg=.10,
        tuning_status='engineering priors fixed before full real replay; not estimated hardware precision',
        real_extrinsics=stats['extrinsics'])),indent=2)+'\n')
    diagnostics=installation_diagnostic(old,new,stats)
    (out/'installation_diagnostic.json').write_text(json.dumps(diagnostics,indent=2)+'\n')
    results={};chosen=args.only or ['synthetic_nominal','synthetic','e0','m1_original','m1_regression']
    for name in chosen:
        print('PREPARING',name,flush=True);start=time.perf_counter();truth=None;extrinsics=None
        if name.startswith('synthetic'):
            data,extrinsics,truth,biases=make(stats,args.synthetic_seconds,stress=name=='synthetic',base_motion=name=='synthetic')
            data.metadata={'geometry':e0.metadata['geometry']}
        elif name=='e0':data=e0;extrinsics=supplied
        else:data=load(old if name=='m1_original' else new,name);extrinsics=supplied
        directory=out/name;directory.mkdir();obs,info=prepare_fk(data,e0,args.mode);save_fk(directory,obs,info)
        (directory/'input_metadata.json').write_text(json.dumps(serializable(dict(source=data.source,issues=data.issues,metadata=data.metadata)),indent=2)+'\n')
        (directory/'conditional_bias_observability.json').write_text(json.dumps(conditional_bias_regression(obs),indent=2)+'\n')
        if truth is not None:
            np.savez_compressed(directory/'truth.npz',stamp_ns=np.array([r['stamp'] for r in truth],np.int64),p=np.array([r['p'] for r in truth]),v=np.array([r['v'] for r in truth]),R=np.array([r['R'] for r in truth]),omega=np.array([r['omega'] for r in truth]))
            (directory/'synthetic_parameters.json').write_text(json.dumps(serializable(dict(extrinsics=vars(extrinsics),biases=biases,seed=7,base_motion=name=='synthetic',outlier_and_dropout=name=='synthetic')),indent=2)+'\n')
            (directory/'local_observability.json').write_text(json.dumps(endpoint_gram(extrinsics,truth),indent=2)+'\n')
        windows={} if name.startswith('synthetic') or name=='e0' else windows_from_run(old if name=='m1_original' else new)
        bymethod={}
        for method in METHODS:
            print('RUNNING',name,method,len(data.base),'IMU outputs',flush=True)
            validation_start=e0.base[0]['monotonic_ns']+30_000_000_000 if name=='e0' else None
            run(data,obs,stats,directory/method,method,args.mode,extrinsics,validation_start)
            bymethod[method]=analyze(directory/method,truth,windows)
            print('DONE',name,method,flush=True)
        plots(directory,bymethod,obs,truth);results[name]=bymethod
        print('DATASET_SECONDS',name,round(time.perf_counter()-start,3),flush=True)
    (out/'comparison.json').write_text(json.dumps(serializable(results),indent=2)+'\n')
    with (out/'comparison.csv').open('x',newline='') as f:
        w=csv.writer(f);w.writerow(['dataset','method','status','outputs','output_hz','pre_update_position_rms_m','pre_update_attitude_rms_rad','synthetic_truth_position_rms_m','accepted_fk','rejected_fk','gyro_norm_updates','runtime_s'])
        for dataset,methods in results.items():
            for method,r in methods.items():
                m=r.get('metadata',r);pred=r.get('pre_update_position_residual_m') or {};rot=r.get('pre_update_attitude_residual_rad') or {};true=r.get('synthetic_truth',{}).get('position_m') or {}
                w.writerow([dataset,method,m.get('status'),r.get('state_count'),m.get('output_hz'),pred.get('rms'),rot.get('rms'),true.get('rms'),r.get('accepted_fk'),r.get('rejected_fk'),m.get('gyro_norm_updates'),m.get('runtime_s')])
    (out/'run_metadata.json').write_text(json.dumps(dict(mode=args.mode,datasets=chosen,hardware_write_count=0,
        safety='offline Python only; no ROS/serial import or driver invocation',geometry='existing nominal CAD, unchanged',
        causal_semantics='subscriber arrival, per-axis source availability, bounded causal ZOH; no fitted timestamp shift',
        extrinsics_configuration_path=str(args.extrinsics_json.resolve()) if args.extrinsics_json else None,
        output_semantics='200Hz source-time output, not a real-time hardware execution claim'),indent=2)+'\n')
    print('RESULT_DIRECTORY',out,flush=True)


if __name__=='__main__':main()
