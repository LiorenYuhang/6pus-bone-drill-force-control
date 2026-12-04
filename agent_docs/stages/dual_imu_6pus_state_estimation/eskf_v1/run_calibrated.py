"""Offline real-data comparison with one fixed dual-IMU calibration bundle.

Uses existing FK/replay/21D model; retains 12D degradation as a separate result.
Causal mode retains source availability, and records host offset estimates without
backdating arrivals or silently using future samples.
"""
import argparse,csv,json,sys
from pathlib import Path
import numpy as np
from reuse import ROOT,serializable
from data import load,prepare_fk
from calibration import static_statistics
from replay import run
from model import Extrinsics
from evaluate import analyze,plots,windows_from_run

KEYS=['C_B_IB','C_P_IP','l_B_m','l_P_m','status']


def calibrated_inputs(bundle,stats):
    import copy
    extrinsics=Extrinsics(**{k:bundle[k] for k in KEYS})
    result=copy.deepcopy(stats)
    for sensor,suffix in [('base','B'),('platform','P')]:result[sensor]['gyro_bias']=bundle['biases']['gyro_bias_'+suffix]
    result['calibrated_bias']=bundle['biases']
    return extrinsics,result


def main():
    p=argparse.ArgumentParser();p.add_argument('--extrinsics-json',type=Path,required=True);p.add_argument('--out',type=Path,required=True)
    p.add_argument('--reuse-baselines',type=Path);p.add_argument('--stage-b',type=Path,required=True);p.add_argument('--only',nargs='+',choices=['e0','m1','stage_a','stage_b']);a=p.parse_args()
    bundle=json.loads(a.extrinsics_json.read_text());out=a.out.resolve();out.mkdir(parents=True,exist_ok=False)
    root=ROOT/'results/dual_imu_6pus_state_estimation'
    sessions=dict(e0=root/'e0_20261126_140308_600495',m1=root/'M1_regression_20261127_123150',
        stage_a=root/'extrinsic_calibration/A_rx_batch_real_20261127_223300',stage_b=a.stage_b)
    static=load(sessions['e0']);original_stats=static_statistics(sessions['e0'],30.)
    ext,stats=calibrated_inputs(bundle,original_stats)
    (out/'configuration.json').write_text(json.dumps(serializable(dict(bundle=bundle,source=str(a.extrinsics_json.resolve()),
        fixed_installation=True,offset_policy='causal arrival timeline unchanged; effective offsets recorded, not backdated without a delayed-state model',
        mode='causal',hardware_write_count=0)),indent=2))
    comparison={}
    for name in a.only or sessions:
        print('PREPARE',name,flush=True);data=load(sessions[name],name);d=out/name;d.mkdir()
        obs,info=prepare_fk(data,static,'causal')
        (d/'fk_preparation.json').write_text(json.dumps(serializable(info)))
        with (d/'fk_observations.jsonl').open('x') as f:
            for r in obs:f.write(json.dumps(serializable(r))+'\n')
        metrics={};windows=windows_from_run(sessions[name]) if name=='m1' else None
        for label,method,geometry in [('fk_only','fk_only',None),('cv_fk','cv_fk',None),('dual_fk','dual_fk',ext),('eskf21','eskf_v1',ext),('eskf12','eskf_v1',None)]:
            print('RUN',name,label,flush=True)
            if a.reuse_baselines and label!='eskf21':
                source=(a.reuse_baselines/name/label).resolve()
                (d/label).symlink_to(source,target_is_directory=True)
                metrics[label]=json.loads((source/'metrics.json').read_text())
                continue
            inputs=stats if geometry is not None else original_stats
            start=data.base[0]['monotonic_ns']+30_000_000_000 if name=='e0' else None
            run(data,obs,inputs,d/label,method,'causal',geometry,start,robust_pose=label=='eskf21')
            metrics[label]=analyze(d/label,windows=windows)
        plots(d,metrics,obs);comparison[name]=metrics
    (out/'comparison.json').write_text(json.dumps(serializable(comparison),indent=2))
    with (out/'comparison.csv').open('x') as f:
        w=csv.writer(f);w.writerow(['dataset','method','state_dimension','outputs','output_hz','pre_update_position_rms_m','pre_update_rotation_rms_rad','accepted_fk','rejected_fk','future_uses','velocity_rms_x','velocity_rms_y','velocity_rms_z'])
        for name,methods in comparison.items():
            for method,m in methods.items():
                meta=m['metadata'];dim=m.get('internal_covariance',{}).get('dimension',0)
                w.writerow([name,method,dim,m['state_count'],meta['output_hz'],(m['pre_update_position_residual_m'] or {}).get('rms'),
                    (m['pre_update_attitude_residual_rad'] or {}).get('rms'),m['accepted_fk'],m['rejected_fk'],meta['future_input_use_count'],*m['velocity_rms_m_s']])
    print('RESULT_DIRECTORY',out,flush=True)


if __name__=='__main__':main()
