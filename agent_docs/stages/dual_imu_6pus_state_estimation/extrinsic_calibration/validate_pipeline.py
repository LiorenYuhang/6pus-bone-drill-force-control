"""Known-world -> 25um serial encoder frames -> existing FK -> splines -> A.

The primary exact-motion tests isolate estimator algebra. This separate run
exposes encoder quantization, serial timing and continuous FK derivative error.
"""
import argparse,json
from pathlib import Path
import numpy as np
import yaml
from scipy.spatial.transform import Rotation
from common import ROOT,Analytical6PusKinematicsBaseline,save,json_value,exp,log
from synthetic import stage_a_data
from calibrate import run


def create_and_run(out):
    out=Path(out);out.mkdir(parents=True,exist_ok=False);raw=out/'synthetic_raw';raw.mkdir()
    motion,g,a,x=stage_a_data();kin=Analytical6PusKinematicsBaseline().kin;origin=1_000_000_000_000
    geometry=yaml.safe_load((ROOT/'bone_ws/src/pus6_kinematics/config/6pus_geometry.yaml').read_text())
    save(raw/'metadata.json',dict(geometry=geometry,data_source='SYNTHETIC_KNOWN_WORLD',time_origin_ns=origin))
    for name in ['base','platform']:
        with (raw/(name+'_imu.jsonl')).open('x') as f:
            # Separate H30-style gyro-only/accel-only frames exercise channel validity.
            events=sorted([(t,'angular_velocity',y) for t,y in zip(*g)]+[(t,'linear_acceleration',y) for t,y in zip(*a)])
            for n,(t,kind,y) in enumerate(events):
                value=y if name=='platform' else (np.array([.001,-.002,.0005]) if kind=='angular_velocity' else np.array([0.,0.,9.80665]))
                payload={}
                for channel in ['orientation','angular_velocity','linear_acceleration']:
                    payload[channel]={key:0. for key in ('xyzw' if channel=='orientation' else 'xyz')}
                    payload[channel+'_covariance']=[-1.]+[0.]*8
                payload[kind]=dict(zip('xyz',value));payload[kind+'_covariance']=[0.]*9
                f.write(json.dumps(json_value(dict(monotonic_ns=origin+int(t*1e9),sequence=n,raw=payload)))+'\n')
    with (raw/'joint_feedback.jsonl').open('x') as f:
        for n,t in enumerate(np.arange(.10,motion.end-.10,.02)):
            rx=t+np.arange(6)*.0025;raw_steps=[]
            for i,ti in enumerate(rx):
                q=motion([ti]);pose=np.r_[q['p'][0],Rotation.from_matrix(q['R'][0]).as_euler('xyz')]
                length=kin.inverse_kinematics(pose)[i];raw_steps.append(int(np.rint(1000+(length-.05)/.000025)))
            stamps=(origin+np.rint(rx*1e9).astype(np.int64)).tolist()
            row=dict(monotonic_ns=stamps[-1]+1_000_000,sequence=n,raw=dict(raw_steps=raw_steps,per_axis_rx_done_monotonic_ns=stamps,fault_codes=[0]*6))
            f.write(json.dumps(row)+'\n')
    result=run(raw,out/'analysis',stride=4)
    z=np.asarray(result['parameters']);errors=dict(rotation_rad=np.linalg.norm(log(exp(z[:3])@exp(x[:3]).T)),lever_m=np.linalg.norm(z[3:6]-x[3:6]),offset_s=abs(z[15]-x[15]),accel_bias_m_s2=np.linalg.norm(z[9:12]-x[9:12]))
    save(out/'known_truth_comparison.json',dict(errors=errors,truth=x,estimated_candidate=z,
        actual_serial_scan_span_s=.0125,quantization_step_m=.000025,hardware_write_count=0,
        meaning='synthetic full data path; nominal geometry matches generator; not physical installation accuracy'))
    print('PIPELINE_ERRORS',errors,flush=True)
    return result


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--out',type=Path,required=True);a=p.parse_args();create_and_run(a.out)
