"""Prescribed-motion 6PUS IK/FK and dual-gyro fusion simulation, without a plant controller."""
from argparse import ArgumentParser
import json
from pathlib import Path

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial.transform import Rotation
import yaml

from pus6_kinematics.analytical_6pus import Analytical6PusKinematics
import evaluate_formal_disturbance as v1
import evaluate_formal_disturbance_v2 as v2
from v4_replay import replay, score_replay, attitude_metrics

EPOCH = 1_000_000_000
START, END, LENGTH = 5., 13., 44.


def pose(t):
    u=np.clip((t-START)/(END-START),0.,1.)
    env=np.sin(np.pi*u)**2
    turn=(3*u*u-2*u**3)
    b=np.array([8.*env*np.sin(2*np.pi*1.1*u),6.*env*np.sin(2*np.pi*1.7*u),
                12.*env*np.sin(2*np.pi*.82*u)+4.*turn])
    # Prescribed physical response, common to both estimators. Exponential
    # tail begins continuously with the response at the end of manual motion.
    p=np.array([.24*b[0],.28*b[1],.3*(b[2]-4*turn)+1.2*turn])
    if t>END:
        p[2]=1.2*np.exp(-(t-END)/2)
    return Rotation.from_rotvec(np.deg2rad(b)),Rotation.from_rotvec(np.deg2rad(p))


def output_attitude(t,sensor, mounts):
    k=0 if sensor=='base' else 1
    return pose(t)[k]*mounts[sensor]


def sample_imu(sensor,t,mode,mounts,bias):
    physical_t=max(0.,t-(.014 if mode in ('time_skew','combined') and sensor=='platform' else 0.))
    rot=output_attitude(physical_t,sensor,mounts)
    left=output_attitude(physical_t-.0002,sensor,mounts)
    right=output_attitude(physical_t+.0002,sensor,mounts)
    gyro=(left.inv()*right).as_rotvec()/.0004+bias
    if mode in ('gyro_bias','combined'):
        gyro+=np.deg2rad([.02,-.01,.10 if sensor=='base' else .15])
    if mode in ('imu_heading','combined') and sensor=='base':
        u=np.clip((physical_t-START)/4.,0.,1.)
        rot=Rotation.from_euler('z',.8*u,degrees=True)*rot
    sender_ns=EPOCH+round(t*1e9)
    return dict(sensor=sensor,receipt_ns=sender_ns+800_000,receiver_ros_ns=sender_ns+800_000,
        header_ns=sender_ns,gyro_rad_s=gyro,orientation_xyzw=rot.as_quat(),
        angular_velocity_covariance=[0.],orientation_covariance=[0.])


def joint_trace(mode,geometry_path):
    physical=Analytical6PusKinematics(config_path=geometry_path)
    home=np.array(physical.geometry_config.operating_home_raw_steps)
    stroke=np.array(physical.geometry_config.operating_home_stroke_m)
    scale=physical.geometry_config.meters_per_step
    if mode in ('geometry','combined'):
        # A plausible assembly perturbation, not a fit to the physical B data.
        physical.strut_length+=.0004
        p=np.array(physical.platform_anchors_body)
        p[:3,0]+=.0005
        p[3:,1]-=.00035
        physical.platform_anchors_body=p.tolist()
    # Distinct capture times of the six feedback words.
    rx_offsets=np.arange(6,0,-1)*.00055
    play=None
    records=[]
    for i,t in enumerate(np.arange(.02,LENGTH,.02)):
        q=[]
        for axis,offset in enumerate(rx_offsets):
            when=t-offset
            b,p=pose(when)
            angles=(b.inv()*p).as_euler('xyz')
            translation=[.0003*np.sin(.8*when),.0003*np.sin(.4*when),physical.nominal_height]
            q.append(physical.inverse_kinematics([*translation,*angles])[axis])
        measured=home+(np.array(q)-stroke)/scale
        if mode in ('encoder_zero','combined'):
            measured+=np.array([2,-2,1,-2,2,-1])
        if mode in ('backlash','combined'):
            # Play operator: encoder-side reading can remain anywhere within
            # a ±2 step clearance band depending on the last direction.
            play=measured.copy() if play is None else np.clip(play,measured-2,measured+2)
            measured=play
        records.append(dict(now_ns=EPOCH+round(t*1e9),uart_cycle_sequence=i,
            actual_positions_steps=np.rint(measured).astype(int).tolist(),
            per_axis_rx_done_monotonic_ns=(EPOCH+np.rint((t-rx_offsets)*1e9)).astype(np.int64).tolist(),
            fault_codes=[0]*6))
    return records


def orientation_truth(t):
    rotations=[pose(x) for x in t]
    b=Rotation.from_quat([r[0].as_quat() for r in rotations])
    p=Rotation.from_quat([r[1].as_quat() for r in rotations])
    return b,p


def simulate(mode,cal,geometry,geometry_path):
    mounts={s:Rotation.from_matrix(cal[key]) for s,key in (('base','C_B_IB'),('platform','C_P_IP'))}
    bias={s:np.array(cal['biases'][key]) for s,key in (('base','gyro_bias_B'),('platform','gyro_bias_P'))}
    imu=[sample_imu(s,t,mode,mounts,bias[s]) for s,shift in (('base',0.),('platform',.0017))
         for t in np.arange(shift,LENGTH,.005)]
    estimate_times=np.arange(.141,LENGTH,.02)
    query=(EPOCH+np.rint(estimate_times*1e9)).astype(np.int64)
    qb0=mounts['base'].as_quat()
    qp0=mounts['platform']
    results,_=replay(imu,joint_trace(mode,geometry_path),query,qb0,cal,geometry,
                     (EPOCH+2_000_000_000,EPOCH+4_000_000_000))
    def world_truth(times):
        return orientation_truth(times)[1]
    def relative_truth(times):
        b,p=orientation_truth(times)
        return b.inv()*p
    r0=Rotation.identity()
    summary,signals=score_replay(results,EPOCH,r0,world_truth,relative_truth,START,END)
    # Use the native synthetic Platform measurement for measured recovery in
    # both branches, and synthetic true orientation only for estimation error.
    t,q,_=v1.stream([r for r in imu if r['sensor']=='platform'],'orientation_xyzw','orientation_covariance',EPOCH)
    observation=v1.resampler(t,q,lambda p:v2.so3_error(r0,p*qp0.inv()))
    summary['native_platform_measurement']=attitude_metrics(t,observation(t),START,END)
    summary['scope']='Open-loop prescribed rigid-body trajectory. Estimator errors use known synthetic truth; native measured response is shared and cannot change.'
    return summary,signals


def main():
    p=ArgumentParser(description=__doc__)
    for name in ('calibration','geometry','out'):
        p.add_argument('--'+name,type=Path,required=True)
    a=p.parse_args()
    calibration=v1.read_json(a.calibration)
    geometry=yaml.safe_load(a.geometry.read_text())
    cases=('nominal','geometry','encoder_zero','backlash','imu_heading','time_skew','gyro_bias','combined')
    data={};signals={}
    for mode in cases:
        data[mode],signals[mode]=simulate(mode,calibration,geometry,a.geometry)
        print(mode,[(k,round(v['estimator_disagreement_at_rest']['rms_deg'][2],4))
                    for k,v in data[mode]['metrics'].items()],flush=True)
    result=dict(hardware_write_count=0,time_window_s=[START,END],
                convention='baseline vs V4 on same generated sensor samples; SO(3) error uses synthetic truth',
                injections=dict(geometry='strut +0.4 mm and selected anchors +0.5/-0.35 mm',
                  encoder_zero='[2,-2,1,-2,2,-1] steps constant',backlash='play operator ±2 encoder steps',
                  imu_heading='Base quaternion heading ramps to +0.8 deg; gyro unaffected',
                  time_skew='Platform sampling 14 ms behind the stated source clock',
                  gyro_bias='gyro sensor z offsets +0.10/+0.15 deg/s (Base/Platform)',
                  combined='all individually specified perturbations'),cases=data)
    a.out.mkdir(parents=True,exist_ok=False)
    (a.out/'simulation_metrics.json').write_text(json.dumps(v1.clean(result),allow_nan=False,indent=2)+'\n')
    fig,axs=plt.subplots(1,2,figsize=(13,5),layout='constrained')
    for offset,name,color in [(-.18,'baseline','#477398'),(.18,'v4','#b5523c')]:
        x=np.arange(len(cases))+offset
        axs[0].bar(x,[data[c]['metrics'][name]['estimator_disagreement_at_rest']['rms_deg'][2] for c in cases],.34,label=name,color=color)
        t,s=signals['combined']
        axs[1].plot(t,s[name]['disagreement'][:,2],label=name,color=color)
    axs[0].set_xticks(range(len(cases)),cases,rotation=30,ha='right')
    axs[0].set_ylabel('Late yaw RMSE vs synthetic truth (deg)')
    axs[0].legend()
    axs[1].set_title('Combined injection')
    axs[1].set_xlabel('Time (s)')
    axs[1].set_ylabel('Yaw error vs synthetic truth (deg)')
    axs[1].axvspan(START,END,color='.8',alpha=.3)
    axs[1].legend()
    for ax in axs: ax.grid(alpha=.25)
    fig.savefig(a.out/'synthetic_robustness.png',dpi=155)
    plt.close(fig)


if __name__=='__main__':
    main()
