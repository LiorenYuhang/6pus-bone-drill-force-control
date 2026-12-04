"""Sampled local linear model with retained LESO, joint PID, actuator lag and delay."""
from argparse import ArgumentParser
from dataclasses import replace
from pathlib import Path
import json

import numpy as np
from scipy.linalg import expm
from scipy.spatial.transform import Rotation

from benchmark import write_json
from profiles import HELD
from pus6_force_control.dual_imu_attitude import PositionLadrcAttitude
from scenarios import actual_kinematics
from simulate import DT, TS, MovingBasePlant, latent_case, load_config
from task_control import Gains


def poles(case,gain,extra_feedback_ticks):
    captured,hold=load_config()
    config=captured['effective_pid']
    settings=captured['plan']['attitude_parameters']
    latent=latent_case(case)
    m=case.model()
    plant=MovingBasePlant(actual_kinematics(latent),m,latent['xy']+[0.,0.,.13261226796206452],
                         Rotation.from_rotvec(np.deg2rad(latent['initial_deg'])),hold)
    _,J=plant.geometry()
    S=J.T@J
    inv_mass=np.linalg.inv(plant.body+m.reflected_kg_per_slider*S)
    damping=m.damping_n_s_m+m.friction_n/.00025
    A=np.zeros((24,24))
    A[:6,6:12]=np.eye(6)
    A[6:12,6:12]=-inv_mass@(damping*S)
    A[6:12,12:18]=inv_mass@J.T
    A[12:18,12:18]=-np.eye(6)/m.force_tau_s
    A[12:18,18:24]=np.eye(6)/m.force_tau_s
    Z=expm(A*TS)
    kp,ki,kd=[np.array(config[k]) for k in ('joint_kp_n_m','joint_ki_n_m_s','joint_kd_n_s_m')]
    aj=-np.expm1(-TS/config['joint_derivative_filter_tau_s'])
    q_times=np.arange(-4,1)*TS
    weights=(q_times-q_times.mean())/sum((q_times-q_times.mean())**2)
    joint_age=np.arange(6,0,-1)*DT
    ladrc=PositionLadrcAttitude(settings)
    coeff=[channel.compute_discrete_matrices(TS) for channel in ladrc.ladrc.channels]
    dims=[18,6*m.command_delay_cycles,6,6,24,6,3,6,12*extra_feedback_ticks]
    split=np.cumsum(dims)[:-1]

    def advance(x):
        x_phy,force_history,integral,qd_lpf,q_past,eso,u_prev,outer_lpf,delay=np.split(x,split)
        p,v=x_phy[:6],x_phy[6:12]
        delayed_state=delay.reshape(-1,12)
        observation=delayed_state[0] if extra_feedback_ticks else x_phy[:12]
        p_obs,v_obs=observation[:6],observation[6:]
        z_new=np.empty((3,2))
        e=-p_obs[3:]
        for i,(a,b,c,d,u1,u2,y1,y2) in enumerate(coeff):
            z_new[i]=np.array([[a,b],[c,d]])@eso.reshape(3,2)[i]+[u1*u_prev[i]+y1*e[i],u2*u_prev[i]+y2*e[i]]
        u=(ladrc.ladrc.omega_c*z_new[:,0]+z_new[:,1])/ladrc.ladrc.b0
        target=np.r_[np.zeros(3),u]
        if gain:
            af=-np.expm1(-2*np.pi*gain.rate_cutoff_hz*TS)
            outer_lpf=outer_lpf+af*(v_obs-outer_lpf)
            target-=np.repeat([gain.position_p,gain.rotation_p],3)*p_obs
            target-=np.repeat([gain.linear_d_s,gain.angular_d_s],3)*outer_lpf
        q_measured=J@p-joint_age*(J@v)
        past=np.vstack((q_past.reshape(4,6),q_measured))
        qd_lpf=qd_lpf+aj*(weights@past-qd_lpf)
        error=J@target-q_measured
        integral=integral+TS*ki*error
        drive=kp*(error-qd_lpf*(joint_age+config['joint_prediction_horizon_s']))+integral-kd*qd_lpf
        queue=np.vstack((force_history.reshape(-1,6),drive))
        dynamic=Z@np.r_[x_phy,queue[0]]
        delay_next=np.vstack((delayed_state,x_phy[:12]))[1:].ravel()
        return np.r_[dynamic[:18],queue[1:].ravel(),integral,qd_lpf,past[1:].ravel(),
                     z_new.ravel(),u,outer_lpf,delay_next]

    cols=np.eye(sum(dims))
    M=np.column_stack([advance(v) for v in cols])
    ev=np.linalg.eigvals(M)
    # Outer filter is unused when disabled. Omit its bookkeeping eigenvalues
    # at exactly one. Translation itself remains closed by the original PID.
    if gain is None:
        unit_indices=np.flatnonzero(abs(ev-1)<1.e-11)
        ev=np.delete(ev,unit_indices[:6])
    ev=sorted(ev,key=abs,reverse=True)
    return dict(spectral_radius=abs(ev[0]),dominant_poles=[(x.real,x.imag) for x in ev[:8]],
                expanded_poles=int(sum(abs(x)>=1.+1.e-9 for x in ev)),
                assumptions={'encoder_position':'q_k = J x_k - age * J v_k',
               'inner_velocity':'five-point copied-time regression and configured low-pass',
               'active_set':'unsaturated; no deadband or antiwindup',
               'outer_measurement':'ideal kinematics with extra whole feedback ticks'},
                extra_feedback_ticks=extra_feedback_ticks)


if __name__=='__main__':
    cli=ArgumentParser(description=__doc__)
    cli.add_argument('selection',type=Path)
    cli.add_argument('--out',required=True,type=Path)
    args=cli.parse_args()
    choice=json.loads(args.selection.read_text())
    architectures={'attitude_only':None,'pose':Gains(**choice['selected_pose']),
                   'pose_rate':Gains(**choice['selected_rate'])}
    report={key:{name:{str(delay):poles(HELD[key],gain,delay) for delay in (0,1,2)}
                     for name,gain in architectures.items()}
            for key in ('combined','low_damping','chirp_delayed','stroke_force_stress')}
    write_json(args.out,dict(cases=report,hardware_write_count=0))
