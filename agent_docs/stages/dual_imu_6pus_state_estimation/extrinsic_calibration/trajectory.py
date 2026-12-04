"""Six-DOF excitation and nominal geometric predictions; no command transport."""
import argparse
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from common import Analytical6PusKinematicsBaseline,save
from continuous import PoseSpline,lever_matrix

SPEC=dict(duration_s=100.,hold_s=5.,ramp_s=8.,amplitudes_m_rad=[.0005,.0005,.0003,*np.deg2rad([3.,3.,3.])],
    frequencies_hz=[.19,.23,.29,.17,.37,.53],phases_rad=[0.,.7,1.3,.3,1.8,2.6],
    secondary_frequencies_hz=[.19,.23,.29,.71,.83,.97],secondary_fraction=[0.,0.,0.,.25,.25,.25])


def validate_spec(spec):
    for name in ['amplitudes_m_rad','frequencies_hz','phases_rad']:
        a=np.asarray(spec[name],float)
        if a.shape!=(6,) or not np.isfinite(a).all():raise ValueError(name+' requires six finite values')
    if np.any(np.asarray(spec['amplitudes_m_rad'])<0) or np.any(np.asarray(spec['frequencies_hz'])<=0):raise ValueError('nonnegative amplitudes and positive frequencies required')
    d,h,r=[float(spec[k]) for k in ['duration_s','hold_s','ramp_s']]
    if not np.isfinite([d,h,r]).all() or h<0 or r<=0 or d<=2*(h+r):raise ValueError('invalid hold/ramp/duration')
    if 'secondary_frequencies_hz' in spec:
        f=np.asarray(spec['secondary_frequencies_hz']);a=np.asarray(spec['secondary_fraction'])
        if f.shape!=(6,) or a.shape!=(6,) or not np.isfinite([f,a]).all() or np.any(f<=0) or np.any(a<0) or np.any(a>1):raise ValueError('invalid secondary tones')


def smooth(x):
    x=np.clip(x,0.,1.);return x*x*x*(10+x*(-15+6*x))


def offset(t,spec=SPEC):
    t=np.asarray(t);u=t-spec['hold_s'];end=spec['duration_s']-2*spec['hold_s']
    window=smooth(u/spec['ramp_s'])*smooth((end-u)/spec['ramp_s'])
    primary=np.sin(2*np.pi*u[...,None]*np.asarray(spec['frequencies_hz'])+spec['phases_rad'])
    if 'secondary_frequencies_hz' in spec:
        fraction=np.asarray(spec['secondary_fraction'])
        secondary=np.sin(2*np.pi*u[...,None]*np.asarray(spec['secondary_frequencies_hz'])+np.asarray(spec['phases_rad'])+1.1)
        primary=(1-fraction)*primary+fraction*secondary
    return window[...,None]*np.asarray(spec['amplitudes_m_rad'])*primary


def predict(initial_steps,spec=SPEC,device_limits=None,dt=.005):
    validate_spec(spec)
    baseline=Analytical6PusKinematicsBaseline();kin=baseline.kin;g=kin.geometry_config
    steps=np.asarray(initial_steps,float)
    if steps.shape!=(6,) or not np.isfinite(steps).all():raise ValueError('six finite initial steps required')
    q0=np.asarray(g.operating_home_stroke_m)+(steps-np.asarray(g.operating_home_raw_steps))*g.meters_per_step
    fk=kin.forward_kinematics_with_metrics(q0)
    if not fk.converged:raise ValueError('measured start FK failed')
    pose0=np.asarray(fk.pose);ik0=np.asarray(kin.inverse_kinematics(pose0));t=np.arange(0,spec['duration_s']+dt/2,dt)
    poses=pose0+offset(t,spec);q=np.asarray([q0+np.asarray(kin.inverse_kinematics(p))-ik0 for p in poses])
    raw=np.asarray(g.operating_home_raw_steps)+(q-np.asarray(g.operating_home_stroke_m))/g.meters_per_step
    v=np.gradient(q,dt,axis=0,edge_order=2);a=np.gradient(v,dt,axis=0,edge_order=2)
    low=np.full(6,max(g.normal_motion_min_steps,g.absolute_raw_min_steps));high=np.full(6,min(g.normal_motion_max_steps,g.absolute_raw_max_steps,g.software_command_max_steps))
    if device_limits is not None:low=np.maximum(low,np.asarray(device_limits)[:,0]);high=np.minimum(high,np.asarray(device_limits)[:,1])
    indices=np.arange(0,len(t),max(1,round(.04/dt)));conditions=[];directions_B=[];directions_P=[]
    for i in indices:
        _,J=baseline.compute_constraint_jacobian(q[i],poses[i]);conditions.append(np.linalg.cond(J))
        R=Rotation.from_euler('xyz',poses[i,3:]).as_matrix()
        upper=poses[i,:3]+np.asarray(kin.platform_anchors_body)@R.T
        lower=np.asarray(kin.base_anchors).copy();lower[:,2]+=q[i]
        directions=(upper-lower)/np.linalg.norm(upper-lower,axis=1)[:,None]
        directions_B.append(directions);directions_P.append(directions@R)
    directions_B=np.asarray(directions_B);directions_P=np.asarray(directions_P)
    angle_B=np.rad2deg(np.arccos(np.clip(np.einsum('nij,ij->ni',directions_B,directions_B[0]),-1,1)))
    angle_P=np.rad2deg(np.arccos(np.clip(np.einsum('nij,ij->ni',directions_P,directions_P[0]),-1,1)))
    pose_spline=PoseSpline(t[indices],poses[indices,:3],Rotation.from_euler('xyz',poses[indices,3:]).as_matrix(),knot_s=.15)
    motion=pose_spline(t[indices][1:-1]);A=lever_matrix(motion['omega'],motion['alpha']);center=A-A.mean(0)
    info=np.einsum('nji,njk->ik',center,center);s=np.linalg.svd(center.reshape(-1,3),compute_uv=False)
    report=dict(spec=spec,initial_steps=steps,initial_pose_m_rad=pose0,raw_min_steps=raw.min(0),raw_max_steps=raw.max(0),
        peak_axis_speed_m_s=np.abs(v).max(0),peak_axis_acceleration_m_s2=np.abs(a).max(0),
        raw_margin_steps=np.minimum(raw.min(0)-low,high-raw.max(0)),stroke_pass=bool(np.all(raw>=low)&np.all(raw<=high)),
        peak_speed_within_previous_M1_Z_6_283mm_s=bool(np.abs(v).max()<=.0062832),
        peak_acceleration_within_previous_M1_Z_19_928mm_s2=bool(np.abs(a).max()<=.019928),
        normalized_jacobian_condition_range=[min(conditions),max(conditions)],
        lower_universal_direction_change_deg_max_by_leg=angle_B.max(0),upper_ball_direction_change_deg_max_by_leg=angle_P.max(0),
        absolute_ball_articulation_limit_deg=None,ball_socket_axes=None,ball_mechanical_clearance_verified=False,
        ball_angle_scope='change in link direction from start in each rigid frame; absolute socket swing cannot be computed without installation axes/limits',
        centered_lever_sensitivity_singular_values=s,lever_information_conditional=info,
        per_10mm_lever_accel_rms_m_s2=np.sqrt(np.mean(np.sum((A*.01)**2,axis=1),axis=0)),
        geometry_status='nominal unmeasured CAD; unchanged',device_limits_verified=device_limits is not None,
        all_six_axes_excited=bool(np.all(np.asarray(spec['amplitudes_m_rad'])>0)),execution_authorized=False,
        expected_counts=dict(base_imu=round(spec['duration_s']*200),platform_imu=round(spec['duration_s']*200),joints=round(spec['duration_s']*50)),
        previous_M1_context='M1 translation executed; unintended ~5deg yaw is not a validated six-DOF rotation envelope')
    return report,np.column_stack([t,poses,q,raw,v,a])


def main():
    p=argparse.ArgumentParser();p.add_argument('--out',required=True,type=Path);p.add_argument('--initial-steps',nargs=6,type=float,required=True);a=p.parse_args();a.out.mkdir(parents=True,exist_ok=False)
    reports=[]
    for degrees in [1.,2.,3.,4.]:
        spec=dict(SPEC,amplitudes_m_rad=[.002,.002,.0008,*np.deg2rad([degrees,degrees,degrees*4/3])])
        report,data=predict(a.initial_steps,spec);reports.append(report)
        np.savetxt(a.out/f'rotation_{degrees:g}deg.csv',data,delimiter=',',header=','.join(['t_s']+[f'pose_{i}' for i in range(6)]+[f'{k}_{i}' for k in ['q_m','raw_steps','v_m_s','a_m_s2'] for i in range(1,7)]),comments='')
    save(a.out/'candidate_comparison.json',reports)
    print(a.out.resolve())


if __name__=='__main__':main()
