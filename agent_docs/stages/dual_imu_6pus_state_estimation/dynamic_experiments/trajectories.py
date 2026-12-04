"""Offline plan/IK prediction only. No publisher or device command capability."""
import argparse,csv,json,sys
from datetime import datetime
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent/'offline_kinematic_baseline'))
from offline_kinematics import Analytical6PusKinematicsBaseline
AXES=['x','y','z','roll','pitch','yaw']

def smooth(x):
    x=np.clip(x,0,1);return 10*x**3-15*x**4+6*x**5

def specs():
    result=[]
    for axis in range(3):
        for label,A,f in [('initial',.001,.5),('representative',.005 if axis<2 else .002,.5)]:
            a=np.zeros(6);a[axis]=A;result.append(dict(name=f'M1_{AXES[axis]}_{label}',amplitudes=a.tolist(),frequencies=[f]*6))
    for axis in range(3,6):
        for label,A in [('initial',1.),('representative',2.)]:
            a=np.zeros(6);a[axis]=np.deg2rad(A);result.append(dict(name=f'M2_{AXES[axis]}_{label}',amplitudes=a.tolist(),frequencies=[.5]*6))
    result.append(dict(name='M3_coupled',amplitudes=[.002,.002,.001,*np.deg2rad([1,1,.5])],frequencies=[.5]*6))
    for f in [.25,.5,1.,2.]:
        for axis in range(6):
            a=np.zeros(6);a[axis]=(min(.005,.0025/f) if axis<2 else min(.002,.001/f)) if axis<3 else np.deg2rad(min(2.,1./f))
            result.append(dict(name=f'M4_{AXES[axis]}_{f:g}Hz',amplitudes=a.tolist(),frequencies=[f]*6))
    # M5 represents the relative attitude demand only; base translation/pivot lever arm unknown.
    a=np.zeros(6);a[3]=np.deg2rad(2)
    result.append(dict(name='M5_relative_roll_compensation_scenario',amplitudes=a.tolist(),frequencies=[.5]*6,assumption='relative roll demand only; no base pivot/translation model; not full stabilization prediction'))
    return result

def predict(spec,initial_steps=None,device_limits=None,dt=.005):
    base=Analytical6PusKinematicsBaseline();kin=base.kin;g=kin.geometry_config
    steps=np.array([1000.]*6 if initial_steps is None else initial_steps,float)
    if steps.shape!=(6,) or not np.isfinite(steps).all():raise ValueError('six finite initial steps required')
    q0=np.array(g.operating_home_stroke_m)+(steps-np.array(g.operating_home_raw_steps))*g.meters_per_step
    fk=kin.forward_kinematics_with_metrics(q0)
    if not fk.converged:raise ValueError('initial FK failed')
    pose0=np.array(fk.pose);t=np.arange(0,60+dt/2,dt);active=t-5;window=smooth(active/5)*smooth((50-active)/5)
    delta=window[:,None]*np.array(spec['amplitudes'])*np.sin(2*np.pi*active[:,None]*np.array(spec['frequencies']))
    poses=pose0+delta;ik0=np.array(kin.inverse_kinematics(pose0));q=[];error=None
    try:
        for p in poses:q.append(q0+np.array(kin.inverse_kinematics(p))-ik0)
    except Exception as exc:error=str(exc)
    if error:return None,dict(name=spec['name'],numerical_workspace_pass=False,error=error)
    q=np.array(q);raw=np.array(g.operating_home_raw_steps)+(q-np.array(g.operating_home_stroke_m))/g.meters_per_step
    v=np.gradient(q,dt,axis=0,edge_order=2);a=np.gradient(v,dt,axis=0,edge_order=2)
    lower=np.full(6,max(g.normal_motion_min_steps,g.absolute_raw_min_steps),float);upper=np.full(6,min(g.normal_motion_max_steps,g.software_command_max_steps,g.absolute_raw_max_steps),float)
    if device_limits is not None:
        lim=np.array(device_limits,float)
        if lim.shape!=(6,2) or not np.isfinite(lim).all() or np.any(lim[:,0]>=lim[:,1]):raise ValueError('invalid device limits')
        lower=np.maximum(lower,lim[:,0]);upper=np.minimum(upper,lim[:,1])
    margin=np.minimum(raw.min(0)-lower,upper-raw.max(0));sigma=[];closure=[]
    for i in range(0,len(t),max(1,round(.05/dt))):
        J,Jbar=base.compute_constraint_jacobian(q[i],poses[i]);s=np.linalg.svd(Jbar,compute_uv=False);sigma.append(s[0]/s[-1])
        if i%max(1,round(1/dt))==0:
            f=kin.forward_kinematics_with_metrics(q[i],initial_guess=poses[i]);closure.append(f.residual_norm)
    # Candidate budgets are planning ceilings, not verified actuator acceleration ratings.
    budget=bool(np.abs(v).max()<=.008 and np.abs(a).max()<=.100)
    summary=dict(**spec,initial_steps=steps.tolist(),initial_pose_m_rad=pose0.tolist(),initial_source='nominal_home_assumption_NOT_current_position' if initial_steps is None else 'operator_supplied_offline_start',duration_s=60.,steady_seconds=40.,ramp_seconds_each=5.,hold_seconds_each=5.,amplitude_units='xyz m; rpy rad',raw_min_steps=raw.min(0).tolist(),raw_max_steps=raw.max(0).tolist(),peak_axis_speed_m_s=np.abs(v).max(0).tolist(),peak_axis_acceleration_m_s2=np.abs(a).max(0).tolist(),stroke_margin_steps=margin.tolist(),numerical_workspace_pass=bool((margin>=0).all()),planning_speed_acceleration_budget_pass=budget,planning_budgets=dict(speed_m_s=.008,acceleration_m_s2=.1,status='proposed_only_not_force_mode_validated'),normalized_condition_range=[float(min(sigma)),float(max(sigma))],max_solver_residual_m=float(max(closure)),device_limits_verified=device_limits is not None,geometry_status=g.status if hasattr(g,'status') else 'nominal_unmeasured',execution_authorized=False,expected_counts_60hz=dict(base_imu=12000,platform_imu=12000,joint_feedback=3600),expected_counts_current_50hz=dict(base_imu=12000,platform_imu=12000,joint_feedback=3000))
    data=np.column_stack((t,poses,q,raw,v,a));return data,summary

def main():
    p=argparse.ArgumentParser();p.add_argument('--out');p.add_argument('--initial-steps',nargs=6,type=float);p.add_argument('--initial-snapshot');p.add_argument('--device-limits-json');p.add_argument('--dt',type=float,default=.005);a=p.parse_args()
    if not 0<a.dt<=.01:raise ValueError('dt must be in (0,.01]')
    out=Path(a.out) if a.out else HERE/'outputs'/datetime.now().strftime('plans_%Y%m%d_%H%M%S_%f');out.mkdir(parents=True,exist_ok=False)
    limits=json.loads(Path(a.device_limits_json).read_text()) if a.device_limits_json else None;reports=[]
    if a.initial_snapshot:
        if a.initial_steps is not None:raise ValueError('choose snapshot OR initial steps')
        snapshot=json.loads(Path(a.initial_snapshot).read_text());values={r['motor_id']:r['raw_value_u16'] for r in snapshot['rows'] if r['register_addr']==0x2A and r['success']}
        if set(values)!=set(range(1,7)):raise ValueError('six successful position readings required')
        a.initial_steps=[values[i] for i in range(1,7)]
    header=['t_s']+[x+'_desired' for x in AXES]+[f'q{i}_m' for i in range(1,7)]+[f'raw{i}_steps_float' for i in range(1,7)]+[f'v{i}_m_s' for i in range(1,7)]+[f'a{i}_m_s2' for i in range(1,7)]
    for spec in specs():
        data,report=predict(spec,a.initial_steps,limits,a.dt)
        if a.initial_snapshot:report.update(initial_source='one-shot read-only snapshot, NOT simultaneous hardware samples',initial_snapshot_path=str(Path(a.initial_snapshot).resolve()),initial_snapshot_wall_ns=snapshot['ended_wall_time_ns'])
        reports.append(report)
        if data is not None:np.savetxt(out/(spec['name']+'.csv'),data,delimiter=',',header=','.join(header),comments='',fmt='%.10g')
    (out/'summary.json').write_text(json.dumps(reports,indent=2))
    print(str(out.resolve()));print(json.dumps([{k:r.get(k) for k in ['name','numerical_workspace_pass','planning_speed_acceleration_budget_pass']} for r in reports],indent=2))
if __name__=='__main__':main()
