"""Frozen real inputs -> new references. Old feedback is not a new plant."""
import argparse,csv
from core import *
from analyze_real import read

def main():
    p=argparse.ArgumentParser();p.add_argument('--session',type=Path,required=True);p.add_argument('--out',type=Path,required=True);a=p.parse_args();a.out.mkdir(parents=True,exist_ok=False)
    rows=read(a.session/'control/tracking.jsonl');kin=Analytical6PusKinematicsBaseline().kin
    initial=.05+(np.array(rows[0]['actual_positions_steps'])-1000)*25e-6;g=CoordinatedReference(initial,kin);h=ActuatorHistory(kin.geometry_config)
    selected=[];seen=set();index=0;oldclock=None;result=[];complete=False;exception=None
    try:
        for row in rows:
            if row['command_seq'] in seen or row['phase']!='stabilize':continue
            seen.add(row['command_seq']);now=row['reference_timestamp_ns'];dt=.02 if oldclock is None else (now-oldclock)*1e-9;oldclock=now
            while index<len(rows) and max(rows[index]['feedback_rx_ns'])<=now:
                h.ingest(rows[index]['actual_positions_steps'],rows[index]['feedback_rx_ns']);index+=1
            g.observe(h.at(now))
            req=np.array(row['attitude']['requested_q_m']);f=kin.forward_kinematics_with_metrics(req,initial_guess=np.r_[row['attitude'].get('task_pd_p_m',row['target_pose_m_rad'][:3]),row['attitude']['legacy']['desired_pose_m_rad'][3:]])
            if not f.converged:raise ValueError('recorded raw IK request reconstruction failed')
            pose=np.asarray(f.pose);R=Rotation.from_euler('xyz',pose[3:]).as_matrix();cpu_start=time.thread_time_ns();start=time.perf_counter_ns();d=g.update(pose[:3],R,dt);work=(time.perf_counter_ns()-start)*1e-6;cpu=(time.thread_time_ns()-cpu_start)*1e-6
            back=kin.forward_kinematics_with_metrics(d['q'],initial_guess=d['coordinated_pose'])
            if not back.converged:raise ValueError('new reference FK failed')
            e=log(Rotation.from_euler('xyz',back.pose[3:]).as_matrix()@R.T)
            oldR=Rotation.from_euler('xyz',row['target_pose_m_rad'][3:]).as_matrix()
            result.append(dict(ns=now,elapsed_s=row['phase_elapsed_s'],mode=row['attitude']['stage_d_mode'],
                raw_pose=pose,old_pose=row['target_pose_m_rad'],new_pose=back.pose,actual_old_pose=row['actual_pose_m_rad'],
                old_rotation_error=log(oldR@R.T),new_rotation_error=e,
                q=d['q'],qd=d['qd'],qdd=d['qdd'],beta_R=d['rotation_progress'],beta_p=d['translation_progress'],work_ms=work,cpu_ms=cpu,
                solver_iterations=d['solver_iterations'],candidate_evaluations=d['solver_candidate_evaluations'],exact_feasible_full_target=d['exact_feasible_full_target'],
                fk_matches_accepted_pose_error=np.linalg.norm(log(Rotation.from_euler('xyz',back.pose[3:]).as_matrix()@g.R.T))))
        stop=TaskSpaceStop(g);runout=[];elapsed=0.
        for k in range(400):
            elapsed+=.02;d=stop.update(elapsed,.02);runout.append(dict(t=elapsed,q=d['q'],qd=d['qd'],qdd=d['qdd']))
            if elapsed>=stop.duration+.02 and max(abs(d['qd']))<5e-5:break
        else:raise ValueError('replay stop did not complete')
        complete=True
    except Exception as exc:exception=repr(exc)
    with (a.out/'replay.jsonl').open('x') as f:
        for r in result:f.write(json.dumps(serializable(r))+'\n')
    active=[r for r in result if r['mode']=='six_dof'];summary=dict(complete=complete,error=exception,hardware_write_count=0,frames=len(result),
        interpretation='frozen real requests; actual_old_pose remains OLD feedback; new XYZ tracking RMSE is UNAVAILABLE without new plant/hardware',
        rotation_rms_deg={k:np.sqrt(np.mean(np.array([r[k+'_rotation_error'] for r in active])**2,axis=0))*180/np.pi for k in ['old','new']},
        rotation_max_deg={k:np.max(abs(np.array([r[k+'_rotation_error'] for r in active])),axis=0)*180/np.pi for k in ['old','new']},
        max_reference_v_m_s=float(np.max(abs(np.array([r['qd'] for r in result])))),max_reference_a_m_s2=float(np.max(abs(np.array([r['qdd'] for r in result])))),
        compute_ms=dict(p50=float(np.percentile([r['work_ms'] for r in result],50)),p99=float(np.percentile([r['work_ms'] for r in result],99)),maximum=max(r['work_ms'] for r in result)),
        exact_feasible_full_target_fraction=float(np.mean([r['exact_feasible_full_target'] for r in result])),
        thread_cpu_ms=dict(p50=float(np.percentile([r['cpu_ms'] for r in result],50)),p99=float(np.percentile([r['cpu_ms'] for r in result],99)),maximum=max(r['cpu_ms'] for r in result)))
    if complete:
        summary['runout']=dict(duration_s=stop.duration,last_velocity_m_s=runout[-1]['qd'],max_acceleration_m_s2=float(np.max(np.abs([r['qdd'] for r in runout]))))
        save(a.out/'runout.json',runout)
    with (a.out/'metrics.csv').open('x',newline='') as f:
        flat=[]
        for r in result:
            row={k:r[k] for k in ['ns','elapsed_s','mode','work_ms','cpu_ms','beta_R','beta_p','solver_iterations','candidate_evaluations','exact_feasible_full_target']}
            for key in ['old_rotation_error','new_rotation_error','q','qd','qdd']:
                row.update({key+'_'+str(i+1):v for i,v in enumerate(r[key])})
            flat.append(row)
        w=csv.DictWriter(f,fieldnames=list(flat[0]));w.writeheader();w.writerows(flat)
    save(a.out/'summary.json',summary);print(json.dumps(serializable(summary),indent=2))
    residual={key+'_XYZ_reference_residual_RMS_mm':np.sqrt(np.mean(np.array([np.asarray(r[key+'_pose'][:3])-r['raw_pose'][:3] for r in active])**2,axis=0))*1000 for key in ['old','new']}
    steps=(np.array([r['q'] for r in result])-.05)/25e-6+1000
    save(a.out/'reference_metrics.json',dict(residual,reference_min_steps=np.min(steps,axis=0),reference_max_steps=np.max(steps,axis=0),
        interpretation='reference vs requested task target only; no new plant tracking claim',hardware_write_count=0))
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    f,ax=plt.subplots(3,1,figsize=(11,8),sharex=True)
    for i,c in enumerate(ax):
        for key,label in [('raw_pose','requested'),('old_pose','Stage D reference'),('new_pose','Stage E frozen-input reference')]:c.plot([r['elapsed_s'] for r in result],np.rad2deg([r[key][i+3] for r in result]),label=label,linewidth=.8)
        c.set_ylabel(['Roll','Pitch','Yaw'][i]+' deg');c.grid(alpha=.2)
    ax[0].legend(fontsize=8);f.suptitle('Reference comparison only: not new hardware tracking');f.tight_layout();f.savefig(a.out/'reference_comparison.png',dpi=130);plt.close(f)
    if complete:
        f,ax=plt.subplots(2,1,figsize=(10,6),sharex=True)
        ax[0].plot([r['t'] for r in runout],np.array([r['qd'] for r in runout])*1000);ax[0].set_ylabel('reference mm/s')
        ax[1].plot([r['t'] for r in runout],np.array([r['qdd'] for r in runout])*1000);ax[1].set_ylabel('reference mm/s2');ax[1].set_xlabel('s since runout starts')
        for c in ax:c.grid(alpha=.2)
        f.suptitle('Smooth coordinated stop: SOFTWARE replay, no real runout evidence yet');f.tight_layout();f.savefig(a.out/'runout.png',dpi=130);plt.close(f)
    if not complete:raise SystemExit(2)

if __name__=='__main__':main()
