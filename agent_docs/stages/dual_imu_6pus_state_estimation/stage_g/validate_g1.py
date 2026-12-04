"""G1 recorded-reference replay and native FakeBus result checks. No hardware."""
from bootstrap import *
from reuse_c import *
from g_reference import AttitudePriorityReference,CommonPathStop
import argparse,csv,time
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

SESSION=ROOT/'results/dual_imu_6pus_state_estimation/Stage_G_real_20261129_125841'

def read(p):return [json.loads(l) for l in p.open() if l.strip()]
def write_csv(p,rows):
    with p.open('x',newline='') as f:
        writer=csv.DictWriter(f,list(rows[0]));writer.writeheader();writer.writerows(rows)

def make_stop(last_saved):
    rows=read(SESSION/'control/parent_reference_details.jsonl');before=next(r for r in reversed(rows) if r['target_request']['phase']=='stabilize');accepted=[r for r in rows if r['target_request']['phase']=='runout'];pose=np.array(accepted[0]['attitude']['runout']['incoming_pose'])
    g=AttitudePriorityReference(before['target_m']);g.p=pose[:3].copy();g.R=Rotation.from_euler('xyz',pose[3:]).as_matrix();g.v=np.array(before['attitude']['reference_velocity_m_s']);stop=CommonPathStop(g)
    if last_saved:
        last=accepted[-1];g.p=np.array(last['target_pose_m_rad'][:3]);g.R=Rotation.from_euler('xyz',last['target_pose_m_rad'][3:]).as_matrix();g.q=np.array(last['target_m']);g.v=np.array(last['attitude']['reference_velocity_m_s']);stop.s=float((g.p-stop.p0)@stop.linear/(stop.linear@stop.linear))
    return g,stop


def replay(out):
    cases=[('full_20ms',False,[.02]),('ID5_20ms',True,[.02]),('ID5_19ms',True,[.019]),('ID5_25ms',True,[.025]),('ID5_dt_upper_bound',True,[.026154531]),('full_31_9ms',False,[.031,.009,.02,.019,.021]),('full_recorded_intervals',False,[.027001793,.012945432,.019894857,.020])]
    metrics=[];allrows=[]
    for name,last_saved,pattern in cases:
        g,stop=make_stop(last_saved);elapsed=0.;times=[];bounded=0;closure_max=0.
        for k in range(160):
            dt=pattern[k%len(pattern)];q0=g.q.copy();v0=g.v.copy();lo,hi,_=g._bounds(dt);start=time.perf_counter_ns();result=stop.update(dt);work=(time.perf_counter_ns()-start)*1e-6;times.append(work);elapsed+=dt
            assert max(abs(result['qd']))<=g.vmax+1e-9 and max(abs(result['qdd']))<=g.amax+1e-7
            assert np.all(result['qd']>=lo-1e-12) and np.all(result['qd']<=hi+1e-12)
            assert np.all(result['q']>=g.low) and np.all(result['q']<=g.high)
            closure=max(abs(g.ik(g.p,g.R)-result['q']));closure_max=max(closure_max,closure)
            assert closure<1e-12
            bounded+=int(result['solver']['bounded_incumbent'])
            row=dict(case=name,step=k,elapsed_s=elapsed,dt_s=dt,work_ms=work,solver_nodes=result['solver']['nodes'],bounded_incumbent=result['solver']['bounded_incumbent'],path_progress_s=stop.s)
            for i in range(6):row[f'q_ID{i+1}_m']=result['q'][i];row[f'v_ID{i+1}_mm_s']=result['qd'][i]*1000;row[f'a_ID{i+1}_mm_s2']=result['qdd'][i]*1000
            allrows.append(row)
            if max(abs(result['qd']))<=5e-5:break
        else:raise AssertionError('recorded stop did not finish')
        values=[r for r in allrows if r['case']==name];metrics.append(dict(case=name,steps=len(values),time_to_original_hold_velocity_s=elapsed,
            speed_max_mm_s=max(abs(r[f'v_ID{i+1}_mm_s']) for r in values for i in range(6)),acceleration_max_mm_s2=max(abs(r[f'a_ID{i+1}_mm_s2']) for r in values for i in range(6)),compute_p99_ms=float(np.percentile(times,99)),compute_max_ms=max(times),bounded_incumbent_steps=bounded,
            final_speed_mm_s=max(abs(result['qd']))*1000,IK_closure_max_m=closure_max,final_q_m=g.q,source='saved real reference state, NEW offline reference continuation; not actual motor response',hardware_write_count=0))
    write_csv(out/'recorded_stop_timeline.csv',allrows);save(out/'recorded_stop_metrics.json',metrics)
    fig,ax=plt.subplots(2,1,figsize=(11,7),sharex=True);rows=[r for r in allrows if r['case']=='ID5_20ms']
    for i in range(6):ax[0].plot([r['elapsed_s'] for r in rows],[r[f'v_ID{i+1}_mm_s'] for r in rows],marker='.',label=f'ID{i+1}');ax[1].plot([r['elapsed_s'] for r in rows],[r[f'a_ID{i+1}_mm_s2'] for r in rows],marker='.')
    for sign in [-1,1]:ax[0].axhline(sign*6.283,color='k',ls='--');ax[1].axhline(sign*19.928,color='k',ls='--')
    ax[0].legend(ncol=6);ax[0].set_ylabel('reference speed mm/s');ax[1].set_ylabel('reference acceleration mm/s2');ax[1].set_xlabel('offline continuation seconds from last saved G runout state')
    for a in ax:a.grid(alpha=.3)
    fig.suptitle('G1 common braking of recorded ID5 failure state; original bounds, NO new hardware');fig.tight_layout();fig.savefig(out/'recorded_ID5_braking.png',dpi=160);plt.close(fig)
    return metrics


def check_mock(path):
    report=json.loads((path/'experiment_report.json').read_text());rows=read(path/'control/tracking.jsonl');details=read(path/'control/parent_reference_details.jsonl');final=[r for r in rows if r['phase']=='final_hold'];runout=[r for r in details if r['target_request']['phase']=='runout']
    settings=report['plan']['settings'];assert settings['hold_seconds']+settings['settle_seconds']==4. and settings['settle_timeout_s']==20.
    since=None;longest=0.
    for r in final:
        if r['experiment_hold_settled']:
            if since is None:since=r['ns']
            longest=max(longest,(r['ns']-since)*1e-9)
        else:since=None
    anchors=report['terminal_recovery']['axes'];health=json.loads((path/'estimator/health.json').read_text())
    assert report['outcome']=='motion_complete' and report['hardware_write_count']==0 and report['all_mode3_confirmed'] and report['all_mode0_exit_confirmed'] and report['serial_closed']
    assert len(anchors)==6 and all(a['final_mode']==0 and a['anchor_confirmed'] and a['observation_confirmed'] for a in anchors)
    assert longest>=4. and runout and health['error'] is None
    v0=runout[0]['attitude']['runout']['incoming_reference_velocity_m_s']
    return dict(path=str(path),outcome=report['outcome'],control_cycles=report['control_cycles'],runout_parent_references=len(runout),incoming_max_reference_speed_mm_s=max(abs(np.array(v0)))*1000,
        actual_continuous_final_hold_s=longest,final_hold_timeout_s=settings['settle_timeout_s'],all_mode0=True,all_anchors=True,serial_closed=True,hardware_write_count=report['hardware_write_count'],estimator_health=health,
        qualification_scope='native three-process ROS/FakeBus software only, fixed encoder plant, NOT hardware qualification')


def main():
    p=argparse.ArgumentParser();p.add_argument('--out',type=Path,required=True);p.add_argument('--mock',type=Path,nargs='*');a=p.parse_args();a.out.mkdir(parents=True,exist_ok=False)
    metrics=replay(a.out);mocks=[check_mock(p.resolve()) for p in a.mock or []];save(a.out/'mock_checks.json',mocks)
    source=SESSION/'analysis_20261129_130152/computed';co=json.loads((source/'coordination.json').read_text())['G'];perf=json.loads((source/'performance.json').read_text());capacity=json.loads((source/'capacity_summary.json').read_text())['counts'];tr=list(csv.DictReader((source/'translation_metrics.csv').open()));tr=[r for r in tr if r['run']=='G']
    save(a.out/'follow_up_notes.json',dict(source=str(source),raw_attitude_request_difference_max_deg=co['XYZ_changes_raw_attitude_request_max_deg'],shaping_RMS_deg=co['shaping_RMS_deg'],actual_FK_tracking_RMS_deg=co['execution_RMS_deg'],near_acceleration_limit_frames=co['frames_acceleration_over95pct'],six_dof_frames=co['n'],raw_full_goals_outside_stroke=capacity['raw_full_goal_outside_stroke'],
        XYZ_request_to_accepted_lag_ms=[json.loads(r['lags'])['request_to_accepted']['lag_ms'] for r in tr],Parent_compute_max_ms=perf['parent_reference_compute_ms']['max'],parameters_modified=False))
    save(a.out/'summary.json',dict(recorded_stop_cases=len(metrics),all_original_reference_bounds_checked=True,mock_checks=mocks,hardware_write_count=0,normal_reference_algorithm_modified=False,attitude_gains_modified=False,XYZ_filter_modified=False))
    print(json.dumps(serializable(dict(recorded=metrics,mocks=mocks)),indent=2))
if __name__=='__main__':main()
