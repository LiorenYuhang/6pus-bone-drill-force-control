"""Causal counterfactual reference replay. Recorded plant is NOT changed.

G/G1 use saved causal mechanical inputs, historical E1/F3 use existing verified
raw-message mechanical-input replay. New filter/commands use no later sample.
"""
import g2_bootstrap
from g2_bootstrap import ROOT
from g_reference import AttitudePriorityReference
from g2_reference import ResourceReference
from g2_translation import DualTranslation,TranslationOrigin
from reuse_c import *
import argparse,csv,time

SESSIONS=dict(g1='Stage_G1_real_20261129_142011',g='Stage_G_real_20261129_125841',e1='Stage_E1_real_20261128_02',
 f3_01='Stage_F_20261128_193337/F3_random_20261128_195801',f3_02='Stage_F_20261128_193337/F3_random_20261128_202306',translation='Stage_F_20261128_193337/F3_random_translation_20261128_220000_14808')
METHODS=['G1','filter_only','condition_only','allocate_only','G2','all_candidate']

def rows(p):return [json.loads(l) for l in p.open() if l.strip()]
def csv_save(p,rs):
    if not rs:return
    with p.open('x',newline='') as f:
        w=csv.DictWriter(f,list(rs[0]));w.writeheader();w.writerows([{k:json.dumps(serializable(v)) if isinstance(v,(list,dict,np.ndarray)) else v for k,v in r.items()} for r in rs])

def inputs(name,path):
    if name in ['g','g1']:
        ss=rows(path/'estimator/estimator_state.jsonl');result=[]
        for s in ss:
            g=s['base'].get('stage_g_translation')
            if g is None:continue
            sources=[v for v in g['input_source_ns'].values() if v is not None]
            if any(v>s['state_stamp_ns'] for v in sources):raise ValueError('future source in recorded mechanical input')
            result.append((s['state_stamp_ns'],s['publish_stamp_ns'],s['sequence'],g['a_B_W'],g['a_P_W'],g['d_W'],g['d_dot_W']))
        return result,dict(source=str(path/'estimator/estimator_state.jsonl'),availability='recorded publish_stamp and state sequence',future_source_rows=0)
    cache=ROOT/'results/dual_imu_6pus_state_estimation/Stage_G_offline_20261129_120254/validated_replay'/name
    meta=json.loads((cache/'metrics.json').read_text());assert meta['future_uses']==0
    x=np.load(cache/'mechanical_inputs.npz')['values'];result=[]
    for r in x:
        b=r[1:4];p=r[4:7];result.append((int(r[0]),int(r[0]),None,None if not np.isfinite(b).all() else b,None if not np.isfinite(p).all() else p,r[7:10],r[10:13]))
    return result,dict(source=str(cache),availability='causal raw-event replay, zero processing latency assumed; not measured publish latency',future_source_rows=meta['future_uses'])

def replay(name,out,bias_hz=.03,integration_hz=.08,methods=METHODS,budget_ms=1000.):
    path=ROOT/'results/dual_imu_6pus_state_estimation'/SESSIONS[name];report=json.loads((path/'experiment_report.json').read_text());details=rows(path/'control/parent_reference_details.jsonl')
    detail=[r for r in details if r['target_request']['phase']=='stabilize'];stream,scope=inputs(name,path)
    model=DualTranslation(bias_hz,integration_hz);index=0;latest=None;static=[];origin=None;requests=[];base_est=[];future=0
    for r in detail:
        a=r['attitude'];now=r['target_request']['ns'];source_stamp=a['state_stamp_ns'];source_seq=a['state_sequence']
        while index<len(stream):
            stamp,pub,seq,b,p,d,dv=stream[index]
            if stamp>source_stamp or pub>now or seq is not None and seq>source_seq:break
            latest=model.step(stamp,b,p,d,dv);index+=1
        if latest is None:raise ValueError('no causally available mechanical input')
        future+=int(not latest['stamp_ns']<=source_stamp<=now)
        assert latest['stamp_ns']<=source_stamp<=now
        base=dict(a['base'],stage_g_translation=latest)
        if a['stage_e_mode']=='six_dof':
            if origin is None:
                st=np.array(static[-512:]);assert len(st)>=20
                origin=TranslationOrigin(base,st[:,:3].mean(0),st[:,3:].mean(0),st[:,:3].var(0),st[:,3:].var(0),len(st))
            b=origin.get(base);RB=b.R_WB;desire=RB.T@(np.array(a['desired_world_p_m'])-b.p_WB);v=-RB.T@b.v_WB-np.cross(b.omega_B,desire)
            kp=report['plan']['outer_parameters']['kp'];kd=report['plan']['outer_parameters']['kd_s']
            alternative=desire+kp*(desire-a['relative_p_m'])+kd*(v-a['relative_v_m_s'])
            alternative+=np.array(r['target_request']['requested_pose_m_rad'][:3])-a['task_pd_p_m']
            base_est.append(dict(ns=now,source_ns=latest['stamp_ns'],p_W=b.p_WB,v_W=b.v_WB))
        else:
            if all(latest['current_acceleration_valid']):static.append(np.r_[latest['a_B_W'],latest['a_P_W']])
            alternative=np.array(r['target_request']['requested_pose_m_rad'][:3])
        requests.append(alternative)
    q0=.05+(np.array(report['plan']['initial_steps'])-1000)*25e-6;requested=np.array([r['target_request']['requested_pose_m_rad'] for r in detail]);stamps=np.array([r['target_request']['ns'] for r in detail],np.int64)
    out.mkdir(parents=True,exist_ok=False);metrics=[];first_six=next(i for i,r in enumerate(detail) if r['attitude']['stage_e_mode']=='six_dof');kin=Analytical6PusKinematicsBaseline().kin
    for method in methods:
        gov=AttitudePriorityReference(q0) if method in ['G1','filter_only'] else ResourceReference(q0,condition=method in ['condition_only','G2','all_candidate'],allocate=method in ['allocate_only','G2','all_candidate'])
        gov.budget_ns=int(budget_ms*1e6);values=[];failure=None;allocated=0;attitude_free=0
        for i,r in enumerate(detail):
            a=r['attitude'];dt=.02 if i==0 else (stamps[i]-stamps[i-1])*1e-9;R=Rotation.from_euler('xyz',requested[i,3:]).as_matrix()
            p=np.asarray(requests[i] if method in ['filter_only','all_candidate'] else requested[i,:3]);actual=a.get('actual_actuator_state')
            if actual is not None:
                assert all(ns<=stamps[i] for ns in actual['axis_rx_ns']);gov.observe(dict(actual,live_clock=False))
            if isinstance(gov,ResourceReference):gov.attitude_p=None if a['stage_e_mode']!='six_dof' else np.asarray(a['base']['R_WB']).T@np.array(a['desired_world_p_m'])
            try:
                tick=time.perf_counter_ns();d=gov.update(p,R,dt);work=(time.perf_counter_ns()-tick)*1e-6
                assert max(abs(d['qd']))<=gov.vmax+1e-9 and max(abs(d['qdd']))<=gov.amax+1e-7 and min(gov.q)>=gov.low.min()-1e-10 and max(gov.q)<=gov.high.max()+1e-10
                assert max(abs(gov.ik(gov.p,gov.R)-gov.q))<1e-12
                if isinstance(gov,ResourceReference):allocated+=int(gov.extra['axis_allocation_used']);attitude_free+=int(gov.extra['full_requested_attitude_reached'])
                pc=np.array(p) if not isinstance(gov,ResourceReference) else np.array(gov.extra['conditioned_request_m'])
                values.append([stamps[i],*p,*pc,*gov.p,*Rotation.from_matrix(gov.R@R.T).as_rotvec(),*d['qd'],*d['qdd'],work,*gov.q])
            except Exception as e:failure=dict(index=i,ns=int(stamps[i]),reason=repr(e));break
        x=np.array(values);active=x[first_six:];p_error=active[:,7:10]-active[:,1:4];condition_error=active[:,7:10]-active[:,4:7]
        metrics.append(dict(dataset=name,method=method,cycles=len(x),expected_cycles=len(detail),complete=len(x)==len(detail),failure=failure,
            raw_request_to_reference_RMSE_mm=1000*rms(p_error),conditioned_request_to_reference_RMSE_mm=1000*rms(condition_error),
            request_p2p_mm=1000*np.ptp(active[:,1:4],axis=0),conditioned_p2p_mm=1000*np.ptp(active[:,4:7],axis=0),accepted_p2p_mm=1000*np.ptp(active[:,7:10],axis=0),
            attitude_request_error_RMS_deg=np.rad2deg(rms(active[:,10:13])),vmax_mm_s=1000*np.max(abs(x[:,13:19])),amax_mm_s2=1000*np.max(abs(x[:,19:25])),
            compute_p50_ms=np.percentile(x[:,25],50),compute_p99_ms=np.percentile(x[:,25],99),compute_max_ms=np.max(x[:,25]),compute_over20=int(np.sum(x[:,25]>20)),compute_over40=int(np.sum(x[:,25]>40)),compute_over100=int(np.sum(x[:,25]>100)),priority_solver_budget_ms=budget_ms,
            pct_accel_over95=100*np.mean(np.max(abs(active[:,19:25]),axis=1)>.95*gov.amax),future_source_uses=future,
            axis_allocated_frames=allocated,full_requested_attitude_reached_frames=attitude_free,recorded_FK_is_counterfactual_truth=False,hardware_write_count=0))
        centers=np.array([np.asarray(r['attitude']['base']['R_WB']).T@r['attitude']['desired_world_p_m'] if r['attitude']['stage_e_mode']=='six_dof' else r['target_request']['requested_pose_m_rad'][:3] for r in detail])
        np.savez_compressed(out/(method+'.npz'),values=x,requested=requested,alternative=np.array(requests),attitude_position=centers,active_start_index=first_six)
        print(name,method,serializable(metrics[-1]),flush=True)
    save(out/'metrics.json',dict(source=str(path),mechanical_input_scope=scope,filter_poles_hz=[bias_hz,integration_hz],metrics=metrics,reference_replay='recorded plant/attitude feedback held fixed, NOT new closed-loop response'))
    csv_save(out/'metrics.csv',metrics);csv_save(out/'new_base_estimate.csv',base_est)
    return metrics

def main():
    p=argparse.ArgumentParser();p.add_argument('--out',type=Path,required=True);p.add_argument('--only',nargs='+',choices=SESSIONS,default=['g1']);p.add_argument('--methods',nargs='+',choices=METHODS,default=METHODS);p.add_argument('--runtime-budget-ms',type=float,default=1000.);a=p.parse_args();a.out.mkdir(parents=True,exist_ok=False)
    all=[]
    for name in a.only:all+=replay(name,a.out/name,methods=a.methods,budget_ms=a.runtime_budget_ms)
    save(a.out/'metrics.json',all)
if __name__=='__main__':main()
