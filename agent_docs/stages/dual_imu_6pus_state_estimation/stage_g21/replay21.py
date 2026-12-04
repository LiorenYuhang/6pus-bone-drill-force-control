"""G2.1 prefix-trained causal reference replay and conditional model rollout.

Measured FK/IMU outcomes remain the original experiment. A model prediction
under another command is never labelled measured FK or new IMU performance.
"""
import bootstrap21
from bootstrap21 import ROOT
import argparse,csv,json,time
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from g2_reference import ResourceReference
from coordinator import DynamicCoordinator
from execution_model import fit,validate,predict
from phase_match import PhaseMatch
from reuse_c import serializable
import importlib.util

PIPE=ROOT/'results/dual_imu_6pus_state_estimation/Stage_G1_real_20261129_142011/analysis_20261129_143000/run_pipeline.py'
spec=importlib.util.spec_from_file_location('analysis_pure',PIPE);A=importlib.util.module_from_spec(spec);spec.loader.exec_module(A)
METHODS=dict(G2=None,solver_only=(False,False,False),budget_only=(True,False,False),dynamic_only=(False,True,False),braking_only=(False,False,True),combined_no_phase=(True,True,True),phase_only=None,combined=(True,True,True))


def main():
    p=argparse.ArgumentParser();p.add_argument('--out',type=Path,required=True);p.add_argument('--methods',nargs='+',choices=METHODS,default=list(METHODS));p.add_argument('--prototype',choices=['active','rejected_sixd'],default='active');a=p.parse_args()
    coordinator_cls=DynamicCoordinator
    if a.prototype=='rejected_sixd':
        from rejected_sixd_candidate import DynamicCoordinator as coordinator_cls
    a.out.mkdir(parents=True,exist_ok=False)
    session=ROOT/'results/dual_imu_6pus_state_estimation/Stage_G2_real_20261129_170402'
    data=A.get_data('G2',session);active=[r for r in data['track'] if r['full'].get('stage_e_mode')=='six_dof']
    split=int(active[0]['ns']+12.5e9);model=fit(active,split);model['validation']=validate(active,model)
    A.save(a.out/'execution_model.json',model)
    # Parameter training ends BEFORE every evaluated reference. Thus a
    # same-experiment prefix is not silently used as a future-trained filter.
    details=data['details'];indices=[i for i,r in enumerate(details) if r['target_request']['ns']>=split and r['attitude'].get('stage_e_mode')=='six_dof']
    kin=A.Analytical6PusKinematics();metrics=[]
    for method in a.methods:
        i0=indices[0];prev=details[i0-1];q0=np.array(prev['target_m']);flags=METHODS[method]
        gov=ResourceReference(q0) if flags is None else coordinator_cls(q0,full_budget=flags[0],dynamic=flags[1],braking=flags[2],rates=model['rates_per_s'])
        gov.p=np.array(prev['target_pose_m_rad'][:3]);gov.R=Rotation.from_euler('xyz',prev['target_pose_m_rad'][3:]).as_matrix();gov.v=np.array(prev['attitude']['reference_velocity_m_s']);gov.budget_ns=8_000_000
        tau=1/min(model['rates_per_s']);phase=PhaseMatch([tau,tau,0.]) if method in ['phase_only','combined'] else None
        if phase:
            for rr in details[:i0]:
                aa=rr['attitude']
                if aa.get('stage_e_mode')=='six_dof':phase.step(aa['base']['stamp_ns'],aa['base']['p_WB'],aa['base']['v_WB'])
        values=[];failure=None;future=0;previous_ns=prev['target_request']['ns'];qmodel=np.array(prev['attitude']['actual_actuator_state']['q_m']);prior_qref=q0.copy();guess=prev['target_pose_m_rad']
        for i in indices:
            r=details[i];aa=r['attitude'];ns=r['target_request']['ns'];dt=(ns-previous_ns)*1e-9
            actual=aa['actual_actuator_state'];future+=sum(int(x>ns) for x in actual['axis_rx_ns'])+int(aa['state_stamp_ns']>ns)
            if future:raise ValueError('future measurement in replay')
            gov.observe(dict(actual,live_clock=False));gov.attitude_p=np.array(aa['base']['R_WB']).T@aa['desired_world_p_m']
            target=np.array(r['target_request']['requested_pose_m_rad']);R=Rotation.from_euler('xyz',target[3:]).as_matrix()
            command=target[:3].copy()
            if phase:
                b=aa['base'];pf,vf=phase.step(b['stamp_ns'],b['p_WB'],b['v_WB']);RB=np.array(b['R_WB'])
                desired=RB.T@(aa['desired_world_p_m']-pf);vel=-RB.T@vf-np.cross(b['omega_B'],desired)
                params=data['report']['plan']['outer_parameters']
                command=desired+params['kp']*(desired-aa['relative_p_m'])+params['kd_s']*(vel-aa['relative_v_m_s'])+target[:3]-aa['task_pd_p_m']
            try:
                qmodel=predict(qmodel,prior_qref,dt,model['rates_per_s'])
                begin=time.perf_counter_ns();d=gov.update(command,R,dt);elapsed=(time.perf_counter_ns()-begin)*1e-6
                f=kin.forward_kinematics_with_metrics(qmodel,initial_guess=guess)
                if not f.converged:raise ValueError('conditional model FK did not converge')
                guess=f.pose;rr=Rotation.from_euler('xyz',guess[3:]).as_matrix()
                assert max(abs(d['qd']))<=gov.vmax+1e-9 and max(abs(d['qdd']))<=gov.amax+1e-7
                assert min(gov.q)>=min(gov.low) and max(gov.q)<=max(gov.high)
                assert max(abs(gov.ik(gov.p,gov.R)-gov.q))<1e-12
                diag=gov.extra if flags is None else gov.diagnostics
                values.append(dict(ns=ns,time_s=(ns-split)*1e-9,raw=target[:3],controller_request=command,accepted=gov.p.copy(),Rerror=np.rad2deg(Rotation.from_matrix(gov.R@R.T).as_rotvec()),
                    actual_recorded=aa['relative_p_m'],model_FK=guess[:3].copy(),model_Rerror=np.rad2deg(Rotation.from_matrix(rr@R.T).as_rotvec()),
                    q=gov.q.copy(),qd=d['qd'],qdd=d['qdd'],qmodel=qmodel.copy(),compute_ms=elapsed,
                    conditioned=diag.get('conditioned_request_m',target[:3]),condition=diag.get('condition_number'),budget_ratio=diag.get('full_pose_budget_ratio'),fallback=diag.get('fallback',False)))
                prior_qref=gov.q.copy();previous_ns=ns
            except Exception as exc:failure=dict(ns=ns,reason=repr(exc));break
        A.csvsave(a.out/(method+'_timeline.csv'),values)
        x=lambda key:np.array([r[key] for r in values]);tt=x('time_s')
        row=dict(method=method,cycles=len(values),expected_cycles=len(indices),failure=failure,complete=len(values)==len(indices),future_uses=future,
                 request_to_reference_RMSE_mm=1000*A.rms(x('accepted')-x('raw')),
                 own_controller_request_to_reference_RMSE_mm=1000*A.rms(x('accepted')-x('controller_request')),
                 request_to_reference_std_ratio=np.std(x('accepted'),axis=0)/np.maximum(np.std(x('raw'),axis=0),1e-15),
                 R_request_to_reference_RMS_deg=A.rms(x('Rerror')),conditional_model_RMS_XYZ_mm=1000*A.rms(x('model_FK')-x('raw')),
                 conditional_model_RMS_RPY_deg=A.rms(x('model_Rerror')),
                 reference_to_model_FK_RMSE_mm=1000*A.rms(x('accepted')-x('model_FK')),
                 peak_velocity_mm_s=1000*np.max(abs(x('qd'))),peak_acceleration_mm_s2=1000*np.max(abs(x('qdd'))),
                 acceleration_over95_fraction=float(np.mean(np.max(abs(x('qdd')),axis=1)>.95*gov.amax)),
                 qmin_m=np.min(x('q')),qmax_m=np.max(x('q')),compute_ms=A.stat(x('compute_ms')),
                 request_to_reference_lag=[A.lag(tt,x('raw')[:,j],x('accepted')[:,j]) for j in range(3)],
                 hardware_write_count=0,measured_outcome_changed=False,
                 scope='causal frozen-request replay; conditional identified-model rollout is NOT new hardware or a full sensor-feedback closed loop')
        metrics.append(row);A.save(a.out/(method+'_metrics.json'),row);print(method,json.dumps(A.clean(row)),flush=True)
    A.save(a.out/'metrics.json',metrics);A.csvsave(a.out/'metrics.csv',metrics)
    import matplotlib;matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axs=plt.subplots(3,2,figsize=(15,10),sharex=True)
    for method in a.methods:
        with (a.out/(method+'_timeline.csv')).open() as file:rr=list(csv.DictReader(file))
        tt=np.array([float(r['time_s']) for r in rr]);accepted=np.array([json.loads(r['accepted']) for r in rr]);target=np.array([json.loads(r['raw']) for r in rr]);rot=np.array([json.loads(r['Rerror']) for r in rr])
        for j in range(3):
            axs[j,0].plot(tt,1000*(accepted[:,j]-target[0,j]),label=method,lw=.8);axs[j,1].plot(tt,rot[:,j],label=method,lw=.8)
            if method==a.methods[0]:axs[j,0].plot(tt,1000*(target[:,j]-target[0,j]),'k--',label='fixed recorded request')
    for j in range(3):axs[j,0].set_ylabel('XYZ'[j]+' mm');axs[j,1].set_ylabel(['Roll','Pitch','Yaw'][j]+' reference error deg')
    for ax in axs.flat:ax.grid(alpha=.3);ax.set_xlabel('held-out seconds; original timestamps')
    axs[0,0].legend(fontsize=7,ncol=2);fig.tight_layout();fig.savefig(a.out/'ablation.png',dpi=150)


if __name__=='__main__':main()
