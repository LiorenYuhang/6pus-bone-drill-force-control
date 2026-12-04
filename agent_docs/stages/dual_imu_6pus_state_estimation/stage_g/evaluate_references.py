"""Identical recorded task requests, counterfactual reference generation only."""
from g_adapter import *
from optimizations import TimedCoordinatedReference
import argparse,csv,time
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from replay_g import SESSIONS

def rows(p):return [json.loads(l) for l in p.open() if l.strip()]
def csv_save(p,values):
    with p.open('x',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(values[0]));w.writeheader();w.writerows(values)

def main(out,budget_ms=1000.):
    out.mkdir(parents=True,exist_ok=False);summary=[]
    for name in ['e1','f3_01','f3_02','translation']:
        path=ROOT/'results/dual_imu_6pus_state_estimation'/SESSIONS[name];details=rows(path/'control/parent_reference_details.jsonl')
        active=[r for r in details if r['target_request']['phase']=='stabilize'];report=json.loads((path/'experiment_report.json').read_text())
        q0=.05+(np.array(report['plan']['initial_steps'])-1000)*25e-6;p0=np.array(report['plan']['initial_pose_m_rad'][:3]);req=np.array([r['target_request']['requested_pose_m_rad'] for r in active]);stamps=np.array([r['ns'] for r in active],np.int64);T=(stamps-stamps[0])*1e-9
        fig,ax=plt.subplots(2,1,figsize=(12,7));ax[0].plot(T,np.rad2deg(req[:,3:]),alpha=.3);ax[1].plot(T,(req[:,0]-p0[0])*1000,color='k',alpha=.5,label='recorded request X')
        for label,cls,fixed in [('E1',TimedCoordinatedReference,False),('G',AttitudePriorityReference,False),('G_attitude_only',AttitudePriorityReference,True)]:
            g=cls(q0);g.budget_ns=int(budget_ms*1e6);values=[];failure=None
            for i,r in enumerate(active):
                dt=.02 if i==0 else (stamps[i]-stamps[i-1])*1e-9
                R=Rotation.from_euler('xyz',req[i,3:]).as_matrix();p=p0 if fixed else req[i,:3]
                try:
                    tick=time.perf_counter_ns();d=g.update(p,R,dt);elapsed=(time.perf_counter_ns()-tick)*1e-6
                    err=log(g.R@R.T);closure=g.ik(g.p,g.R)-g.q
                    values.append([T[i],*g.p,*Rotation.from_matrix(g.R).as_euler('xyz'),*np.rad2deg(err),*d['qd'],*d['qdd'],elapsed,float(max(abs(closure)))])
                except Exception as e:failure=dict(index=i,elapsed_s=float(T[i]),reason=str(e));break
            x=np.array(values);vmax=max(abs(x[:,10:16]).flat) if len(x) else None
            metric=dict(dataset=name,method=label,cycles=len(x),requested_cycles=len(active),complete=len(x)==len(active),failure=failure,
                rotation_error_RMS_deg=rms(x[:,7:10]).tolist(),position_error_RMS_mm=(rms(x[:,1:4]-req[:len(x),:3])*1000).tolist(),
                velocity_max_mm_s=float(1000*vmax),acceleration_max_mm_s2=float(1000*max(abs(x[:,16:22]).flat)),
                compute_p50_ms=float(np.percentile(x[:,22],50)),compute_p99_ms=float(np.percentile(x[:,22],99)),compute_max_ms=float(max(x[:,22])),
                IK_closure_max_m=float(max(x[:,23])),plant_response='NOT_SIMULATED; actual historical plant cannot be counterfactually changed',budget_for_comparison_ms=budget_ms)
            summary.append(metric);np.savez_compressed(out/(name+'_'+label+'.npz'),values=x,requested=req,stamp_ns=stamps)
            ax[0].plot(x[:,0],x[:,9],label=label+' yaw request error deg');ax[1].plot(x[:,0],1000*(x[:,1]-p0[0]),label=label)
        ax[0].set_ylabel('RPY request / yaw reference error deg');ax[1].set_ylabel('X reference increment mm');ax[1].set_xlabel('elapsed s')
        for a in ax:a.grid();a.legend()
        fig.tight_layout();fig.savefig(out/(name+'_reference.png'),dpi=140);plt.close(fig)
    save(out/'metrics.json',summary);csv_save(out/'metrics.csv',[{k:json.dumps(v) if isinstance(v,(list,dict)) else v for k,v in r.items()} for r in summary])
if __name__=='__main__':
    a=argparse.ArgumentParser();a.add_argument('--out',type=Path,required=True);a.add_argument('--runtime-budget-ms',type=float,default=1000.);args=a.parse_args();main(args.out,args.runtime_budget_ms)
