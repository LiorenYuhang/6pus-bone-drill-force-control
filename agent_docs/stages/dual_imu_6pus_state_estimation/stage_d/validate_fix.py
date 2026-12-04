"""Before/after software experiments. Recorded feedback is NOT a new plant.

Replays the same recorded IK requests into both reference shapers. This is a
reference-generator comparison, not a counterfactual hardware closed-loop run.
"""
import argparse,csv,json
from control_adapter import *
from control import ReferenceGovernor

class TargetIK:
    def inverse_kinematics(self,pose):return self.target

def instance(cls,q):
    g=cls(q);g.kin=TargetIK();return g

def simulate(targets,times,q0):
    governors=[instance(c,q0) for c in [ReferenceGovernor,BrakingReferenceGovernor]]
    traces=[[],[]];velocities=[[],[]];accelerations=[[],[]]
    for i,(target,t) in enumerate(zip(targets,times)):
        dt=.02 if i==0 else t-times[i-1]
        for j,g in enumerate(governors):
            old=g.v.copy();g.kin.target=np.array(target)
            d=g.update(np.zeros(3),np.eye(3),dt)
            traces[j].append(d['q']);velocities[j].append(d['qd']);accelerations[j].append((g.v-old)/dt)
    return np.array(traces),np.array(velocities),np.array(accelerations)

def main():
    p=argparse.ArgumentParser();p.add_argument('--session',type=Path,required=True);p.add_argument('--out',type=Path,required=True);a=p.parse_args();a.out.mkdir(parents=True,exist_ok=False)
    rows=[json.loads(l) for l in (a.session/'control/tracking.jsonl').open()];selected=[];seen=set()
    for r in rows:
        if r['command_seq'] in seen or 'requested_q_m' not in r['attitude']:continue
        seen.add(r['command_seq']);selected.append(r)
    t=(np.array([r['reference_timestamp_ns'] for r in selected])-selected[0]['reference_timestamp_ns'])*1e-9
    targets=np.array([r['attitude']['requested_q_m'] for r in selected]);q0=.05+(np.array(rows[0]['actual_positions_steps'])-1000)*25e-6
    traces,vs,acc=simulate(targets,t,q0)
    names=['old','braking'];metrics={}
    for i,name in enumerate(names):
        metrics[name]=dict(target_tracking_rms_steps=np.sqrt(np.mean(((traces[i]-targets)/25e-6)**2,axis=0)),
            max_speed_m_s=np.max(abs(vs[i])),max_acceleration_m_s2=np.max(abs(acc[i])),
            output_peak_to_peak_steps=np.ptp(traces[i],axis=0)/25e-6)
    with (a.out/'recorded_request_shaper_comparison.csv').open('x') as f:
        w=csv.writer(f);w.writerow(['reference_time_s','command_seq']+[name+'_'+str(i+1) for name in ['recorded_raw_q_m','old_shaper_q_m','new_shaper_q_m'] for i in range(6)])
        for k,r in enumerate(selected):w.writerow([t[k],r['command_seq'],*targets[k],*traces[0,k],*traces[1,k]])
    ts=np.arange(200)*.02;step=np.full((200,6),.051);qs,_,_=simulate(step,ts,np.full(6,.05))
    step_metrics={name:dict(max_overshoot_steps=max(0.,float(qs[i,:,0].max()-.051))/25e-6,
        final_error_steps=float(qs[i,-1,0]-.051)/25e-6) for i,name in enumerate(names)}
    # Measured historical switch velocity is kept as evidence, not used as a
    # fabricated true disturbance. Test nonzero filter history independently.
    band=RecordedBandFilter();rest=np.array([.025,-.014,.004])
    for k in range(400):band.update(rest+np.array([.02*np.sin(k*.03),0,0]),.005)
    def bp():return dict(stamp_ns=1,R_WB=np.eye(3),omega_B=np.zeros(3),filter_state=np.vstack([band.bias,band.z1,band.p]),
        filter_clock_s=band.elapsed,filter_low_rad_s=band.wl,filter_washout_rad_s=band.wh)
    origin=IncrementalTranslation(bp(),rest);stat=[]
    for k in range(2000):
        band.update(rest,.005);b=origin.get(bp());stat.append([k*.005,*band.p,*(band.z1-band.wl*band.p),*b.p_WB,*b.v_WB])
    with (a.out/'constant_rest_with_history.csv').open('x') as f:
        w=csv.writer(f);w.writerow(['t']+[k+'_'+str(i) for k in ['raw_p','raw_v','increment_p','increment_v'] for i in range(3)]);w.writerows(stat)
    save(a.out/'metrics.json',dict(hardware_write_count=0,source_session=str(a.session.resolve()),
        interpretation='Open-loop shaper comparison on frozen recorded inputs; NOT new closed-loop hardware performance.',
        interval_source='recorded Parent reference publish stamps; missing Parent references cannot be reconstructed',
        received_unique_commands=len(selected),nonconsecutive_command_gaps=int(sum(np.diff([r['command_seq'] for r in selected])!=1)),
        recorded_request_comparison=metrics,synthetic_1mm_step=step_metrics,
        synthetic_rest_max_increment_p_m=float(np.max(np.abs(np.array(stat)[:,7:10]))),
        synthetic_rest_max_increment_v_m_s=float(np.max(np.abs(np.array(stat)[:,10:13])))))
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    f,ax=plt.subplots(3,2,figsize=(12,8),sharex=True)
    for i,c in enumerate(ax.ravel()):
        for y,label in [(targets,'same recorded IK request'),(traces[0],'old shaper replay'),(traces[1],'braking shaper replay')]:c.plot(t,(y[:,i]-.05)/25e-6,label=label,linewidth=.7)
        c.set_ylabel('ID'+str(i+1)+' steps from home');c.grid(alpha=.2)
    ax[0,0].legend(fontsize=7);f.suptitle('Frozen-input reference-generator experiment, NOT new hardware feedback');f.tight_layout();f.savefig(a.out/'recorded_shaper_comparison.png',dpi=130);plt.close(f)
    f,ax=plt.subplots(1,2,figsize=(11,4))
    for i,name in enumerate(names):ax[0].plot(ts,(qs[i,:,0]-.05)*1000,label=name)
    ax[0].axhline(1,color='k',linestyle='--');ax[0].set_ylabel('synthetic 1mm step output mm');ax[0].legend()
    stat=np.array(stat)
    ax[1].plot(stat[:,0],stat[:,1:4]*1000,linestyle='--');ax[1].plot(stat[:,0],stat[:,7:10]*1000)
    ax[1].set_ylabel('raw dashed / incremental solid position mm');ax[1].set_title('Constant rest input; nonzero pre-enable history')
    f.tight_layout();f.savefig(a.out/'synthetic_before_after.png',dpi=130);plt.close(f)

if __name__=='__main__':main()
