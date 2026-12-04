"""Compare G1/G2 braking on both recorded real entry states; no motor I/O."""
import g2_bootstrap
from g2_bootstrap import ROOT
from g2_stop import CommonPathStop as FastStop
from g_reference import AttitudePriorityReference,CommonPathStop
from validate_g1 import make_stop
from reuse_c import *
import argparse,time,csv

def real_g1():
    p=ROOT/'results/dual_imu_6pus_state_estimation/Stage_G1_real_20261129_142011/control/parent_reference_details.jsonl'
    rr=[json.loads(l) for l in p.open()];before=next(r for r in reversed(rr) if r['target_request']['phase']=='stabilize');first=next(r for r in rr if r['target_request']['phase']=='runout');pose=np.array(first['attitude']['runout']['incoming_pose'])
    g=AttitudePriorityReference(before['target_m']);g.p=pose[:3];g.R=Rotation.from_euler('xyz',pose[3:]).as_matrix();g.v=np.array(before['attitude']['reference_velocity_m_s'])
    return g,CommonPathStop(g)

def main():
    p=argparse.ArgumentParser();p.add_argument('--out',type=Path,required=True);a=p.parse_args();a.out.mkdir(parents=True,exist_ok=False);records=[];summary=[]
    cases=[('G_ID5_last',lambda:make_stop(True),[.02]),('G_full',lambda:make_stop(False),[.02]),('G_unequal',lambda:make_stop(False),[.031,.009,.02]),('G1_real_entry',real_g1,[.025395799,.032983089,.030536580,.044684124])]
    for name,factory,pattern in cases:
        for label,cls in [('G1',CommonPathStop),('G2',FastStop)]:
            work=[];stop_times=[]
            for repeat in range(5):
                g,old=factory();s=cls.__new__(cls);s.__dict__.update(old.__dict__);elapsed=0.
                for k in range(160):
                    dt=pattern[k%len(pattern)];tick=time.perf_counter_ns();d=s.update(dt);ms=(time.perf_counter_ns()-tick)*1e-6;elapsed+=dt;work.append(ms)
                    assert max(abs(d['qd']))<=g.vmax+1e-9 and max(abs(d['qdd']))<=g.amax+1e-7
                    assert np.all(g.q>=g.low) and np.all(g.q<=g.high) and max(abs(g.ik(g.p,g.R)-g.q))<1e-12
                    records.append(dict(case=name,method=label,repeat=repeat,step=k,dt_s=dt,elapsed_s=elapsed,work_ms=ms,max_v_mm_s=max(abs(d['qd']))*1000,max_a_mm_s2=max(abs(d['qdd']))*1000,**d['solver']))
                    if max(abs(d['qd']))<=5e-5:break
                else:raise AssertionError('stop not completed')
                stop_times.append(elapsed)
            summary.append(dict(case=name,method=label,calls=len(work),p50_ms=np.percentile(work,50),p99_ms=np.percentile(work,99),max_ms=max(work),over20=sum(x>20 for x in work),stop_time_s=stop_times,original_bounds_checked=True,hardware_write_count=0))
    save(a.out/'metrics.json',summary)
    with (a.out/'timeline.csv').open('x',newline='') as f:
        w=csv.DictWriter(f,list(records[0]));w.writeheader();w.writerows(records)
    print(json.dumps(serializable(summary),indent=2))
if __name__=='__main__':main()
