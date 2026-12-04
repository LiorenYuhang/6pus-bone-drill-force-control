"""Accelerated real tracking replay. This is NOT real-time/hardware evidence."""
import argparse,json,sys,time,gc
from dataclasses import asdict
from pathlib import Path
HERE=Path(__file__).resolve().parent;DYNAMIC=HERE.parent;ROOT=HERE.parents[4]
sys.path.insert(0,str(DYNAMIC));from m1_native import M1Plan,schedule
from pus6_force_control.mode3_dual_imu import SyntheticImuSource,DualImuMotionConfig,load_attitude_parameters
from pus6_force_control.z_position_motion import pid_config
from pus6_force_control.realtime_diagnostics import RealtimeDiagnostics

class Retained:
    def __init__(self):self.rows={}
    def consume(self,r):
        key=r.get('attitude',{}).get('m1_trial')
        if key and r.get('actual_pose_m_rad') is not None:self.rows.setdefault(key,[]).append(r)
class Aggregate:
    def __init__(self):self.rows={}
    def consume(self,r):
        key=r.get('attitude',{}).get('m1_trial');p=r.get('actual_pose_m_rad')
        if not key or p is None:return
        error=max(map(abs,r['position_error_steps']))*.000025
        if key not in self.rows:self.rows[key]=dict(samples=0,min=list(p),max=list(p),error=0.)
        a=self.rows[key];a['samples']+=1;a['min']=[min(x,y) for x,y in zip(a['min'],p)];a['max']=[max(x,y) for x,y in zip(a['max'],p)];a['error']=max(a['error'],error)

def main():
    p=argparse.ArgumentParser();p.add_argument('tracking');p.add_argument('--out',required=True);p.add_argument('--mode',choices=['retained','aggregate'],required=True);p.add_argument('--repeats',type=int,default=1);a=p.parse_args();out=Path(a.out);out.mkdir(parents=True,exist_ok=False)
    plan=M1Plan([1000]*6,DualImuMotionConfig(),source=SyntheticImuSource(),parameters=load_attitude_parameters(ROOT/'bone_ws/src/pus6_force_control/config/mode3_dual_imu.yaml'),stages=schedule());quality=Retained() if a.mode=='retained' else Aggregate();perf=RealtimeDiagnostics(out,'replay');i=0
    try:
        for repeat in range(a.repeats):
            with Path(a.tracking).open() as source:
                for line in source:
                    start=time.monotonic_ns();cpu=time.thread_time_ns();t0=start
                    r=json.loads(line);quality.consume(r);decode=time.monotonic_ns();pose,q=plan.target('stabilize',r.get('phase_elapsed_s',0));target=time.monotonic_ns()
                    command=dict(publish_ns=time.monotonic_ns(),target_m=q.tolist(),target_pose_m_rad=pose.tolist(),attitude=plan.control_diagnostics,pid_config=asdict(pid_config(plan)));cfg=time.monotonic_ns();packet=json.dumps(command);end=time.monotonic_ns()
                    perf.cycle(dict(cycle_start_ns=start,cycle_end_ns=end,reference_publish_ns=command['publish_ns'],process_cpu_time_ns=time.process_time_ns(),thread_cpu_duration_ns=time.thread_time_ns()-cpu,decode_consume_ns=decode-t0,reference_generation_ns=target-decode,config_materialize_ns=cfg-target,serialization_ns=end-cfg,replay_index=i,mode=a.mode));i+=1
    finally:health=perf.close()
    (out/'summary.json').write_text(json.dumps(dict(evidence='accelerated_allocation_replay_NOT_realtime',mode=a.mode,rows=i,retained_rows=sum(len(x) for x in quality.rows.values()) if a.mode=='retained' else 0,writer=health,hardware_write_count=0),indent=2))
if __name__=='__main__':main()
