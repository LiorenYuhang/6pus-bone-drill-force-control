import sys
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from m1_native import M1Plan,schedule,reference_elapsed
from pus6_force_control.mode3_dual_imu import SyntheticImuSource,load_attitude_parameters,DualImuMotionConfig

def test_current_start_and_fixed_five_dof():
    stages=schedule();plan=M1Plan([1000,999,1002,1000,999,1001],DualImuMotionConfig(),source=SyntheticImuSource(),parameters=load_attitude_parameters(Path(__file__).resolve().parents[5]/'bone_ws/src/pus6_force_control/config/mode3_dual_imu.yaml'),stages=stages)
    pose,q=plan.target('stabilize',2.5)
    np.testing.assert_allclose(pose[1:],plan.initial_pose[1:]);assert abs(pose[0]-plan.initial_pose[0]-.001)<1e-12
    np.testing.assert_allclose(plan.target('initial_hold',0)[1],plan.initial_q,atol=1e-12)
    np.testing.assert_allclose(plan.target('final_hold',0)[1],plan.initial_q,atol=1e-12)
    assert plan.summary()['trajectory']=='M1_smooth_sine_native_parent'

def test_schedule_and_smooth_boundaries():
    stages=schedule();assert [s['id'] for s in stages]==['M1-A-X','M1-A-Y','M1-A-Z','M1-B-X','M1-B-Y','M1-B-Z']
    for s in stages:
        assert s['duration_s']==(10 if '-A-' in s['id'] else 60)
        for u in [0,1e-6,s['duration_s']-1e-6]:
            _,d,_=reference_elapsed(s['start_s']+u,stages);assert abs(d)<1e-10

def test_query_receipt_race_does_not_relax_age_limit():
    import threading,time,pytest
    from m1_native import CheckedSource
    class Collector:
        def poll(self):return None
    class Source:
        kind='test'
        def __init__(self):
            self.buffer=type('Buffer',(),{})();self.buffer.lock=threading.Lock();self.buffer.timeout_ns=100_000_000;self.buffer.history={'base':[(time.monotonic_ns(),None)],'platform':[(time.monotonic_ns(),None)]}
        def snapshot(self,now):
            if any(x[-1][0]>now or now-x[-1][0]>100_000_000 for x in self.buffer.history.values()):raise ValueError('stale')
            return {'ok':True}
    s=Source();c=CheckedSource(s,Collector());assert c.snapshot(1)['ok']
    s.buffer.history={'base':[(1,None)],'platform':[(1,None)]}
    with pytest.raises(ValueError):c.snapshot(time.monotonic_ns())
