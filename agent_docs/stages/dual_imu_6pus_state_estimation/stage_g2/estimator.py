"""Same G1 dual-IMU observer/filter, additive G2 configuration and full timing."""
import g2_bootstrap
from g2_adapter import PARAMETERS
from g_adapter import StageGCore
import live_estimator as retained
import importlib.util
_spec=importlib.util.spec_from_file_location('retained_stage_g_estimator',g2_bootstrap.STAGE_G2.parent/'stage_g/estimator.py')
_module=importlib.util.module_from_spec(_spec);_spec.loader.exec_module(_module)
StageGEstimator=_module.Estimator
import json,time
from std_msgs.msg import String

class Estimator(StageGEstimator):
    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs);p=self.directory/'configuration.json';d=json.loads(p.read_text());d.update(stage='G2',parameters=PARAMETERS);p.write_text(json.dumps(d,indent=2)+'\n')
    def tick(self):
        try:
            if self.error is not None:return
            start=time.perf_counter_ns();packet=self.core.step(time.monotonic_ns())
            if packet is None:return
            packet['stage_g2_full_compute_ns']=time.perf_counter_ns()-start
            packet['publish_stamp_ns']=time.monotonic_ns();packet['stream']='estimator_state';self.writer.submit(packet)
            self.publisher.publish(String(data=json.dumps(dict(packet,covariance=None,covariance_storage='full estimator_state.jsonl'),allow_nan=False,separators=(',',':'))))
        except Exception as e:
            self.error=repr(e);self.publisher.publish(String(data=json.dumps(dict(error=self.error,stamp_ns=time.monotonic_ns()))));self.get_logger().error(self.error)

retained.LiveCore=StageGCore;retained.LiveEstimator=Estimator
if __name__=='__main__':retained.main()
