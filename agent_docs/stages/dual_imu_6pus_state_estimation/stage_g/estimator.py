"""Read-only Stage G estimator; no sensor driver or serial ownership."""
from g_adapter import StageGCore
import live_estimator as retained
import json,time
from std_msgs.msg import String

class Estimator(retained.LiveEstimator):
    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs)
        path=self.directory/'configuration.json';configuration=json.loads(path.read_text())
        configuration.update(stage='G',translation='dual-inertial + matched-filter relative FK; explicit missing-input model propagation',
            translation_corner_hz=.08,position_transfer='(s/(s+2*pi*0.08))^3',absolute_position_observable=False,
            platform_gravity_orientation='own fused quaternion increment, once anchored to initial mechanical FK',
            conditional_covariance_excludes='common bias drift, gravity/model/FK errors; no absolute-position accuracy claim')
        path.write_text(json.dumps(configuration,ensure_ascii=False,indent=2)+'\n')
    def tick(self):
        try:
            if self.error is not None:return
            p=self.core.step(time.monotonic_ns())
            if p is None:return
            p['stream']='estimator_state';self.writer.submit(p)
            self.publisher.publish(String(data=json.dumps(dict(p,covariance=None,covariance_storage='full estimator_state.jsonl'),allow_nan=False,separators=(',',':'))))
        except Exception as e:
            self.error=repr(e);self.publisher.publish(String(data=json.dumps(dict(error=self.error,stamp_ns=time.monotonic_ns()))));self.get_logger().error(self.error)

retained.LiveCore=StageGCore;retained.LiveEstimator=Estimator
if __name__=='__main__':retained.main()
