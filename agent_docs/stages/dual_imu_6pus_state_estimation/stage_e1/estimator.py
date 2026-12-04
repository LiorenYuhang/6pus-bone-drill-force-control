"""Retained 200Hz observer; cache encoder fits and compact control transport."""
from adapter import StageE1Core
import live_estimator as retained
from std_msgs.msg import String
import time,json

class Estimator(retained.LiveEstimator):
    def tick(self):
        try:
            if self.error is not None:return
            packet=self.core.step(time.monotonic_ns())
            if packet is None:return
            packet['stream']='estimator_state';self.writer.submit(packet)
            compact=dict(packet,covariance=None,covariance_storage='full estimator_state.jsonl')
            self.publisher.publish(String(data=json.dumps(compact,allow_nan=False,separators=(',',':'))))
        except Exception as exc:
            self.error=repr(exc);self.publisher.publish(String(data=json.dumps(dict(error=self.error,stamp_ns=time.monotonic_ns()))));self.get_logger().error(self.error)

retained.LiveCore=StageE1Core
retained.LiveEstimator=Estimator
if __name__=='__main__':retained.main()
