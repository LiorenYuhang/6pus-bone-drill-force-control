"""Optional fixed-lag causal sampling in a declared effective host-time frame.

No clock calibration is performed. A source stamp maps to stamp + offset.
Only samples received by publish_stamp AND mapped at/before state_stamp qualify.
This is ZOH, never two-sided interpolation. It is not used silently by replay_c.
"""
from collections import deque

class CausalEpochBuffer:
    def __init__(self,offset_ns=0,capacity=256):
        self.offset_ns=int(offset_ns);self.rows=deque(maxlen=capacity)
    def push(self,source_stamp_ns,available_ns,value,valid=True):
        source_stamp_ns=int(source_stamp_ns);available_ns=int(available_ns)
        if source_stamp_ns>available_ns:raise ValueError('source RX cannot follow availability')
        if self.rows and available_ns<self.rows[-1][1]:raise ValueError('nonmonotonic arrival')
        self.rows.append((source_stamp_ns,available_ns,value,bool(valid)))
    def at(self,state_stamp_ns,publish_stamp_ns,max_age_ns=25_000_000):
        if state_stamp_ns>publish_stamp_ns:raise ValueError('state epoch exceeds publication')
        for source,available,value,valid in reversed(self.rows):
            mapped=source+self.offset_ns
            if available>publish_stamp_ns or mapped>state_stamp_ns:continue
            age=state_stamp_ns-mapped
            return dict(value=value if valid and age<=max_age_ns else None,
                valid=valid and age<=max_age_ns,source_stamp_ns=source,
                available_ns=available,mapped_stamp_ns=mapped,data_age_ns=age,
                state_stamp_ns=state_stamp_ns,publish_stamp_ns=publish_stamp_ns,
                noncausal=False,method='effective_host_offset_causal_ZOH')
        return None
