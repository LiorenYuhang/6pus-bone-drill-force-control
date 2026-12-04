"""Opt-in bounded asynchronous timing/GC diagnostics; no hardware access.
Never disables collection, changes scheduling, or intercepts safety checks.
"""
import gc,sys,time,threading
from .process_recording import AsyncRecords

class RealtimeDiagnostics:
    def __init__(self,directory,prefix='parent',capacity=8192,trace_gc=True):
        self.records=AsyncRecords(directory,capacity=capacity);self.prefix=prefix;self.missed=0;self.previous_publish=None;self.gc_starts={};self.trace_gc=trace_gc
        if trace_gc:gc.callbacks.append(self.gc_event)
    def emit(self,kind,row):self.records.submit(self.prefix+'_'+kind+'.jsonl',row)
    def gc_event(self,phase,info):
        ident=threading.get_ident();key=(ident,info['generation'])
        if phase=='start':
            frame=sys._getframe(1);stack=[]
            while frame is not None and len(stack)<10:
                stack.append((frame.f_code.co_filename,frame.f_code.co_name,frame.f_lineno));frame=frame.f_back
            self.gc_starts[key]=(time.monotonic_ns(),time.thread_time_ns(),stack)
        else:
            start=self.gc_starts.pop(key,None)
            if start:self.emit('gc',dict(start_ns=start[0],end_ns=time.monotonic_ns(),thread_cpu_ns=time.thread_time_ns()-start[1],generation=info['generation'],collected=info['collected'],uncollectable=info['uncollectable'],thread=threading.current_thread().name,stack=start[2]))
    def cycle(self,row):
        publish=row.get('reference_publish_ns');gap=None if publish is None or self.previous_publish is None else publish-self.previous_publish
        if publish is not None:self.previous_publish=publish
        row.update(publish_interval_ns=gap,queue_depth=self.records.queue.qsize(),missed_deadline_count=self.missed)
        if row.get('work_end_ns',row['cycle_end_ns'])-row['cycle_start_ns']>20_000_000:self.missed+=1
        row['missed_deadline_count']=self.missed;self.emit('cycles',row)
    def close(self):
        if self.trace_gc and self.gc_event in gc.callbacks:gc.callbacks.remove(self.gc_event)
        return self.records.close()
