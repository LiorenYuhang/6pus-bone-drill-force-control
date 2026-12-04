"""Read an existing Bridge log without owning any UART/socket or controller."""
import json
from pathlib import Path
class TrackingTail:
    def __init__(self,path,from_start=False):
        self.path=Path(path);self.offset=0;self.pending=b'';self.identity=None;self.errors=[];self.from_start=from_start;self.first=True
    def poll(self,limit=262144):
        if not self.path.exists():return []
        s=self.path.stat();identity=(s.st_dev,s.st_ino)
        if self.identity is not None and (identity!=self.identity or s.st_size<self.offset):raise RuntimeError('tracking source replaced/truncated; refuse to mix sessions')
        self.identity=identity
        if self.first:
            self.first=False
            if not self.from_start:
                self.offset=s.st_size
                # A partly written pre-existing line must not be treated as a new frame.
                if self.offset:
                    with self.path.open('rb') as f:f.seek(self.offset-1);self.discard_partial=f.read(1)!=b'\n'
                else:self.discard_partial=False
            else:self.discard_partial=False
        with self.path.open('rb') as f:f.seek(self.offset);data=f.read(limit);self.offset+=len(data)
        self.pending+=data;parts=self.pending.split(b'\n');self.pending=parts.pop();rows=[]
        if len(self.pending)>4_000_000:raise RuntimeError('tracking line exceeds bounded buffer')
        for line in parts:
            if self.discard_partial:self.discard_partial=False;continue
            if not line.strip():continue
            try:
                r=json.loads(line)
                if not isinstance(r,dict):raise ValueError('object required')
                rows.append(r)
            except (ValueError,UnicodeDecodeError) as exc:self.errors.append(str(exc))
        return rows

def tracking_event(raw,sequence,mono,wall,ros):
    needed=('target_pose_m_rad','actual_positions_steps','feedback_rx_ns','uart_cycle_sequence','target_timestamp_ns')
    return dict(schema_version=1,stream='control_tracking',sequence=sequence,monotonic_ns=mono,wall_time_ns=wall,wall_time_unix_s=wall/1e9,ros_now_ns=ros,ros_header_ns=None,raw=raw,derived=dict(source_monotonic_ns=raw.get('ns'),source_control_stamp_ns=raw.get('target_timestamp_ns'),missing_fields=[k for k in needed if k not in raw],capture_delay_ns=None if raw.get('ns') is None else mono-raw['ns'],semantics='asynchronous tracking file availability, NOT control execution time',temperature_source='joint_feedback ROS payload; not synthesized from tracking'),unavailable=dict(device_sample_time='unavailable',device_tid='unavailable'))
