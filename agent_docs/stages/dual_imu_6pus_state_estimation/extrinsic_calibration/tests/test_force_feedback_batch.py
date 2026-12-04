"""Deterministic serial assembly tests; no ports or physical writes."""
import sys
from pathlib import Path
import pytest
ROOT = Path(__file__).resolve().parents[5]
sys.path.insert(0, str(ROOT/'bone_ws/src/pus6_motor_driver'))
from pus6_motor_driver.fake_bus import FakeBus
from pus6_motor_driver.j7_real_uart_adapter import J7UartAdapter, J7AdapterRxError, J7AdapterTimeout
from pus6_motor_driver.j7_six_axis_servo_transport import J7SixAxisServoTransport
from pus6_motor_driver.protocol import parse_frame, pack_write_register_cmd, unpack_status_response


class Clock:
    now = 0
    def ns(self): return self.now
    def sleep(self, seconds): self.now += round(seconds*1e9)


class Serial:
    hardware_write_count = 0
    def __init__(self, clock):
        self.clock=clock; self.device=FakeBus(); self.events=[]; self.rx=bytearray(); self.writes=[]
        self.behavior='normal'; self.reply={}; self.start=None
    def schedule(self, stamp, data):
        self.events.append((stamp, data)); self.events.sort(key=lambda item:item[0])
    @property
    def in_waiting(self):
        while self.events and self.events[0][0]<=self.clock.now:
            self.rx.extend(self.events.pop(0)[1])
        return len(self.rx)
    def read(self, n):
        data=bytes(self.rx[:n]); del self.rx[:n]; return data
    def wait_readable(self, timeout):
        end=self.clock.now+round(timeout*1e9)
        self.clock.now=max(self.clock.now, min(end,self.events[0][0])) if self.events else end
    def write(self, frame):
        p=parse_frame(frame); self.writes.append(frame); raw=self.device.request(frame)
        if p.command!=0x32 or p.register_addr!=0x27:
            self.rx.extend(raw); return len(frame)
        if p.motor_id==1: self.start=self.clock.now; self.reply={}
        self.reply[p.motor_id]=raw
        if self.behavior=='recorded':
            if p.motor_id==6:
                # Recorded 96-byte and 24-byte fragments: 4 complete + ID5
                # first16, then ID5 last4 + ID6; 6.336ms between host reads.
                self.schedule(self.clock.now+343_518, b''.join(self.reply[i] for i in range(1,5))+self.reply[5][:16])
                self.schedule(self.clock.now+6_679_445, self.reply[5][16:]+raw)
        elif self.behavior=='partial' and p.motor_id==6:
            self.schedule(self.clock.now, raw[:16])
        elif self.behavior=='missing' and p.motor_id==6: pass
        elif self.behavior=='late' and p.motor_id==6:
            self.schedule(self.start+21_000_000, raw)
        elif self.behavior=='bad_checksum' and p.motor_id==6:
            self.schedule(self.clock.now,raw[:-1]+bytes([raw[-1]^1]))
        elif self.behavior=='wrong_id' and p.motor_id==6:
            self.schedule(self.clock.now,self.device.request(pack_write_register_cmd(1,0x27,[1])))
        elif self.behavior=='wrong_register' and p.motor_id==6:
            self.schedule(self.clock.now,self.device.request(pack_write_register_cmd(6,0x29,[1000])))
        elif self.behavior=='delayed' and p.motor_id in (5,6):
            self.schedule(self.clock.now+7_000_000, raw)
        elif self.behavior=='fragmented':
            if p.motor_id==6:
                stream=b''.join(self.reply[i] for i in range(1,7))
                self.schedule(self.clock.now,stream[:1])
                self.schedule(self.clock.now+5_000_000,stream[1:77])
                self.schedule(self.clock.now+9_000_000,stream[77:])
        else: self.schedule(self.clock.now,raw)
        return len(frame)


def setup():
    clock=Clock(); serial=Serial(clock)
    adapter=J7UartAdapter(serial,clock_ns=clock.ns,sleep_fn=clock.sleep,min_frame_interval_s=.0006)
    writer=J7SixAxisServoTransport(adapter,clock_ns=clock.ns,sleep_fn=clock.sleep,
        cycle_rate_hz=50,min_frame_interval_s=.0006,rx_drain_budget_s=.004)
    writer.configure_force_mode(0)
    return clock,serial,adapter,writer


@pytest.mark.parametrize('behavior',['normal','delayed','fragmented','recorded'])
def test_complete_batches_and_actual_read_completion_timestamps(behavior):
    clock,serial,adapter,writer=setup(); serial.behavior=behavior
    for cycle in range(4):
        start=clock.now
        audit=writer.send_force_cycle([cycle]*6,cycle_id=cycle)
        assert set(audit.feedbacks)==set(range(1,7))
        assert set(audit.feedback_rx_done_ns)==set(range(1,7))
        assert all(start<=stamp<=start+20_000_000 for stamp in audit.feedback_rx_done_ns.values())
        assert audit.feedbacks=={i:unpack_status_response(serial.reply[i]) for i in range(1,7)}
        assert not audit.deadline_miss
        if behavior in ('delayed','recorded','fragmented'):
            assert audit.motion_drain_wall_ns>4_000_000
        assert adapter.rx_owner.partial_bytes==0
        clock.sleep(.020)
    force_writes=[parse_frame(f) for f in serial.writes if parse_frame(f).command==0x32 and parse_frame(f).register_addr==0x27]
    assert [p.motor_id for p in force_writes]==list(range(1,7))*4
    assert writer.rx_drain_budget_s==.004 and serial.hardware_write_count==0


@pytest.mark.parametrize('behavior',['partial','missing','late','bad_checksum','wrong_id','wrong_register'])
def test_failure_latches_no_next_batch_no_stale_reuse(behavior):
    clock,serial,adapter,writer=setup(); serial.behavior=behavior
    with pytest.raises((J7AdapterRxError,J7AdapterTimeout)):
        writer.send_force_cycle([0]*6,cycle_id=0)
    assert writer.stopped
    assert adapter.last_force_feedback_batch['error']
    count=len(serial.writes)
    clock.sleep(.030)
    with pytest.raises(Exception):writer.send_force_cycle([0]*6,cycle_id=1)
    with pytest.raises(J7AdapterRxError):adapter.begin_force_feedback_batch(1)
    assert len(serial.writes)==count
    if behavior=='partial':assert adapter.rx_owner.partial_bytes==16


def test_residual_partial_before_batch_blocks_tx():
    _,serial,adapter,writer=setup()
    serial.rx.extend(b'\xaa')
    # Feed a real frame header prefix, using the actual response bytes.
    serial.rx.clear(); serial.rx.extend(serial.device.request(pack_write_register_cmd(1,0x27,[0]))[:4])
    count=len(serial.writes)
    with pytest.raises(J7AdapterRxError):writer.send_force_cycle([0]*6,cycle_id=0)
    assert len(serial.writes)==count


def test_recorded_failure_bytes_reassemble_without_overwriting_raw_data():
    import json
    source=ROOT/'results/dual_imu_6pus_state_estimation/extrinsic_calibration/static_quantized_20261127_215956/control/serial_bytes.jsonl'
    records=[json.loads(line) for line in source.read_text().splitlines()]
    first=next(i for i in range(len(records)-1,-1,-1)
               if records[i]['direction']=='RX' and len(bytes.fromhex(records[i]['raw_hex']))==96)
    second=next(i for i in range(first+1,len(records)) if records[i]['direction']=='RX')
    chunks=[bytes.fromhex(records[i]['raw_hex']) for i in (first,second)]
    assert list(map(len,chunks))==[96,24]
    clock,serial,adapter,writer=setup()
    adapter.begin_force_feedback_batch(353)
    for i in range(1,7):adapter.write(pack_write_register_cmd(i,0x27,[0]))
    serial.events.clear(); serial.rx.clear()
    start=clock.now
    serial.schedule(start,chunks[0]);serial.schedule(start+records[second]['ns']-records[first]['ns'],chunks[1])
    feedback,stamps=adapter.collect_force_feedback_batch(deadline_ns=start+17_000_000,wait_slice_s=.004)
    assert set(feedback)==set(range(1,7))
    assert stamps[5]-stamps[1]==6_335_927 and stamps[6]==stamps[5]
    assert feedback[5].error_code==feedback[6].error_code==0
