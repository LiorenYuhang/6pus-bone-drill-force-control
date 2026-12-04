"""Replay recorded feedback through TimedJointFeedback and check frozen output parity."""
from argparse import ArgumentParser
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
from pus6_msgs.msg import TimedJointFeedback

from pus6_abe_shadow.core import METHODS, Shadow, load_frozen_models
from pus6_abe_shadow.feedback_input import unpack_feedback
from pus6_abe_shadow.record import rows, write_json
from evaluate_formal_disturbance import read_json

ROOT=Path(__file__).resolve().parents[4]
ARCH=ROOT/'results/dual_imu_6pus_state_estimation/abe_shadow_20261204/archives'


def describe(events, stamp_key, rx_key, seq_key):
    t=np.asarray([r[stamp_key] for r in events],dtype=np.int64)
    rx=np.asarray([r[rx_key] for r in events],dtype=np.int64)
    seq=np.asarray([r[seq_key] for r in events],dtype=np.int64)
    return dict(batches=len(t),frequency_hz=(len(t)-1)*1e9/(t[-1]-t[0]),
        cycle_gaps=int(np.maximum(np.diff(seq)-1,0).sum()),
        interval_ms_p50_p95_p99=np.percentile(np.diff(t)*1e-6,[50,95,99]),
        oldest_age_ms_p50_p95_p99=np.percentile((t-rx.min(1))*1e-6,[50,95,99]),
        newest_age_ms_p50_p95_p99=np.percentile((t-rx.max(1))*1e-6,[50,95,99]),
        axis_span_ms_p50_p95_p99=np.percentile(np.ptp(rx,axis=1)*1e-6,[50,95,99]))


def as_wire(row, track):
    msg=TimedJointFeedback()
    msg.source=msg.SOURCE_HARDWARE
    msg.uart_cycle_sequence=row['uart_cycle_sequence']
    msg.raw_steps=row['actual_positions_steps']
    msg.per_axis_rx_done_monotonic_ns=row['per_axis_rx_done_monotonic_ns']
    msg.fault_codes=row['fault_codes']
    msg.positions_meters=[.05+(q-1000)*.000025 for q in msg.raw_steps]
    if track is not None:
        assert track['actual_positions_steps']==list(msg.raw_steps)
        assert track['feedback_rx_ns']==list(msg.per_axis_rx_done_monotonic_ns)
        assert track['fault_codes']==list(msg.fault_codes)
        msg.force_valid=track['force_valid']
    return unpack_feedback(msg,row['now_ns'],0)


def process(folder):
    meta=read_json(folder/'metadata.json')
    original=Path(meta['recording'])
    tracking={r['uart_cycle_sequence']:r for r in rows(original/'tracking.jsonl')}
    telemetry=list(rows(original/'bridge_feedback_pipeline.jsonl'))
    event_source=iter(rows(folder/'events.jsonl'))
    pending=next(event_source,None)
    compare_fields=('r_bp','r_wp','p_bp_m','v_bp_m_s','state_covariance')
    first=next(rows(folder/'states.jsonl'))
    engine=Shadow(meta['calibration'],meta['geometry'],first['base_reference_q'],first['platform_reference_q'])
    counts=dict(queries=0,common_valid=0,wire_verified_batches=0,exact_joint_anchors=0)
    absolute={name:{field:0. for field in compare_fields} for name in METHODS}
    for old in rows(folder/'states.jsonl'):
        q=old['query_ns']
        while pending is not None:
            kind,row=pending['kind'],pending['data']
            t=row['now_ns'] if kind=='joint' else row['receipt_ns']
            if t>q:
                break
            if kind=='joint':
                track=tracking.get(row['uart_cycle_sequence'])
                row=as_wire(row,track)
                counts['wire_verified_batches']+=int(track is not None)
            engine.event(kind,row)
            pending=next(event_source,None)
        new=engine.snapshot(q,record_covariance=True)
        assert new['common_valid']==old['common_valid']
        counts['queries']+=1
        counts['common_valid']+=new['common_valid']
        if new['common_valid']:
            assert len({r['anchor_cycle'] for r in new['branches'].values()})==1
            counts['exact_joint_anchors']+=1
        for name in METHODS:
            a,b=old['branches'][name],new['branches'][name]
            assert a['valid']==b['valid'] and a['anchor_cycle']==b['anchor_cycle']
            if a['valid']:
                assert a['anchor_ns']==b['anchor_ns']
                assert a['encoder_rx_ns']==list(b['encoder_rx_ns'])
                for key in compare_fields:
                    y,x=np.asarray(a[key]),np.asarray(b[key])
                    np.testing.assert_allclose(x,y,rtol=1e-12,atol=1e-14)
                    absolute[name][key]=max(absolute[name][key],float(np.max(abs(x-y))))
    if len(telemetry)>1:
        # The bridge only retains its last 300 published batches in production.
        bridged=[r | {'rx_ns':tracking[r['cycle_seq']]['feedback_rx_ns']} for r in telemetry
                 if r['status']=='published' and r['cycle_seq'] in tracking]
        bridge=describe(bridged,'t_bridge_recv_ns','rx_ns','cycle_seq')
    else:
        bridge=None
    return dict(counts,maximum_absolute_delta=absolute,
        original_hardware_child=describe(list(tracking.values()),'ns','feedback_rx_ns','uart_cycle_sequence'),
        original_hardware_bridge_tail=bridge,
        bridge_timing_semantics='Bridge IPC receive before DDS publication, not a subscriber arrival timestamp')


def run(out,workers):
    load_frozen_models(ROOT)
    folders=sorted(p.parent for p in ARCH.glob('*/metadata.json'))
    with ProcessPoolExecutor(max_workers=workers) as pool:
        work={p.name:pool.submit(process,p) for p in folders}
        cases={k:job.result() for k,job in work.items()}
    write_json(out,dict(hardware_write_count=0,history=cases))


if __name__=='__main__':
    parser=ArgumentParser(description=__doc__)
    parser.add_argument('--out',required=True,type=Path)
    parser.add_argument('--workers',type=int,default=4)
    args=parser.parse_args()
    run(args.out,args.workers)
