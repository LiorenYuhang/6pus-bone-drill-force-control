"""Measure archived-input DDS test timing and verify no feedback fields changed."""
from argparse import ArgumentParser
import csv
from pathlib import Path

import numpy as np

from pus6_abe_shadow.core import METHODS
from pus6_abe_shadow.record import rows, write_json
from evaluate_formal_disturbance import read_json
from regression import describe


def percentiles(ns):
    return np.percentile(np.asarray(ns)*1e-6,[50,95,99],axis=0)


def run(root):
    probe=read_json(root/'dds_bridge/dds_probe.json')
    health=read_json(root/'dds_shadow/health.json')
    sent={r['seq']:r for r in probe['sent']}
    events=list(rows(root/'dds_shadow/events.jsonl'))
    accepted=[r['data'] for r in events if r['kind']=='joint']
    actual={row['uart_cycle_sequence']:row for row in accepted}
    for cycle,row in actual.items():
        original=sent[cycle]
        assert row['per_axis_rx_done_monotonic_ns']==original['rx_ns']
        assert row['actual_positions_steps']==original['raw_steps']
        assert row['fault_codes']==original['fault_codes']
        assert row['force_valid']==original['force_valid']
    assert len(actual)==len(accepted)
    assert any(r['kind']=='feedback_fault' for r in events)
    start=probe['sent'][0]['published_call_ns']
    finish=probe['sent'][-1]['published_call_ns']
    msg=describe(accepted,'now_ns','per_axis_rx_done_monotonic_ns','uart_cycle_sequence')
    msg['source_to_shadow_callback_ms_p50_p95_p99']=percentiles(
        [v['now_ns']-sent[k]['published_call_ns'] for k,v in actual.items()])
    msg['sent_not_seen_cycles']=sorted(set(sent)-set(actual))
    msg['archived_cadence_sent_hz']=(len(sent)-1)*1e9/(finish-start)
    valid_states=[]
    queries=0
    for state in rows(root/'dds_shadow/states.jsonl'):
        if not start<=state['query_ns']<=finish:
            continue
        queries+=1
        if state['common_valid']:
            valid_states.append(state)
    shared=[r['query_ns'] for r in valid_states]
    scores={}
    for name in METHODS:
        t=[r['branches'][name] for r in valid_states]
        scores[name]=dict(state_age_ms_p50_p95_p99=percentiles([a['state_age_ns'] for a in t]),
            anchor_age_ms_p50_p95_p99=percentiles([q-a['anchor_ns'] for q,a in zip(shared,t)]),
            oldest_axis_age_ms_p50_p95_p99=percentiles([q-min(a['encoder_rx_ns']) for q,a in zip(shared,t)]))
    assert health['counts']['joint']==len(actual)
    assert health['counts']['joint_unverified_force_publisher']>=1
    write_json(root/'dds_timing.json',dict(hardware_write_count=0,feedback=msg,queries_during_bridge_send=queries,
        common_valid=len(shared),coverage=len(shared)/queries,branches=scores,terminal_fault=health['force_transport_fault'],
        archived_fields_unchanged=True))
    with (root/'timing_comparison.csv').open('w',newline='') as stream:
        w=csv.writer(stream)
        w.writerow(('evidence','stream','batches','Hz','cycle_gaps','oldest_arrival_age_p95_ms','axis_span_p95_ms'))
        w.writerow(['NUC13 DDS archived-input replay','Shadow callbacks',msg['batches'],msg['frequency_hz'],
            msg['cycle_gaps'],msg['oldest_age_ms_p50_p95_p99'][1],msg['axis_span_ms_p50_p95_p99'][1]])
        for name,h in read_json(root/'history.json')['history'].items():
            for field in ('original_hardware_child','original_hardware_bridge_tail'):
                if t:=h[field]:
                    w.writerow([field,name,t['batches'],t['frequency_hz'],t['cycle_gaps'],
                               t['oldest_age_ms_p50_p95_p99'][1],t['axis_span_ms_p50_p95_p99'][1]])


if __name__=='__main__':
    parser=ArgumentParser(description=__doc__)
    parser.add_argument('results',type=Path)
    run(parser.parse_args().results)
