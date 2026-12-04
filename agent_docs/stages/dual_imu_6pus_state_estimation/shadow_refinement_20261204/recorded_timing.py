"""Locate invalid query timestamps in the preserved online recording."""
from argparse import ArgumentParser
from collections import Counter
from pathlib import Path
import csv
import json

import numpy as np

from pus6_abe_shadow.record import rows, write_json


def inspect(recording, out):
    invalid = []
    count = Counter()
    epoch = None
    age = {'gyro_B': [], 'gyro_P': [], 'state': [], 'encoder_earliest': [], 'encoder_latest': []}
    for state in rows(recording/'states.jsonl'):
        t = state['query_ns']
        epoch = t if epoch is None else epoch
        a = state['branches']['A']
        count['queries'] += 1
        gyro = a['gyro_source_ns']
        local = {f'gyro_{side}': (t-gyro[side])*1.e-6 if side in gyro else None for side in ('B', 'P')}
        local['state'] = (t-a['state_ns'])*1.e-6 if a['state_ns'] is not None else None
        rx = a.get('encoder_rx_ns')
        local['encoder_earliest'] = (t-min(rx))*1.e-6 if rx else None
        local['encoder_latest'] = (t-max(rx))*1.e-6 if rx else None
        if state['common_valid']:
            for key in age:
                age[key].append(local[key])
            count['common'] += 1
        else:
            cause = ','.join(k for k,v in local.items() if k in ('gyro_B', 'gyro_P', 'state') and
                             (v is None or v < 0. or v > 25.))
            invalid.append(dict(time_s=(t-epoch)*1.e-9, query_ns=t, reason=a['reason'], causal_limit=cause,
                                **{f'{k}_ms': v for k,v in local.items()}))
            count['invalid_' + str(a['reason'])] += 1
    assert count['queries'] == count['common'] + len(invalid)
    health = json.loads((recording/'health.json').read_text())
    assert (health['queries'], health['common_valid']) == (count['queries'], count['common'])
    with (out/'invalid_queries.csv').open('x', newline='') as stream:
        fields = ['time_s', 'query_ns', 'reason', 'causal_limit', *(f'{k}_ms' for k in age)]
        w = csv.DictWriter(stream, fieldnames=fields)
        w.writeheader()
        w.writerows(invalid)
    write_json(out/'query_timing.json', dict(counts=dict(count), invalid=invalid,
               common_age_ms_p50_p95_p99={k:np.percentile(v, [50,95,99]) for k,v in age.items()},
               hardware_write_count=0))


if __name__ == '__main__':
    parser = ArgumentParser(description=__doc__)
    parser.add_argument('recording', type=Path)
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=False)
    inspect(args.recording, args.out)
