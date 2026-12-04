"""JSONL shared by live Shadow, synthetic DDS tests, and archive replay."""
from pathlib import Path
import json

import numpy as np


def json_default(value):
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.generic):
        return value.item()
    raise TypeError(f'Cannot serialize {type(value).__name__}')


def finite_json(value):
    if isinstance(value, (np.ndarray,np.generic)):
        return finite_json(value.tolist())
    if isinstance(value, dict):
        return {k:finite_json(v) for k,v in value.items()}
    if isinstance(value, (tuple,list)):
        return [finite_json(x) for x in value]
    if isinstance(value, float) and not np.isfinite(value):
        return None
    return value


def encode(row):
    try:
        return json.dumps(row,default=json_default,separators=(',',':'),allow_nan=False)
    except ValueError:
        # ROS messages can carry NaN for missing fields. Preserve this in JSON
        # as null without preventing the remaining channels from being recorded.
        return json.dumps(finite_json(row),separators=(',',':'),allow_nan=False)


def write_json(path, data):
    path.write_text(json.dumps(data,default=json_default,indent=2,allow_nan=False)+'\n')


def rows(path):
    with path.open() as stream:
        for line in stream:
            yield json.loads(line)


class Recording:
    def __init__(self, out, metadata):
        self.out=Path(out)
        self.out.mkdir(parents=True,exist_ok=False)
        write_json(self.out/'metadata.json',metadata)
        self.events=(self.out/'events.jsonl').open('w',buffering=262144)
        self.states=(self.out/'states.jsonl').open('w',buffering=262144)

    def event(self, kind, row):
        self.events.write(encode(dict(kind=kind,data=row))+'\n')

    def state(self, row):
        self.states.write(encode(row)+'\n')

    def close(self):
        self.events.close()
        self.states.close()
