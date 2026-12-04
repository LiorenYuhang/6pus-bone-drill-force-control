"""Match successful native RMW events to Python callbacks by source timestamp."""
import argparse
from collections import Counter, defaultdict
import csv
import json
from pathlib import Path
import re
import subprocess
import sys

sys.dont_write_bytecode = True
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "ccsv_online_v2_acceptance"))
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "ccsv_online_v2_1_a06"))
from a06_metrics import descriptive, read_rows

STAMP = re.compile(r"^\[(\d+)\.(\d{9})\]")
TID = re.compile(r"\bvtid = (\d+)")
PUBLICATION = re.compile(r"\btimestamp = (\d+)")
TAKE = re.compile(r"source_timestamp = (\d+), taken = 1")


def trace_index(path):
    takes, publishes = defaultdict(list), defaultdict(list)
    counts = Counter()
    with subprocess.Popen(["babeltrace", "--clock-seconds", str(path)],
                          stdout=subprocess.PIPE, text=True) as decoder:
        for line in decoder.stdout:
            match = STAMP.match(line)
            if match is None or "ros2:" not in line:
                continue
            event = line.split("ros2:", 1)[1].split(":", 1)[0]
            counts[event] += 1
            ns = int(match[1]) * 1_000_000_000 + int(match[2])
            if event == "rmw_take" and (src := TAKE.search(line)) and int(src[1]):
                takes[int(TID.search(line)[1]), int(src[1])].append(ns)
            if event == "rmw_publish" and (pub := PUBLICATION.search(line)):
                publishes[int(pub[1])].append(ns)
        if decoder.wait():
            raise RuntimeError("native trace decode failed")
    return takes, publishes, counts


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path, help="Directory containing runtime/ and trace/")
    args = parser.parse_args()
    raw = args.run / "runtime"
    window = json.loads((raw / "window.json").read_text())
    lo, hi = window["start_ns"], window["end_ns"]
    takes, pubs, counts = trace_index(args.run / "trace")
    rows = [("subscriber", row["receive_ns"], row) for row in read_rows(raw / "received.jsonl")]
    rows += [(row.get("side", "encoder"), row["start_ns"], row) for row in read_rows(raw / "callbacks.jsonl")
             if row["kind"] in ("imu_callback", "joint_callback")]
    records, expected = [], Counter()
    for role, callback, row in rows:
        if not lo <= callback < hi:
            continue
        expected[role] += 1
        pub_id = row["rmw_source_realtime_ns"]
        taken = takes[row["tid"], pub_id]
        published = pubs[pub_id]
        if len(taken) != 1 or len(published) != 1:
            continue
        offset = row["ros_clock_offset_ns"]
        begin, end = (row[f"take_{p}_ns"] + offset for p in ("start", "end"))
        receive = row["rmw_received_realtime_ns"]
        records.append(dict(channel=role, callback_ns=callback, trace_pub_ns=published[0], trace_take_ns=taken[0],
                            rmw_received_ns=receive,
                            outside_python_take_bracket_ms=max(begin-taken[0], taken[0]-end, 0)*1e-6,
                            rmw_publish_to_receive_ms=(receive-published[0])*1e-6,
                            receive_to_native_take_ms=(taken[0]-receive)*1e-6,
                            native_take_to_callback_ms=(callback+offset-taken[0])*1e-6))
    with (args.run / "native_take_join.csv").open("x", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=records[0])
        writer.writeheader()
        writer.writerows(records)
    report = dict(events=counts, channels={})
    for role, count in expected.items():
        group = [row for row in records if row["channel"] == role]
        report["channels"][role] = dict(expected=count, joined=len(group), traces={
            key: descriptive([row[key] for row in group]) for key in records[0] if key.endswith("_ms")})
    (args.run / "native_take_join.json").write_text(json.dumps(report, indent=2) + "\n")


if __name__ == "__main__":
    main()
