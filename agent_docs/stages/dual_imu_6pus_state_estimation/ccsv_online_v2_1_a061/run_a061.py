"""Run the A06.1 candidate against the unchanged independent-subscriber contract."""
import argparse
import csv
import json
import os
from collections import defaultdict
from pathlib import Path
import sys

sys.dont_write_bytecode = True
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "ccsv_online_v2_1_a06"))
import ros2_a06 as contract
from a06_metrics import descriptive, read_rows
BASE_AFFINITIES = contract.runtime_affinities


def affinities(count):
    locations = BASE_AFFINITIES(0)
    if os.environ.get("CCSV_A061_SINK_SMT") == "1":
        locations["sink"] = [4, 5]
    # Reserve the encoder core for all pinned architectures, including controls.
    loads = sorted(os.sched_getaffinity(0) - {0, 1, 2, 3, 4, 5, 6, 7})
    if not loads and count:
        raise RuntimeError("pinned comparison needs separate load CPU cores")
    return locations | {f"load{i}": loads for i in range(count)}


def analyze_stages(out):
    p = out / "report.json"
    if not p.exists():
        return
    report = json.loads(p.read_text())
    window = json.loads((out / "window.json").read_text())
    # Existing metrics own the authoritative measurement interval.
    received = read_rows(out / "received.jsonl")
    callbacks = read_rows(out / "callbacks.jsonl")
    with (out / "received.csv").open(newline="") as stream:
        columns = list(csv.DictReader(stream))
    reception = {row["receive_ns"]: row for row in received}
    if len(reception) != len(received):
        raise RuntimeError("subscriber receive timestamps repeated")
    raw = ("executor_ready_ns", "take_start_ns", "take_end_ns", "rmw_received_realtime_ns",
           "rmw_source_realtime_ns", "ros_clock_offset_ns", "tid")
    with (out / "received_with_transport.csv").open("x", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=[*columns[0], *raw])
        writer.writeheader()
        for row in columns:
            original = reception[int(row["receive_ns"])]
            writer.writerow(row | {k: original.get(k) for k in raw})
    by_role = defaultdict(lambda: defaultdict(list))
    unavailable = defaultdict(int)
    lo, hi = window["start_ns"], window["end_ns"]
    streams = [(row.get("side", "encoder"), row, row["start_ns"]) for row in callbacks
               if row["kind"] in ("imu_callback", "joint_callback")]
    streams += [("subscriber", row, row["receive_ns"]) for row in received]
    for role, row, cb in streams:
        if not lo <= cb < hi:
            continue
        ready, take, take_end = (row[key] for key in raw[:3])
        received_rt = row["rmw_received_realtime_ns"]
        received_mono = received_rt - row["ros_clock_offset_ns"]
        source_mono = row["rmw_source_realtime_ns"] - row["ros_clock_offset_ns"]
        state = by_role[role]
        state["callback_ready_to_take_ms"].append((take-ready)*1e-6)
        state["rmw_take_and_deserialize_ms"].append((take_end-take)*1e-6)
        state["take_to_callback_ms"].append((cb-take_end)*1e-6)
        if "lock_acquired_ns" in row:
            state["serialization_lock_wait_ms"].append((row["lock_acquired_ns"]-cb)*1e-6)
        if received_rt <= 0:
            unavailable[role] += 1
        else:
            state["publication_to_rmw_received_ms"].append((received_mono-source_mono)*1e-6)
            state["rmw_received_to_executor_ready_ms"].append((ready-received_mono)*1e-6)
            state["rmw_received_minus_take_start_ms"].append((received_mono-take)*1e-6)
    worker_chain = defaultdict(list)
    for row in callbacks:
        if not lo <= row["start_ns"] < hi:
            continue
        if row["kind"] == "encoder_worker":
            worker_chain["submit_to_worker_start_ms"].append((row["start_ns"]-row["dispatched_ns"])*1e-6)
        elif row["kind"] == "encoder_commit":
            worker_chain["worker_result_to_commit_ms"].append((row["start_ns"]-row["worker_end_ns"])*1e-6)
            worker_chain["joint_ingress_to_commit_ms"].append((row["end_ns"]-row["ready_ns"])*1e-6)
    health = json.loads((out / "node/ccsv_online_health.json").read_text())
    worker = health.get("encoder_worker")
    data = dict(architecture=os.environ["CCSV_A061_MODE"],
                python_switch_ms=float(os.environ.get("CCSV_A061_THREAD_SWITCH_MS", 5)),
                timing={role: {k: descriptive(v) for k, v in sorted(stages.items())} for role, stages in sorted(by_role.items())},
                rmw_received_timestamp_unavailable=dict(unavailable),
                encoder_worker_chain={k: descriptive(v) for k, v in worker_chain.items()},
                worker_health=worker, health=health, frozen_status=report["status"])
    (out / "transport_report.json").write_text(json.dumps(data, indent=2, allow_nan=False) + "\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--candidate", type=Path, default=HERE.parent / "ccsv_online_v2_1_rt")
    parser.add_argument("--mode", choices=("single", "multi", "process"), default="single")
    parser.add_argument("--profile", choices=contract.PROFILES, default="nominal")
    parser.add_argument("--seconds", type=int, default=60)
    parser.add_argument("--warmup", type=int, default=5)
    parser.add_argument("--load", type=int, default=0)
    parser.add_argument("--pin-runtime", action="store_true")
    parser.add_argument("--sink-smt", action="store_true", help="Let the pinned subscriber use both threads of its core")
    parser.add_argument("--role", choices=("source", "node", "sink", "load"))
    parser.add_argument("--token")
    args = parser.parse_args()
    args.candidate = args.candidate.resolve()

    if args.role:
        if not args.token or not args.out.is_dir() or os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST":
            parser.error("private local harness required")
        if affinity := os.environ.get("CCSV_A06_AFFINITY"):
            os.sched_setaffinity(0, {int(cpu) for cpu in affinity.split(",")})
        if args.role == "load":
            contract.load_worker()
            return 0
        if args.role == "source":
            return contract.source_worker(args)
        from runtime import node_worker, sink_worker
        return {"node": node_worker, "sink": sink_worker}[args.role](args, contract)

    if args.seconds < contract.POLICY["measurement_s"] or args.warmup < contract.POLICY["warmup_s"] or args.load < 0:
        parser.error("frozen warmup, duration and load constraints apply")
    if args.sink_smt and not args.pin_runtime:
        parser.error("--sink-smt requires --pin-runtime")
    os.environ["CCSV_A061_SINK_SMT"] = str(int(args.sink_smt))
    os.environ["CCSV_A061_MODE"] = args.mode
    os.environ["CCSV_A061_WORKER_PIN"] = str(int(args.pin_runtime))
    contract.runtime_affinities = affinities
    contract.__file__ = __file__
    status = contract.orchestrate(args)
    analyze_stages(args.out)
    return status


if __name__ == "__main__":
    raise SystemExit(main())
