"""Run the read-only A08.1 capture alongside an already running Force system."""
import argparse
from contextlib import ExitStack
import json
from pathlib import Path
import os
import subprocess
import sys
import time

HERE = Path(__file__).resolve().parent
A08 = HERE.with_name("ccsv_online_v2_2_a08")
sys.path[:0] = [str(A08), str(HERE.with_name("ccsv_online_v2_1_a072"))]
from run_shadow import TOPICS, save, wait_stop
from bootstrap_v2 import DEFAULT_CALIBRATION, DEFAULT_GEOMETRY

import yaml


def off_window(seconds):
    start = time.monotonic_ns()
    time.sleep(seconds)
    return [start, time.monotonic_ns()]


def run(args):
    topics = {key: getattr(args, key) for key in TOPICS}
    if args.source == "hardware" and topics != TOPICS:
        raise ValueError("hardware capture uses the existing A08 topic names")
    if args.source == "mock" and (os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST"
                                  or any(topics[k] == TOPICS[k] for k in topics)):
        raise ValueError("mock requires LOCALHOST discovery and private topic names")
    if args.force_trace is not None and not args.force_trace.is_file():
        raise FileNotFoundError(args.force_trace)
    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=False)
    trace = args.force_trace.resolve() if args.force_trace else None
    print(f"A08.1 {args.scenario}: recording Shadow-OFF Force timing window", flush=True)
    before = off_window(args.off_seconds)
    opts = ["--source", args.source, "--seconds", str(args.seconds), "--warmup", str(args.warmup)]
    for key, topic in topics.items():
        opts.extend(("--" + key.replace("_", "-"), topic))
    commands = {
        "observer": [str(HERE / "capture.py")],
        "estimator": [str(A08 / "shadow.py"), "--role", "estimator"],
    }
    children = {}
    status = {}
    with ExitStack() as files:
        try:
            for role, command in commands.items():
                log = files.enter_context((out / f"{role}.log").open("x"))
                children[role] = subprocess.Popen(
                    [sys.executable, *command, *opts, "--out", str(out / role)],
                    stdout=log, stderr=subprocess.STDOUT)
            deadline = time.monotonic() + args.warmup + args.seconds + 15
            announced = False
            while children["observer"].poll() is None:
                if children["estimator"].poll() is not None:
                    raise RuntimeError("estimator exited before the observer; see estimator.log")
                if time.monotonic() > deadline:
                    raise TimeoutError("observation window exceeded its expected duration")
                if not announced and (out / "observer/graph.jsonl").exists():
                    print("A08.1 measurement active", flush=True)
                    announced = True
                time.sleep(.05)
        finally:
            for role, child in reversed(tuple(children.items())):
                status[role] = wait_stop(child)
            save(out / "exit.json", status)
    if any(status.values()):
        raise RuntimeError(f"capture exited with {status}; see {out}")
    print("A08.1 recording post-run Shadow-OFF Force timing window", flush=True)
    after = off_window(args.off_seconds)
    save(out / "session.json", dict(
        scenario=args.scenario, source=args.source, host=os.uname().nodename,
        force_trace=str(trace) if trace else None, off_before_ns=before, off_after_ns=after,
        calibration=str(DEFAULT_CALIBRATION), geometry=str(DEFAULT_GEOMETRY),
        actuator=yaml.safe_load(DEFAULT_GEOMETRY.read_text())["actuator"], topics=topics))
    from analyze_a081 import analyze
    report = analyze(out, out / "analysis", trace)
    print(json.dumps(dict(force_status=report["force"]["status"], raw_imu=report["raw_imu"],
                          predictions={name: {
                              key: report[name]["prediction"][key]
                              for key in ("status", "common_axes", "coverage")}
                              for name in ("independent_50hz", "snapshot_at_receipt", "force_cycle_start")})),
          flush=True)
    inputs_missing = (not all(report["raw_imu"].values()) or
                      not report["snapshot_at_receipt"]["availability"]["cycles"] or
                      not report["snapshot_at_receipt"]["prediction"]["recorded_nonfaulted_axes"])
    return 2 if inputs_missing or (trace and report["force"]["status"] == "UNAVAILABLE") else 0


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--source", choices=("hardware", "mock"), default="hardware")
    p.add_argument("--scenario", choices=("static", "disturbance"), required=True)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--force-trace", type=Path,
                   help="Existing same-host Force tracking.jsonl or child_perf_cycles.jsonl")
    p.add_argument("--seconds", type=int, default=60)
    p.add_argument("--warmup", type=float, default=5)
    p.add_argument("--off-seconds", type=float, default=15)
    for key, topic in TOPICS.items():
        p.add_argument("--" + key.replace("_", "-"), default=topic)
    args = p.parse_args()
    if args.seconds <= 0 or min(args.warmup, args.off_seconds) < 0:
        p.error("capture duration must be positive; warmup/OFF windows cannot be negative")
    raise SystemExit(run(args))
