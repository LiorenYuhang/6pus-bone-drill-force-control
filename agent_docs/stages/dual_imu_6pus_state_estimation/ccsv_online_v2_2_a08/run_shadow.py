"""Launch only the A08 read-only processes and collect optional control timing."""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

sys.dont_write_bytecode = True
HERE = Path(__file__).resolve().parent
from protocol import BASE, ENCODER, PLATFORM, STATE

TOPICS = {"base_topic": BASE, "platform_topic": PLATFORM, "encoder_topic": ENCODER, "state_topic": STATE}


def proc_record(pid, name, phase):
    base = Path("/proc") / str(pid)
    try:
        fields = (base/"stat").read_text().rsplit(")", 1)[-1].split()
        status = (base/"status").read_text().splitlines()
        cpu = int(fields[11])+int(fields[12])
        switches = {line.split(":", 1)[0]: int(line.split(":", 1)[1]) for line in status
                    if line.startswith(("voluntary_ctxt_switches:", "nonvoluntary_ctxt_switches:"))}
        try:
            run_ns, wait_ns, slices = map(int, (base/"schedstat").read_text().split())
        except (FileNotFoundError, PermissionError, ValueError):
            run_ns = wait_ns = slices = None
        return dict(role=name, pid=pid, phase=phase, ns=time.monotonic_ns(),
                    process_start_ticks=int(fields[19]), cpu_ticks=cpu, runqueue_wait_ns=wait_ns,
                    main_thread_runtime_ns=run_ns, scheduling_slices=slices, **switches)
    except (FileNotFoundError, ProcessLookupError, PermissionError):
        return dict(role=name, pid=pid, phase=phase, ns=time.monotonic_ns(), unavailable=True)


def save(path, obj):
    with path.open("x") as f:
        json.dump(obj, f, indent=2, ensure_ascii=False, allow_nan=False)
        f.write("\n")


def inspect_graph():
    import rclpy
    from protocol import BASE, ENCODER, PLATFORM, STATE
    from shadow import publisher_graph
    rclpy.init(args=[])
    node = rclpy.create_node("ccsv_a08_discover", enable_rosout=False, start_parameter_services=False)
    try:
        deadline = time.monotonic()+2
        while time.monotonic()<deadline:
            rclpy.spin_once(node, timeout_sec=.15)
        print(json.dumps(publisher_graph(node, argparse.Namespace(**TOPICS)), indent=2))
    finally:
        node.destroy_node()
        rclpy.shutdown()


def wait_stop(child):
    if child.poll() is None:
        child.send_signal(signal.SIGINT)
    try:
        return child.wait(timeout=15)
    except subprocess.TimeoutExpired:
        child.terminate()
        return child.wait(timeout=5)


def run(args):
    import yaml
    sys.path.insert(0, str(HERE.parent/"ccsv_online_v2_1_a072"))
    import bootstrap_v2
    calibration = args.calibration or bootstrap_v2.DEFAULT_CALIBRATION
    geometry = args.geometry or bootstrap_v2.DEFAULT_GEOMETRY
    topics = {key: getattr(args, key) for key in TOPICS}
    if args.source == "hardware" and topics != TOPICS:
        raise ValueError("hardware runs use only the reviewed input/output topics")
    if args.source == "mock" and (os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST"
                                  or topics == TOPICS):
        raise ValueError("mock requires private topics and LOCALHOST discovery")
    cpus = {k: v for k, v in (("estimator", args.estimator_cpu), ("observer", args.observer_cpu)) if v is not None}
    if not set(cpus.values()).issubset(os.sched_getaffinity(0)):
        raise ValueError("requested CPU outside the available affinity")
    control = {name: int(pid) for name, pid in (item.split("=", 1) for item in args.control_pid)}
    # Never change the priority, affinity, or lifecycle of an existing controller.
    args.out.mkdir(parents=True, exist_ok=False)
    args.out = args.out.resolve()
    with (args.out/"process.jsonl").open("x", buffering=1) as proc:
        def sample(pids, phase):
            for name, pid in pids.items():
                proc.write(json.dumps(proc_record(pid, name, phase), allow_nan=False)+"\n")

        children, logs, status = {}, {}, {}
        baseline_start = time.monotonic_ns()
        if control or args.control_trace:
            baseline_end = baseline_start + int(args.baseline_seconds*1e9)
            while time.monotonic_ns() < baseline_end:
                sample(control, "baseline")
                time.sleep(.25)
        else:
            baseline_end = baseline_start
        save(args.out/"session.json", dict(scenario=args.scenario, source=args.source, seconds=args.seconds,
             warmup_s=args.warmup, calibration=str(calibration), geometry=str(geometry),
             actuator=yaml.safe_load(geometry.read_text())["actuator"], topics=topics,
             baseline_start_ns=baseline_start, baseline_end_ns=baseline_end,
             control_pid=control, control_trace=str(args.control_trace) if args.control_trace else None,
             shadow_cpu=cpus, host=os.uname().nodename))
        print(f"A08 {args.scenario}: starting Shadow and independent observer for {args.seconds} s", flush=True)
        common = ["--source", args.source, "--seconds", str(args.seconds), "--warmup", str(args.warmup),
                  "--calibration", str(calibration), "--geometry", str(geometry)]
        for key, topic in topics.items():
            common.extend(("--"+key.replace("_", "-"), topic))
        env = os.environ.copy()
        env.update(PYTHONDONTWRITEBYTECODE="1", OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1", MKL_NUM_THREADS="1")
        try:
            for role in ("estimator", "observer"):
                logs[role] = (args.out/(role+".log")).open("x")
                cmd = [sys.executable, str(HERE/"shadow.py"), "--role", role,
                       "--out", str(args.out/role), *common]
                if role in cpus:
                    cmd = ["taskset", "-c", str(cpus[role]), *cmd]
                children[role] = subprocess.Popen(cmd, env=env, stdout=logs[role], stderr=subprocess.STDOUT)
            expires = time.monotonic() + args.seconds + args.warmup + 20
            announced = False
            while children["observer"].poll() is None:
                if children["estimator"].poll() is not None:
                    raise RuntimeError("Shadow estimator exited before the observation window ended")
                if time.monotonic() > expires:
                    raise RuntimeError("Observer exceeded its bounded run duration")
                if not announced and (args.out/"observer/graph.jsonl").exists():
                    announced = True
                    print(f"A08 measurement active: {args.scenario}, {args.seconds} seconds", flush=True)
                sample(control | {"shadow_"+role: p.pid for role,p in children.items()}, "shadow")
                time.sleep(.25)
        finally:
            for role, child in reversed(tuple(children.items())):
                status[role] = wait_stop(child)
                logs[role].close()
            save(args.out/"exit.json", status)
    if any(rc != 0 for rc in status.values()):
        raise RuntimeError(f"Shadow process error {status}; inspect {args.out}")
    from analyze import analyze
    report = analyze(args.out, args.out/"analysis", args.control_trace)
    print(json.dumps({k: report[k] for k in ("cycles", "paired_prediction", "evidence")}, ensure_ascii=False), flush=True)
    return int(report["evidence"]=="LIVE_INPUT_UNVERIFIED")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--inspect", action="store_true", help="Inspect only, with the current ROS discovery settings")
    p.add_argument("--source", choices=("hardware", "mock"), default="hardware")
    p.add_argument("--scenario", choices=("static", "disturbance", "fault"))
    p.add_argument("--out", type=Path)
    p.add_argument("--seconds", type=int, default=60)
    p.add_argument("--warmup", type=float, default=5)
    p.add_argument("--baseline-seconds", type=float, default=15)
    p.add_argument("--control-pid", action="append", default=[], metavar="NAME=PID")
    p.add_argument("--control-trace", type=Path, help="Existing same-host child_perf_cycles.jsonl or existing tracking JSONL")
    p.add_argument("--estimator-cpu", type=int)
    p.add_argument("--observer-cpu", type=int)
    p.add_argument("--calibration", type=Path)
    p.add_argument("--geometry", type=Path)
    for key, value in TOPICS.items():
        p.add_argument("--"+key.replace("_", "-"), default=value)
    args = p.parse_args()
    if args.inspect:
        inspect_graph()
        return 0
    if args.out is None or args.scenario is None or args.seconds <= 0 or min(args.warmup,args.baseline_seconds)<0:
        p.error("session needs --out, --scenario and positive duration")
    if args.scenario=="fault" and args.source!="mock":
        p.error("fault injection is limited to the software fixture")
    return run(args)


if __name__ == "__main__":
    raise SystemExit(main())
