"""Run the existing Real-1 Step 1 with measured Shadow OFF/ON/OFF."""
import argparse
from contextlib import ExitStack
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

from a082_slot import ACTIVE_START, OFF_BEFORE, OFF_AFTER, PHASE, SnapshotSlot, STARTING

HERE = Path(__file__).resolve().parent
A08 = HERE.with_name("ccsv_online_v2_2_a08")
sys.path.insert(0, str(A08))
from run_shadow import save, wait_stop


def force_environment(slot_path):
    paths = [str(HERE/"overlay"), str(HERE), str(A08)]
    paths.extend(filter(None, os.environ.get("PYTHONPATH", "").split(os.pathsep)))
    return dict(os.environ, PUS6_A082_SLOT=str(slot_path), PYTHONPATH=os.pathsep.join(paths))


def observe_for(proc, seconds):
    end = time.monotonic()+seconds
    while time.monotonic() < end:
        if proc.poll() is not None:
            raise RuntimeError("Force exited before the observation phase ended")
        time.sleep(.04)


def run(args):
    from check_graph import inspect
    graph = inspect()
    if any(pubs for pubs in graph["publishers"].values()):
        raise RuntimeError("the original Real-1 entry requires sole ownership of its DAQ topics")
    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=False)
    slot_path = out/"shadow.slot"
    slot = SnapshotSlot(slot_path, create=True)
    env = force_environment(slot_path)
    command = [sys.executable, str(HERE/"force_entry.py"), "--transport", "real-hardware",
               "--duration", "30", "--baseline-seconds", str(args.real1_baseline_seconds), "--out", str(out/"force"),
               "--authorize-real-hardware", "--operator-ack", args.operator_ack,
               "--non-interactive-confirmed"]
    save(out/"plan.json", dict(graph=graph, source="hardware", on_seconds=args.seconds,
                               off_seconds=args.off_seconds, off_after_seconds=args.off_after_seconds,
                               warmup_seconds=args.warmup_seconds, pre_off_seconds=args.pre_off_seconds,
                               real1_baseline_seconds=args.real1_baseline_seconds, real1_duration_seconds=30,
                               non_interactive_confirmed=True))
    force = None
    children = {}
    try:
        # Delegate authorization and preflight to the original Real-1 entry.
        force = subprocess.Popen(command, env=env)
        while not slot.get(ACTIVE_START):
            if force.poll() is not None:
                raise RuntimeError(f"Force did not enter stabilize, Real-1 exit {force.returncode}")
            time.sleep(.06)
        observe_for(force, args.pre_off_seconds)
        slot.set(PHASE, OFF_BEFORE)
        observe_for(force, args.off_seconds)
        slot.set(PHASE, STARTING)
        with ExitStack() as logs:
            common = ["--seconds", str(args.seconds), "--warmup", str(args.warmup_seconds)]
            commands = {
                "estimator": [str(A08/"shadow.py"), "--role", "estimator", "--source", "hardware"],
                "observer": [str(HERE/"capture_a082.py"), "--slot", str(slot_path)],
            }
            try:
                for role, script in commands.items():
                    log = logs.enter_context((out/f"{role}.log").open("x"))
                    children[role] = subprocess.Popen(
                        [sys.executable, *script, *common, "--out", str(out/role)],
                        stdout=log, stderr=subprocess.STDOUT)
                deadline = time.monotonic()+args.seconds+args.warmup_seconds+5
                while children["observer"].poll() is None:
                    if force.poll() is not None or children["estimator"].poll() is not None:
                        raise RuntimeError("Force or estimator stopped during measurement")
                    if time.monotonic() >= deadline:
                        raise TimeoutError("read-only observer exceeded the allotted window")
                    time.sleep(.04)
                if children["observer"].returncode:
                    raise RuntimeError("independent observer did not complete")
            finally:
                for proc in reversed(tuple(children.values())):
                    wait_stop(proc)
                save(out/"shadow_exit.json", {role: proc.returncode for role, proc in children.items()})
        if any(proc.returncode for proc in children.values()):
            raise RuntimeError("Shadow exited with a recording error")
        slot.set(PHASE, OFF_AFTER)
        observe_for(force, args.off_after_seconds)
        rc = force.wait()
        from analyze_a082 import analyze
        analyze(out, out/"analysis")
        return rc
    finally:
        if force is not None and force.poll() is None:
            # The existing Parent handles stop and terminal Mode 0 recovery.
            # Real-1 never uses the auto-HOME wrapper.
            force.send_signal(signal.SIGINT)
            force.wait()
        slot.close()


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--operator-ack", required=True, help="Original Real-1 authorization token")
    p.add_argument("--seconds", type=int, default=12, help="Shadow ON window")
    p.add_argument("--off-seconds", type=int, default=4, help="Target minimum for each OFF window")
    p.add_argument("--off-after-seconds", type=int)
    p.add_argument("--pre-off-seconds", type=float, default=7)
    p.add_argument("--warmup-seconds", type=float, default=4)
    p.add_argument("--real1-baseline-seconds", type=int, default=5)
    args = p.parse_args()
    if args.off_after_seconds is None:
        args.off_after_seconds = args.off_seconds
    budget = args.pre_off_seconds+args.off_seconds+args.warmup_seconds+args.seconds+args.off_after_seconds
    if (min(args.seconds,args.off_seconds,args.off_after_seconds) <= 0
            or not 2 <= args.real1_baseline_seconds <= 10
            or not min(args.pre_off_seconds,args.warmup_seconds) >= 0
            or budget+2 > args.real1_baseline_seconds+30):
        p.error("OFF and ON windows must fit the original Real-1 observation period")
    raise SystemExit(run(args))
