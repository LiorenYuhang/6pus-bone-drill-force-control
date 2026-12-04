"""Run the A08.2 hardware path and log timed, human-in-the-loop cues."""
import argparse
import json
from pathlib import Path
import signal
import struct
import subprocess
import time

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]
CUES = (
    ("start", "A08.3 开始组合扰动", "现在开始自然组合扰动。看到停止提示时请恢复静止。"),
    ("stop", "A08.3 停止扰动", "请停止施加扰动并保持静止，Force 正在继续记录。"),
)


def run(out, *, launch_args=None, cue_start_s=2, cue_stop_lead_s=2):
    command = [
        str(ROOT/"bone_ws/scripts/start_ccsv_a082_force_shadow.sh"),
        "--operator-ack", "CONFIRM_REAL1_STEP1_SHADOW_NO_HOME",
        "--out", str(out), *(launch_args or ["--seconds", "14", "--off-seconds", "4"]),
    ]
    with out.with_suffix(".console.log").open("x") as log:
        child = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        marks = []
        notification_id = None
        try:
            while child.poll() is None:
                try:
                    with (out/"shadow.slot").open("rb") as slot:
                        _, _, start, end = struct.unpack("<4Q", slot.read(32))
                except FileNotFoundError:
                    time.sleep(.08)
                    continue
                if 0 < start < end and len(marks) < 2:
                    due = (start+round(cue_start_s*1e9), end-round(cue_stop_lead_s*1e9))[len(marks)]
                    if time.monotonic_ns() >= due:
                        key, title, message = CUES[len(marks)]
                        sent = time.monotonic_ns()
                        print(f"CUE {key}: {message}", flush=True)
                        options = ["-r", notification_id] if notification_id else []
                        try:
                            event = subprocess.run(
                                ["notify-send", "-p", "-t", "4500", "-u", "critical",
                                 *options, title, message], capture_output=True, text=True, timeout=.8)
                            delivered = event.returncode == 0
                            if delivered:
                                notification_id = event.stdout.strip() or None
                        except (OSError, subprocess.TimeoutExpired):
                            delivered = False
                        marks.append(dict(event=key, planned_ns=due, cue_ns=sent,
                                          notification_ack_ns=time.monotonic_ns() if delivered else None,
                                          desktop_notification_sent=delivered))
                        # Flush independently of a possible normal hardware fault.
                        with (out/"disturbance_cues.jsonl").open("a") as log:
                            log.write(json.dumps(marks[-1])+"\n")
                time.sleep(.025)
            if len(marks) == 1:
                print("CUE abort: 请停止扰动并保持静止。", flush=True)
                subprocess.run(["notify-send", "-u", "critical", "A08.3 提前结束", "请停止扰动并保持静止。"],
                               check=False)
            return child.returncode
        finally:
            if child.poll() is None:
                child.send_signal(signal.SIGINT)
                child.wait()


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--out", type=Path, required=True)
    raise SystemExit(run(p.parse_args().out.resolve()))
