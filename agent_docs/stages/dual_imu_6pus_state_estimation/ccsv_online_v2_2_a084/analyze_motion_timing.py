"""Locate observable motion across the ON window, including late human starts."""
import argparse
import json
from pathlib import Path
import sys

import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.with_name("ccsv_online_v2_2_a083")))
from analyze_a083 import observable_motion_onset, score, read, csv_write, DEFAULT_GEOMETRY
from analyze_a082 import force_cycles, verified_cycles
from analyze import statistics


def run(session, out):
    obs = session/"observer"
    control = session/"force/control"
    base = json.loads((session/"analysis/summary.json").read_text())
    lo, hi = base["window_ns"]
    cues = {r["event"]:r["notification_ack_ns"] or r["cue_ns"] for r in read(session/"disturbance_cues.jsonl")}
    feedback = {}
    for r in read(obs/"feedback.jsonl"):
        feedback.setdefault(r["raw"]["uart_cycle_sequence"],r)
    enc = [[(r["raw"]["per_axis_rx_done_monotonic_ns"][j],r["raw"]["raw_steps"][j])
            for r in feedback.values() if not any(r["raw"]["fault_codes"])] for j in range(6)]
    onset = observable_motion_onset(feedback,enc,(lo,cues["start"]),(cues["start"],hi))
    native,_ = force_cycles(control/"child_perf_cycles.jsonl","hardware")
    snapshots = read(obs/"snapshots.jsonl")
    by_seq = {r["packet"]["shadow_sequence"]:r for r in snapshots}
    on = [r for r in read(control/"a082_force_cycles.jsonl") if r["experiment_phase"]=="shadow_on"]
    actual,_ = verified_cycles(on,by_seq,{r["force_sequence"]:r for r in native})
    actuator = yaml.safe_load(DEFAULT_GEOMETRY.read_text())["actuator"]
    if onset is None:
        raise ValueError("no sustained encoder motion was identified inside the ON window")
    result,pairs = score(actual,snapshots,tuple(feedback.values()),actuator,lo,hi,
                         {"quiet_through_motion_onset":[(lo,onset)],"measured_motion":[(onset,hi)]})
    stats = result["segments"]
    motion = [r for r in pairs if onset <= r["target_rx_ns"] < hi]
    stats["measured_motion"]["by_axis"] = {str(j):statistics([r for r in motion if r["axis"]==j])
                                           for j in range(1,7)}
    refs = read(control/"parent_reference_details.jsonl")
    p0 = np.array(json.loads((control/"motion_parent_configuration.json").read_text())["plan"]["initial_pose_m_rad"][:3])
    xyz = {phase: [float(np.max(np.abs(np.asarray(r["target_pose_m_rad"][:3])-p0)))
                   for r in refs if r["target_request"]["phase"]==phase]
           for phase in ("initial_hold","stabilize","runout","final_hold")}
    revision = dict(observed_on_ns=[lo,hi],cues_ns=cues,measured_onset_ns=onset,
                    measured_onset_seconds_from_on=(onset-lo)*1e-9,
                    measured_onset_seconds_from_stop_cue=(onset-cues["stop"])*1e-9,
                    measured_motion_observable_duration_s=(hi-onset)*1e-9,
                    prediction=stats,
                    reference_translation_by_phase={k:{"count":len(v),"max_deviation_m":max(v)}
                                                    for k,v in xyz.items() if v})
    assert len(motion)==stats["measured_motion"]["common_axes"]
    out.mkdir(parents=True,exist_ok=False)
    csv_write(out/"measured_motion_pairs.csv",motion)
    (out/"summary.json").write_text(json.dumps(revision,indent=2,allow_nan=False)+"\n")


if __name__ == "__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("session",type=Path)
    p.add_argument("--out",type=Path,required=True)
    a=p.parse_args()
    run(a.session,a.out)
