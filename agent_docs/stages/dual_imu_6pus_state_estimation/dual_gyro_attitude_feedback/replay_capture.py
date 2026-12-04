"""Replay actual A08.7 Force IMUs and observer encoder batches into the candidate."""

from argparse import ArgumentParser
from collections import Counter
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation
from controller import make_estimator
from feedback import FeedbackPID, NOMINAL_Z90, IMU_AGE_NS
from pus6_force_control.position_attitude_math import relative_quat
from pus6_force_control.active_stabilization import ImuHistory, StabilizationConfig


def rows(path):
    with path.open() as f:
        return [json.loads(line) for line in f if line.strip()]



def latest_quaternion_world(pid, history, now, gyro_bias):
    """Independent timing diagnostic on the legacy quaternion frame, before scoring."""
    if not history.samples or not history.gyros:
        return None
    q_ns, q = history.samples[-1]
    g_ns, gyro = history.gyros[-1]
    if not (0 <= now-q_ns <= IMU_AGE_NS and 0 <= now-g_ns <= IMU_AGE_NS):
        return None
    pose, _, initial = pid.reference
    r0 = Rotation.from_euler("xyz", pose[3:]).as_matrix()
    r = Rotation.from_quat(relative_quat(initial, q)).as_matrix()
    # Match the native calibration transform for this comparator.
    increment = Rotation.from_rotvec((now-q_ns)*1e-9*(gyro-gyro_bias)).as_matrix()
    return r0 @ NOMINAL_Z90 @ r @ increment @ NOMINAL_Z90.T

def replay(folder):
    raw, = (folder/"force/raw").iterdir()
    events = [(row["monotonic_ns"],0,(side,row))
              for side,name in (("B","base_imu.jsonl"),("P","platform_imu.jsonl")) for row in rows(raw/name)]
    events += [(row["monotonic_ns"],1,row["raw"]) for row in rows(folder/"observer/feedback.jsonl")]
    events += [(row["cycle_start_ns"],2,row) for row in rows(folder/"force/control/a082_force_cycles.jsonl")
               if row["experiment_phase"]=="shadow_on"]
    e = make_estimator()
    history = {s: ImuHistory() for s in ("B","P")}
    tick = 0
    pid = FeedbackPID(StabilizationConfig(),clock=lambda: tick,estimator=e,mode="shadow")
    valid = Counter()
    error = []
    beyond = 0
    aligned_beyond = 0
    aligned_angles = []
    for tick, kind, value in sorted(events,key=lambda r:r[:2]):
        if kind == 0:
            side, row = value
            raw = row["raw"]
            g = [raw["angular_velocity"][a] for a in "xyz"] if raw["angular_velocity_covariance"][0]>=0 else None
            q = [raw["orientation"][a] for a in "xyzw"] if raw["orientation_covariance"][0]>=0 else None
            header = row["ros_header_ns"]
            try:
                history[side].push(tick,q,g)
                e.imu(side,tick,header,tick-(row["ros_now_ns"]-header),g,q)
            except ValueError:
                e.invalidate_imu(side,"invalid_imu")
        elif kind == 1:
            e.joint(tick,value["uart_cycle_sequence"],value["raw_steps"],value["per_axis_rx_done_monotonic_ns"],value["fault_codes"])
        elif e.anchor is not None:
            query = tick - 30_000_000
            try:
                bq,bg=history["B"].query(query,100_000_000)
                pq,pg=history["P"].query(query,100_000_000)
                pose=np.r_[e.anchor["p"],Rotation.from_matrix(e.anchor["R"]).as_euler("xyz")]
                if pid.reference is None:
                    pid.capture(pose,bq,pq,query)
                    continue
                _, details=pid.target_pose(pose,bq,pq,bg,pg,sample_ns=query)
                info=details["attitude_feedback"]
                f=info["estimate"]
                if f["valid"]:
                    assert f["anchor_ns"] <= f["state_ns"] <= f["consume_ns"]
                    disagreement = np.asarray(info["disagreement_rad"])
                    error.append(np.rad2deg(np.linalg.norm(disagreement)))
                    beyond += int(np.any(np.abs(disagreement) > pid.config.attitude_residual_limit_rad))
                    recent = latest_quaternion_world(pid, history["P"], tick, e.bias["P"])
                    if recent is not None:
                        aligned = Rotation.from_matrix(np.asarray(f["r_wp"]) @ recent.T).as_rotvec()
                        aligned_angles.append(np.rad2deg(np.linalg.norm(aligned)))
                        aligned_beyond += int(np.any(np.abs(aligned) > pid.config.attitude_residual_limit_rad))
                valid["valid" if f["valid"] else f["reason"]] += 1
            except ValueError:
                valid["pid_input_unavailable"] += 1
    if not error:
        raise RuntimeError(f"No valid replay states in {folder}")
    return dict(run=folder.name, counts=valid, outside_feedback_budget=beyond, disagreement_p95_deg=float(np.percentile(error,95)),
                disagreement_max_deg=float(max(error)),
                close_time=dict(n=len(aligned_angles), outside_feedback_budget=aligned_beyond,
                                p95_deg=float(np.percentile(aligned_angles,95)) if aligned_angles else None,
                                max_deg=float(max(aligned_angles)) if aligned_angles else None),
                hardware_write_count=0)


if __name__ == "__main__":
    ap=ArgumentParser(description=__doc__)
    ap.add_argument("sessions", type=Path,nargs="+")
    for folder in ap.parse_args().sessions:
        print(json.dumps(replay(folder)))
