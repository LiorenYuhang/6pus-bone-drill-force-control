"""Matched ten-session A07.2 comparison using the frozen labels and causal capture."""
from collections import Counter, defaultdict, deque
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
import argparse
import heapq
import json
from pathlib import Path
import sys

sys.dont_write_bytecode = True
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "ccsv_online_v2_acceptance"))
sys.path.insert(0, str(HERE.parent / "ccsv_online_v2_1_a07"))

import bootstrap_v2
from online_estimator_v2 import CcsvOnlineEstimatorV2
from replay_a07 import (PLAN, RESULTS, control_history, events, ik, key, motion_stratum,
                       read_imu, verify_packet, write_jsonl)
from data import load
from paired_acceptance import grade, read_jsonl
from ccsv_fusion import ClosedChainSubspaceVerifier, se3_synthesize_pose
from model import pose
import numpy as np
from scipy.spatial.transform import Rotation

METHODS = ("encoder_cv", "dual_gyro", "dual_inertial", "accel_fixed_025",
           "accel_fixed_050", "accel_fixed_075", "legacy_accel",
           "cadence_only", "cv_unity", "trans_off", "trans_unity", "offline_ccsv", "online_ccsv")


class OfflineVerifier:
    """Use the legacy verifier on exactly the online admitted training rows."""

    def __init__(self):
        self.verifier = ClosedChainSubspaceVerifier()
        self.pending = []
        self.history = deque()
        self.batches = self.axes = 0
        self.cred = None
        self.pilot = 0.0

    def anchor(self, snapshot, scored):
        now = snapshot.anchor_ns
        for row in self.pending:
            ready, actual, hold, cv, gyro, inertial = row
            assert ready < now
            self.verifier.observe(*row)
            self.history.append((ready, inertial-gyro, actual-gyro))
        while self.history and self.history[0][0] < now - 2_000_000_000:
            self.history.popleft()
        self.pilot = 0.0
        if len({row[0] for row in self.history}) >= 4:
            delta, residual = np.array([row[1:] for row in self.history]).T
            energy = float(delta @ delta)
            if energy > 1e-16:
                self.pilot = float(np.clip((delta @ residual) / (1.05 * energy), 0.0, 1.0))
        self.cred = self.verifier.verify_at(now, cur_d_cv_rms=snapshot.d_cv_rms_nom)
        self.pending = [tuple(r[k] for k in ("ready_ns", "actual", "q_hold", "q_cv", "q_gyro", "q_iner"))
                        for r in scored]
        self.batches += bool(self.pending)
        self.axes += len(self.pending)


def compare(est, packet, reference):
    a = est._anchor
    dt = (packet["stamp_ns"] - a.anchor_ns) * 1e-9
    pcv = a.p0 + dt * a.v0
    rcv = Rotation.from_rotvec(dt * a.nu0).as_matrix() @ a.R0
    pacc, _ = pose(est._live_state, est.cal)
    rgyro = est._live_rot_d
    cv, gyro, inertial = (ik(est.kin, p, r) for p, r in ((pcv, rcv), (pcv, rgyro), (pacc, rgyro)))
    delta = inertial - gyro
    base = est._cred
    cred = replace(base, w_cv=packet["w_cv"], w_rot=packet["w_rot"], w_trans=packet["w_trans"])

    def synth(weights):
        p, r = se3_synthesize_pose(a.p0, a.R0, pcv, rcv, rgyro, pacc, weights)
        return ik(est.kin, p, r)

    signal = float(np.mean((cv-a.q_hold)**2))
    old_weight = signal / (signal + (est.cfg.cv_snr_k * est.cfg.quant_std_m)**2)
    return dict(encoder_cv=cv, dual_gyro=gyro, dual_inertial=inertial,
                accel_fixed_025=gyro+.25*delta, accel_fixed_050=gyro+.50*delta, accel_fixed_075=gyro+.75*delta,
                legacy_accel=gyro+reference.pilot*delta, cadence_only=synth(replace(cred, w_cv=old_weight)),
                cv_unity=synth(replace(cred, w_cv=1.0)), trans_off=synth(replace(cred, w_trans=0.0)),
                trans_unity=synth(replace(cred, w_trans=1.0)), offline_ccsv=synth(replace(reference.cred, w_cv=cred.w_cv)),
                online_ccsv=packet["q_pred_m"])


def replay_run(job):
    run, labels, source, out = job
    data = load(RESULTS/source, run)
    calibration = json.loads(bootstrap_v2.DEFAULT_CALIBRATION.read_text())
    est = CcsvOnlineEstimatorV2(calibration, data.metadata["geometry"])
    reference = OfflineVerifier()
    by_state = defaultdict(list)
    for row in labels:
        by_state[row["state_ns"]].append(row)
    times, refs = control_history(Path(data.source) / "control_tracking.jsonl")
    counts = Counter()
    predictions = {}
    maximum = np.zeros(3)
    merged = heapq.merge(events(data.base, 0, "B"), events(data.platform, 1, "P"),
                         events(data.joints, 2, "J"), key=lambda e: e[:2])
    path = out/run
    path.mkdir()
    with (path/"capture.jsonl").open("x") as sink:
        for stamp, _, side, row in merged:
            if side == "J":
                prev = est._anchor
                info = est.on_joint_feedback(row)
                if est._anchor is not prev:
                    reference.anchor(est._anchor, [] if info is None else info["scored"])
                continue
            imu = read_imu(row)
            packet = None
            if imu is not None:
                source_ns, source_id, gyro, accel = imu
                packet = est.on_imu(side, source_ns, gyro, accel, available_ns=stamp, source_id_ns=source_id)
            if packet is not None:
                counts["capture"] += 1
                fields = ("sequence", "stamp_ns", "anchor_ns", "q_pred_m", "w_cv", "w_rot", "w_trans",
                          "p_BP_m", "quat_BP_xyzw", "state_valid", "mode")
                write_jsonl(sink, {f: packet[f] for f in fields} | dict(
                    run=run, captured_ns=stamp, max_source_available_ns=stamp, valid=packet["state_valid"]))
            if side != "B" or stamp not in by_state:
                continue
            valid = packet is not None and packet["state_valid"]
            if valid:
                maximum = np.maximum(maximum, verify_packet(est, packet))
                methods = compare(est, packet, reference)
            for label in by_state[stamp]:
                matched = valid and packet["anchor_ns"] == label["anchor_ns"]
                reason = None if matched else (
                    "no_publication_at_state_epoch" if packet is None else
                    "anchor_mismatch" if packet["anchor_ns"] != label["anchor_ns"] else packet["sensor_health"])
                counts[reason or "matched"] += 1
                axis = label["axis"]
                predictions[key(label)] = dict(
                    motion=motion_stratum(stamp, times, refs),
                    predictions_m={k: float(v[axis]) for k, v in methods.items()} if matched else {},
                    sequence=packet["sequence"] if matched else None, invalid_reason=reason,
                    weights=[packet[k] for k in ("w_cv","w_rot","w_trans")] if matched else None)
    assert len(predictions)==len(labels) and np.max(maximum)<1e-12
    assert (reference.axes, reference.batches) == (est.stats["verified_axes"], est.stats["verified_batches"])
    with (path/"paired.jsonl").open("x") as f:
        for label in labels:
            write_jsonl(f, label | predictions[key(label)])
    return run, dict(counts=counts, source=data.source, input_cleanup=data.issues, training_axes=reference.axes,
                     training_batches=reference.batches, max_pose_reconstruction_errors=maximum.tolist(),
                     hardware_write_count=est.stats["hardware_write_count"])


def frozen_grade(out, labels):
    on, off, caps = [], [], []
    for run, planned in labels.items():
        paired = read_jsonl(out/run/"paired.jsonl")
        wanted = {row["sequence"] for row in paired if row["sequence"] is not None}
        with (out/run/"capture.jsonl").open() as stream:
            for row in map(json.loads, stream):
                if row["sequence"] in wanted:
                    caps.append(row)
        for row, label in zip(paired, planned, strict=True):
            fields = {k: row[k] for k in ("run","anchor_ns","target_rx_ns","ready_ns","axis")}
            assert key(fields) == key(label)
            if row["invalid_reason"] is not None:
                on.append(fields | dict(valid=False, reason=row["invalid_reason"]))
                off.append(on[-1].copy())
                continue
            stamp = row["state_ns"]
            provenance = dict(state_ns=stamp, frozen_ns=stamp, max_source_available_ns=stamp, valid=True)
            on.append(fields|provenance|dict(capture_seq=row["sequence"], q_pred_m=row["predictions_m"]["online_ccsv"]))
            off.append(fields|provenance|dict(q_pred_m=row["predictions_m"]["offline_ccsv"]))
    result = grade([row for group in labels.values() for row in group], on, off, caps)
    (out/"frozen_a07.json").write_text(json.dumps(result, indent=2)+"\n")
    return result["status"]


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--out",type=Path,required=True)
    p.add_argument("--workers",type=int,default=5)
    a=p.parse_args()
    manifest=json.loads((PLAN/"manifest.json").read_text())["cases"]
    labels=defaultdict(list)
    for row in read_jsonl(PLAN/"labels.jsonl"):
        labels[row["run"]].append(row)
    a.out.mkdir(parents=True,exist_ok=False)
    jobs=[(run,labels[run],details["source"],a.out) for run,details in manifest.items()]
    with ProcessPoolExecutor(max_workers=a.workers) as pool:
        audit={}
        for run,result in pool.map(replay_run,jobs):
            audit[run]=result
            print(run, result["counts"], flush=True)
    (a.out/"audit.json").write_text(json.dumps(audit,indent=2)+"\n")
    assert not {"serial","rclpy","pus6_motor_driver"} & {x.split(".")[0] for x in sys.modules}
    print("Frozen A07:",frozen_grade(a.out,labels))


if __name__=="__main__":
    main()
