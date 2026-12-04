"""Replay the frozen A07 ledger with event-time captures and causal references."""
from __future__ import annotations

import argparse
from collections import Counter, defaultdict, deque
from concurrent.futures import ProcessPoolExecutor
import heapq
import json
import shutil
from pathlib import Path
import sys

sys.dont_write_bytecode = True
HERE = Path(__file__).resolve().parent
STAGE = HERE.parent
sys.path.insert(0, str(STAGE / "ccsv_online_v2_1"))
import bootstrap_v2
sys.path.insert(0, str(STAGE / "ccsv_online_v2_acceptance"))

import numpy as np
from scipy.spatial.transform import Rotation

from ccsv_benchmark import propagate_anchor
from ccsv_fusion import CcsvConfig, ClosedChainSubspaceVerifier, se3_synthesize_pose
from data import load
from encoder_gap_replay import step_values
from model import pose
from online_estimator_v2 import CcsvOnlineEstimatorV2
from paired_acceptance import key, read_jsonl
from reuse import channel

RESULTS = bootstrap_v2.ROOT / "results/dual_imu_6pus_state_estimation"
PLAN = RESULTS / "ccsv_online_2_acceptance_20261202/a07_historical_plan"
STATE_KEYS = ("run", "anchor_ns", "target_rx_ns", "ready_ns", "axis")
METHODS = ("encoder_cv", "dual_gyro", "dual_inertial", "accel_fixed_025",
           "accel_fixed_050", "accel_fixed_075", "legacy_accel", "offline_ccsv", "online_ccsv")


def write_jsonl(stream, row):
    stream.write(json.dumps(row, allow_nan=False, separators=(",", ":")) + "\n")


def events(rows, rank, side):
    for row in rows:
        yield row["monotonic_ns"], rank, side, row


def read_imu(row):
    gyro, gyro_valid = channel(row, "angular_velocity")
    accel, accel_valid = channel(row, "linear_acceleration")
    if not (gyro_valid and accel_valid):
        return None
    clock, source_id = row.get("ros_now_ns"), row.get("ros_header_ns")
    if not isinstance(clock, int) or not isinstance(source_id, int) or not 0 < source_id <= clock:
        return None
    return row["monotonic_ns"] - (clock - source_id), source_id, gyro, accel


def ik(kin, p, r):
    return np.asarray(kin.inverse_kinematics(np.r_[p, Rotation.from_matrix(r).as_euler("xyz")]))


def verify_packet(est, pkt):
    """Reconstruct from exposed scalar weights and pre-emission live components."""
    snap = est._anchor
    elapsed_s = (pkt["stamp_ns"] - snap.anchor_ns) * 1e-9
    r_cv = Rotation.from_rotvec(elapsed_s * snap.nu0)
    p_acc, _ = pose(est._live_state, est.cal)
    innovation = Rotation.from_matrix(est._live_rot_d @ (r_cv.as_matrix() @ snap.R0).T)
    p = snap.p0 + (pkt["w_cv"] - pkt["w_trans"]) * elapsed_s * snap.v0 + pkt["w_trans"] * (p_acc - snap.p0)
    r = (Rotation.from_rotvec(pkt["w_rot"] * innovation.as_rotvec()) *
         Rotation.from_rotvec(pkt["w_cv"] * r_cv.as_rotvec()) * Rotation.from_matrix(snap.R0))
    published_r = Rotation.from_quat(pkt["quat_BP_xyzw"])
    return np.array([np.max(np.abs(p - pkt["p_BP_m"])),
                     (r.inv() * published_r).magnitude(),
                     np.max(np.abs(ik(est.kin, p, r.as_matrix()) - pkt["q_pred_m"]))])


class OfflineReference:
    """Historical propagation/verifier, with requests frozen at observed epochs."""

    def __init__(self, est, calibration):
        self.est, self.calibration = est, calibration
        self.config = CcsvConfig()
        self.verifier = ClosedChainSubspaceVerifier(self.config)
        self.timeline = deque(maxlen=512)
        self.latest = {"B": None, "P": None}
        self.source_availability = {"B": None, "P": None}
        self.pilot_history = deque()
        self.anchor_history = {}

    def observe_imu(self, side, now, valid):
        admitted = self.est._imu_latest[side] if valid else None
        self.latest[side] = None if admitted is None else admitted[1:]
        self.source_availability[side] = None if admitted is None else now
        self.timeline.append((now, self.latest.copy(), self.source_availability.copy()))

    def record_feedback(self, timestamp, completed, q_meas):
        # Called only upon actual replay delivery of the entire target batch.
        for axis, pred in completed:
            hold, cv, gyro, inertial = pred
            actual = float(q_meas[axis])
            self.verifier.observe(timestamp, actual, hold, cv, gyro, inertial)
            self.pilot_history.append((timestamp, inertial - gyro, actual - gyro))

    def reference_at_anchor(self, snap, now):
        # Preserve the legacy strict prior-batch boundary and 2 s pilot window.
        while self.pilot_history and self.pilot_history[0][0] < now - 2_000_000_000:
            self.pilot_history.popleft()
        old = [row for row in self.pilot_history if row[0] < now]
        value = 0.0
        if len({row[0] for row in old}) >= 4:
            delta, resid = np.array([row[1:] for row in old]).T
            energy = float(delta @ delta)
            if energy > 1e-16:
                value = float(np.clip((delta @ resid) / (1.05 * energy), 0.0, 1.0))
        self.anchor_history = {now: (self.verifier.verify_at(now - 1, cur_d_cv_rms=snap.d_cv_rms_nom), value)}

    def predict(self, now, anchor_ns):
        snap = self.est._anchor
        if snap is None or snap.anchor_ns != anchor_ns or anchor_ns not in self.anchor_history:
            return None
        cutoff = anchor_ns - self.est.imu_max_age_ns
        relevant = [item for item in self.timeline if item[0] >= cutoff]
        stamps = np.asarray([item[0] for item in relevant], dtype=np.int64)
        timeline = [item[1:] for item in relevant]
        if not len(stamps):
            return None
        anchor = dict(stamp=anchor_ns, p=snap.p0, R=snap.R0, v=snap.v0, omega=snap.nu0)
        # The historical helper uses only the time and axis for propagation.
        # Its other fields carry no target timestamps or measurements here.
        rows = propagate_anchor(anchor, [(now, 1, 0, None, None)], stamps, timeline,
                                self.est.cal, self.calibration, self.est.kin)
        if not rows:
            return None
        rec = rows[0]
        cred, pilot_w = self.anchor_history[anchor_ns]
        hold = snap.q_hold
        cv = ik(self.est.kin, rec["pcv"], rec["rcv"])
        gyro = ik(self.est.kin, rec["pcv"], rec["rgyro"])
        inertial = ik(self.est.kin, rec["pacc"], rec["rgyro"])
        p, r = se3_synthesize_pose(rec["p0"], rec["r0"], rec["pcv"], rec["rcv"],
                                  rec["rgyro"], rec["pacc"], cred)
        np.testing.assert_allclose([cv[0], gyro[0], inertial[0]],
                                   [rec["q_cv"], rec["q_gyro"], rec["q_iner"]],
                                   atol=1e-12, rtol=0)
        delta = inertial - gyro
        last_propagation_input = int(stamps[np.searchsorted(stamps, now, side="left") - 1])
        return max(anchor_ns, last_propagation_input), (hold, cv, gyro, inertial), dict(
            encoder_cv=cv, dual_gyro=gyro, dual_inertial=inertial,
            accel_fixed_025=gyro + 0.25 * delta, accel_fixed_050=gyro + 0.5 * delta,
            accel_fixed_075=gyro + 0.75 * delta, legacy_accel=gyro + pilot_w * delta,
            offline_ccsv=ik(self.est.kin, p, r))


def control_history(path):
    """Quantization-scale motion proxy based on the recorded command reference."""
    times, refs = [], []
    for row in read_jsonl(path):
        raw = row["raw"]
        steps = raw.get("target_positions_steps")
        if isinstance(steps, list) and len(steps) == 6 and np.isfinite(steps).all():
            times.append(raw["ns"])
            refs.append(steps)
    order = np.argsort(times, kind="stable")
    if not len(order):
        return np.empty(0), np.empty((0, 6))
    return np.array(times, dtype=np.int64)[order], np.array(refs)[order]


def motion_stratum(t, times, refs):
    lo, hi = np.searchsorted(times, [t - 200_000_000, t], side="right")
    if hi - lo < 5 or t - times[hi - 1] > 40_000_000:
        return "unavailable"
    return "static_reference" if float(np.ptp(refs[lo:hi], axis=0).max()) <= 1.0 + 1e-8 else "dynamic_reference"


def replay_run(job):
    run, labels, source, output = job
    calibration = json.loads(bootstrap_v2.DEFAULT_CALIBRATION.read_text())
    data = load(RESULTS / source, run)
    est = CcsvOnlineEstimatorV2(calibration, data.metadata["geometry"])
    offline = OfflineReference(est, calibration)
    grouped = defaultdict(list)
    for label in labels:
        grouped[label["state_ns"]].append(label)
    ready_map = defaultdict(list)
    predictions = {}
    weights_max = np.zeros(3)
    weighted_packets = 0
    capture_count = 0
    counts = Counter()
    event_order = heapq.merge(events(data.base, 0, "B"), events(data.platform, 1, "P"),
                              events(data.joints, 2, "J"), key=lambda x: x[:2])
    track_times, refs = control_history(Path(data.source) / "control_tracking.jsonl")
    path = output / run
    path.mkdir()
    with (path / "capture.jsonl").open("x") as captures:
        for stamp, _, side, row in event_order:
            if side == "J":
                snap_before = est._anchor
                est.on_joint_feedback(row)
                new = est._anchor
                if new is not snap_before:
                    offline.reference_at_anchor(new, stamp)
                past = ready_map.pop(stamp, [])
                if past:
                    measured = step_values(row, est.actuator)
                    if measured is None:
                        raise ValueError(f"{run}: scored feedback did not decode at {stamp}")
                    rx, values = measured
                    for target, _ in past:
                        axis = target["axis"]
                        if int(rx[axis]) != target["target_rx_ns"] or abs(values[axis] - target["q_meas_m"]) > 1e-12:
                            raise ValueError(f"{run}: source differs from frozen label")
                    offline.record_feedback(stamp, [(target["axis"], v) for target, v in past], values)
                continue

            imu = read_imu(row)
            pkt, accepted = None, False
            if imu is not None:
                source_ns, source_id, gyro, accel = imu
                previous = est._last_imu_source[side]
                pkt = est.on_imu(side, source_ns, gyro, accel, available_ns=stamp, source_id_ns=source_id)
                accepted = est._last_imu_source[side] != previous
            counts[f"{side}_seen"] += 1
            counts[f"{side}_accepted"] += accepted
            if accepted or imu is None:
                offline.observe_imu(side, stamp, accepted)
            if pkt is not None:
                # Record the exact frozen runtime output at the replay event that generated it.
                assert pkt["stamp_ns"] == stamp and pkt["anchor_ns"] <= stamp
                capture = dict(pkt, run=run, captured_ns=stamp, max_source_available_ns=stamp,
                               valid=pkt["state_valid"], stream="ccsv_relative_state")
                write_jsonl(captures, capture)
                capture_count += 1
                if pkt["state_valid"]:
                    err = verify_packet(est, pkt)
                    weights_max = np.maximum(weights_max, err)
                    weighted_packets += 1

            if side != "B" or stamp not in grouped:
                continue
            for anchor in {label["anchor_ns"] for label in grouped[stamp]}:
                ref = offline.predict(stamp, anchor) if accepted else None
                for target in grouped[stamp]:
                    if target["anchor_ns"] != anchor:
                        continue
                    axis = target["axis"]
                    fields = {f: target[f] for f in STATE_KEYS}
                    provenance = dict(state_ns=stamp, frozen_ns=stamp, max_source_available_ns=stamp)
                    online_valid = pkt is not None and pkt["anchor_ns"] == anchor and pkt["state_valid"]
                    if online_valid:
                        online_row = dict(fields, **provenance, valid=True, capture_seq=pkt["sequence"],
                                          q_pred_m=pkt["q_pred_m"][axis])
                    else:
                        reason = ("imu_source_unavailable" if not accepted else "no_publication_at_state_epoch" if pkt is None else
                                  "anchor_mismatch" if pkt["anchor_ns"] != anchor else pkt["mode"] + "/" + pkt["sensor_health"])
                        online_row = dict(fields, valid=False, reason=reason)
                        counts["online:" + reason] += 1
                    if ref is None:
                        ref_row = dict(fields, valid=False, reason="no_eligible_anchor_or_imu_prefix")
                        counts["offline:no_eligible_anchor_or_imu_prefix"] += 1
                        methods = {}
                    else:
                        used, base, arrays = ref
                        methods = {name: float(values[axis]) for name, values in arrays.items()}
                        ref_row = dict(fields, state_ns=stamp, frozen_ns=stamp, max_source_available_ns=used,
                                       valid=True, q_pred_m=methods["offline_ccsv"])
                        ready_map[target["ready_ns"]].append((target, tuple(float(values[axis]) for values in base)))
                    if online_valid:
                        methods["online_ccsv"] = online_row["q_pred_m"]
                    predictions[key(target)] = (online_row, ref_row, methods, motion_stratum(stamp, track_times, refs))

    assert weighted_packets and np.all(weights_max < 1e-12), (run, weights_max)
    assert len(predictions) == len(labels), (run, len(predictions), len(labels))
    assert not ready_map, (run, len(ready_map))
    with (path / "online.jsonl").open("x") as on, (path / "offline.jsonl").open("x") as off, (path / "paired.jsonl").open("x") as paired:
        for label in labels:
            online, reference, methods, motion = predictions[key(label)]
            write_jsonl(on, online)
            write_jsonl(off, reference)
            write_jsonl(paired, dict(label, motion=motion, predictions_m=methods, online_reason=online.get("reason"),
                                    offline_reason=reference.get("reason")))
    assert not {"serial", "rclpy", "pus6_motor_driver"} & {m.split(".")[0] for m in sys.modules}
    return run, dict(source=data.source, input_cleanup=data.issues, counts=dict(counts),
                     estimator=est.health_snapshot(), captured=capture_count,
                     valid_weight_pose_audits=weighted_packets,
                     max_weight_pose_errors=dict(zip(("translation_m", "angle_rad", "six_axis_m"), weights_max.tolist())),
                     hardware_write_count=0)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--plan", type=Path, default=PLAN)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--workers", type=int, default=1)
    parser.add_argument("--runs", nargs="+")
    args = parser.parse_args()
    manifest = json.loads((args.plan / "manifest.json").read_text())
    runs = args.runs or list(manifest["cases"])
    assert len(runs) == len(set(runs))
    labels = defaultdict(list)
    for label in read_jsonl(args.plan / "labels.jsonl"):
        labels[label["run"]].append(label)
    jobs = [(run, labels[run], manifest["cases"][run]["source"], args.out) for run in runs]
    for run in runs:
        assert len(labels[run]) == manifest["cases"][run]["planned"]
    args.out.mkdir(parents=True, exist_ok=False)
    audits = {}
    with ProcessPoolExecutor(max_workers=args.workers) as workers:
        for run, audit in workers.map(replay_run, jobs):
            audits[run] = audit
            print(run, audit["captured"], audit["counts"], flush=True)
    (args.out / "audit.json").write_text(json.dumps(audits, indent=2, allow_nan=False) + "\n")
    for field in ("capture", "online", "offline", "paired"):
        with (args.out / (field + ".jsonl")).open("xb") as combined:
            for run in runs:
                with (args.out / run / (field + ".jsonl")).open("rb") as part:
                    shutil.copyfileobj(part, combined)


if __name__ == "__main__":
    main()
