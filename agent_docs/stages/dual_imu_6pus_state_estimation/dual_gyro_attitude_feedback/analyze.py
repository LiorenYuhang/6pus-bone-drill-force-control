"""Summarize passive timing or score matched A/B trials from ROS diagnostics bags."""

from argparse import ArgumentParser
from collections import Counter
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation
from scipy.signal import welch


def ms(values):
    return dict(zip(("p50","p95","p99","max"), np.percentile(values,[50,95,99,100]).tolist())) if len(values) else None


def rate(stamps):
    return (len(stamps)-1)*1e9/(stamps[-1]-stamps[0]) if len(stamps)>1 else None


def shadow(folder):
    status = json.loads((folder/"status.json").read_text())
    with (folder/"comparison.jsonl").open() as f:
        rows = [json.loads(l) for l in f]
    out = dict(status, process_cpu_pct=100*status["cpu_seconds"]/status["wall_seconds"], imu={})
    for side in ("B","P"):
        imu = [r for r in rows if r["stream"]=="imu" and r["side"]==side]
        gyro = [r for r in imu if r["gyro"] is not None]
        quat = [r for r in imu if r["quaternion"] is not None]
        hdr = np.asarray([r["header_ns"] for r in gyro], dtype=np.int64)
        gap = np.diff(hdr)
        out["imu"][side] = dict(messages=len(imu),gyro_hz=rate([r["rx_ns"] for r in gyro]),
            quaternion_hz=rate([r["rx_ns"] for r in quat]),
            nonincreasing_header=int(np.count_nonzero(gap<=0)),
            header_gap_gt_10ms=int(np.count_nonzero(gap>10_000_000)))
    enc = [r for r in rows if r["stream"]=="encoder"]
    cmp = [r for r in rows if r["stream"]=="comparison"]
    good = [r["attitude_feedback"] for r in cmp if r["valid"]]
    return dict(out, encoder_hz=rate([max(r["rx_ns"]) for r in enc]), encoder_rows=len(enc),
        encoder_omitted_sequences=int(sum(max(0,b["seq"]-a["seq"]-1) for a,b in zip(enc,enc[1:]))),
        encoder_spans_ms=ms([(max(r["rx_ns"])-min(r["rx_ns"]))/1e6 for r in enc]),
        fk_compute_ms=ms([r["compute_ns"]/1e6 for r in enc]),
        comparison_hz=rate([r["ns"] for r in cmp]), comparison_ticks=len(cmp), valid_comparisons=len(good),
        comparison_compute_ms=ms([r["compute_ns"]/1e6 for r in cmp]),
        state_age_ms=ms([r["estimate"]["state_age_ns"]/1e6 for r in good]),
        source_separation_ms=ms([abs(r["estimate"]["gyro_source_ns"]["B"]-r["estimate"]["gyro_source_ns"]["P"])/1e6 for r in good]),
        disagreement_deg=ms([np.linalg.norm(np.rad2deg(r["disagreement_rad"])) for r in good]),
        invalid_reason=Counter(str(r.get("reason") or r.get("attitude_feedback",{}).get("estimate",{}).get("reason"))
                               for r in cmp if not r["valid"]))


def bag_diagnostics(folder):
    from rosbag2_py import SequentialReader, StorageOptions, ConverterOptions
    from rclpy.serialization import deserialize_message
    from std_msgs.msg import String
    import yaml

    storage = yaml.safe_load((folder/"metadata.yaml").read_text())["rosbag2_bagfile_information"]["storage_identifier"]
    reader = SequentialReader()
    reader.open(StorageOptions(uri=str(folder),storage_id=storage),ConverterOptions("cdr","cdr"))
    while reader.has_next():
        topic, raw, _ = reader.read_next()
        if topic == "/pus6/force_control/diagnostics":
            yield json.loads(deserialize_message(raw,String).data)




def owner_diagnostics(folder):
    """Score feedback from the exact command sequence accepted by the Force owner."""
    result = json.loads((folder/"experiment.json").read_text())
    recorder = result["recorder"]
    if (result["source"] != "REAL_HARDWARE" or result["hardware_write_count"] <= 0
            or result["outcome"] != "completed" or not result["physical_stop_confirmed"]
            or not recorder["closed"] or recorder["error"] or any(recorder["dropped"].values())
            or recorder["written"] != recorder["accepted"]):
        raise ValueError(f"{folder}: no complete real active trial with confirmed exit")
    active_ns = result["active_start_ns"]
    last_seq = -1
    with (folder/"owner_cycles.jsonl").open() as stream:
        for line in stream:
            row = json.loads(line)
            packet, cmd = row["packet"], row["accepted_pid"]
            if packet["cycle_start_ns"] < active_ns:
                continue
            if (not cmd or packet["feedback_source"] != 2 or packet["dry_run"]
                    or not packet["feedback_complete"] or packet["control_mode"] != 3
                    or packet["command_seq"] != cmd["command_seq"]
                    or packet["command_publish_ns"] != cmd["publish_ns"]
                    or len(packet["tx_end_ns"]) != 6 or len(packet["dispatched_forces_g"]) != 6):
                raise ValueError("Unacknowledged or inconsistent six-axis cycle in trial window")
            if last_seq == cmd["command_seq"]:
                continue  # one sample per newly executed controller command
            if last_seq > cmd["command_seq"]:
                raise ValueError("Command sequence rollback")
            last_seq = cmd["command_seq"]
            details = dict(cmd["diagnostics"], source=2, hardware_write_enabled=True,
                           actuator_limited=cmd["actuator_limited"])
            yield dict(timestamp_ns=packet["cycle_start_ns"], dry_run=False, details=details,
                       status="CONTROL_OK" if "attitude_feedback" in details else "ATTITUDE_SUSPENDED")


def compare_execution_setup(folders):
    owned = [(folder/"experiment.json").is_file() for folder in folders]
    if any(owned) and not all(owned):
        raise ValueError("Use either two owner sessions or two legacy bags")
    if not all(owned):
        return None
    trials = [json.loads((folder/"experiment.json").read_text()) for folder in folders]
    if [r["mode"] for r in trials] != ["A","B"] or any(
            trials[0][key] != trials[1][key] for key in ("stimulus","requested_seconds")):
        raise ValueError("Use matching A then B sessions with the same condition and duration")
    configurations = [json.loads((folder/"configuration.json").read_text()) for folder in folders]
    if any(configurations[0][key] != configurations[1][key] for key in ("attitude","joint")):
        raise ValueError("A/B are using different PID or effective stroke settings")
    return np.subtract(trials[1]["initial_steps"],trials[0]["initial_steps"]).tolist()

def spectrum(t, errors):
    """Welch PSD after resampling the successful control cycles onto a uniform grid."""
    dt = float(np.median(np.diff(t))) if len(t) > 1 else 0
    if len(t) < 32 or not 0 < dt <= .05 or np.max(np.diff(t)) > max(.05, 2.5*dt):
        return dict(status="insufficient_or_discontinuous_samples")
    grid = np.arange(t[0], t[-1] + .01*dt, dt)
    values = np.column_stack([np.interp(grid, t, column) for column in errors.T])
    freq, psd = welch(values, fs=1/dt, axis=0, nperseg=min(256,len(grid)), detrend="constant")
    band = (freq>=.5)&(freq<=5)
    if np.count_nonzero(band)<2:
        return dict(status="frequency_resolution_insufficient", sample_hz=1/dt)
    peak = [float(freq[band][np.argmax(p)]) if np.any(p>1e-20) else None for p in psd[band].T]
    return dict(status="available", sample_hz=1/dt, resolution_hz=float(freq[1]),
                band_hz=[.5,5.], band_power_deg2=np.trapz(psd[band],freq[band],axis=0).tolist(),
                peak_hz=peak)

def score(folder, onset, end, window, threshold, dwell):
    source = owner_diagnostics if (folder/"experiment.json").is_file() else bag_diagnostics
    all_rows = list(source(folder))
    assessed = [r for r in all_rows if r["status"]=="CONTROL_OK" and "attitude_feedback" in r["details"]]
    if not assessed:
        raise ValueError("No compatible PID-cycle diagnostics in bag")
    if any(r.get("dry_run") is not False or r["details"].get("source") != 2
           or r["details"].get("hardware_write_enabled") is not True for r in assessed):
        raise ValueError("A/B scores require active physical feedback and command permission")
    origin = all_rows[0]["timestamp_ns"] if source is owner_diagnostics else assessed[0]["timestamp_ns"]
    t = np.array([r["timestamp_ns"]-origin for r in assessed])*1e-9
    if np.any(np.diff(t)<=0) or not 0 <= onset < end < window <= t[-1]:
        raise ValueError("Invalid disturbance interval or nonmonotonic cycle time")
    info = [r["details"]["attitude_feedback"] for r in assessed]
    err = np.array([Rotation.from_matrix(np.asarray(v["reference_r_wp"]) @ np.asarray(v["legacy_r_wp"]).T)
                    .as_rotvec(degrees=True) for v in info])
    mag = np.linalg.norm(err,axis=1)
    during = (t>=onset)&(t<=end)
    suspended_in_window = sum(r["status"]=="ATTITUDE_SUSPENDED"
                              and onset <= (r["timestamp_ns"]-origin)*1e-9 <= end for r in all_rows)
    if not during.any():
        raise ValueError("Disturbance interval has no evaluated samples")
    good = (t>=end)&(t<=window)&(mag<=threshold)
    recovery = None
    start = None
    for j in np.flatnonzero(good):
        if j == 0 or not good[j-1] or t[j]-t[j-1] > .05:
            start = t[j]
        if t[j]-start >= dwell:
            recovery = start-end
            break
    return dict(window_samples=int(during.sum()), suspended_in_window=suspended_in_window,
        saturation_cycles=sum(bool(r["details"].get("actuator_limited")) for r in assessed), attitude_rmse_deg=float(np.sqrt(np.mean(mag[during]**2))),
        max_error_deg=float(max(mag[during])), axis_rmse_deg=np.sqrt(np.mean(err[during]**2,axis=0)).tolist(),
        axis_max_abs_deg=np.max(np.abs(err[during]),axis=0).tolist(),
        axis_std_deg=np.std(err[during],axis=0).tolist(),
        axis_order=["roll","pitch","yaw"], spectrum=spectrum(t[during],err[during]),
        recovery_s=recovery, disturbance_feedback=dict(Counter(v["used"] for v, used in zip(info,during) if used)),
        feedback_used=dict(Counter(v["used"] for v in info)),
        fallback_cycles=sum(bool(v["fallback"]) for v in info), statuses=Counter(r["status"] for r in all_rows),
        reference_signal="same native platform IMU attitude in both modes (not independent ground truth)")


def main():
    cli = ArgumentParser(description=__doc__)
    sub = cli.add_subparsers(dest="kind",required=True)
    s = sub.add_parser("shadow")
    s.add_argument("folder",type=Path)
    ab = sub.add_parser("ab")
    ab.add_argument("pid",type=Path)
    ab.add_argument("dual",type=Path)
    for name in ("onset","end","window","threshold","dwell"):
        ab.add_argument(f"--{name}",type=float,required=True)
    a = cli.parse_args()
    if a.kind=="shadow":
        result=shadow(a.folder)
    else:
        if min(a.threshold,a.dwell)<=0:
            cli.error("threshold and dwell must be positive")
        settings=a.onset,a.end,a.window,a.threshold,a.dwell
        start_difference = compare_execution_setup((a.pid,a.dual))
        control, candidate = (score(folder,*settings) for folder in (a.pid,a.dual))
        if control["disturbance_feedback"].get("dual_gyro") or not candidate["disturbance_feedback"].get("dual_gyro"):
            cli.error("bags do not contain the required A and B feedback selections")
        floor=control["attitude_rmse_deg"]
        mixed = (any(source!="dual_gyro" for source in candidate["disturbance_feedback"])
                 or candidate["suspended_in_window"]>0 or control["suspended_in_window"]>0)
        result=dict(pid=control,dual_gyro=candidate, mixed_feedback=mixed, initial_difference_steps_b_minus_a=start_difference,
                    rmse_reduction_pct=None if floor==0 or mixed else 100*(1-candidate["attitude_rmse_deg"]/floor))
    print(json.dumps(result,indent=2))


if __name__=="__main__":
    main()
