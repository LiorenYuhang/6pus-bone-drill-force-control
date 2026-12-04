"""Experiment 0: Independent data inventory, causal baseline recalculation, and HAC stats."""
from __future__ import annotations

import csv
import json
from pathlib import Path
import sys

import numpy as np
from scipy.spatial.transform import Rotation

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from common_io import (  # noqa: E402
    DATA_ROOT,
    SESSIONS,
    compute_metrics,
    load_calibration,
    load_causal_pairs,
    load_geometry,
    make_kinematics,
    newey_west_se,
    read_jsonl,
)
from online_estimator_v2 import CcsvOnlineEstimatorV2  # noqa: E402
from ccsv_verifier_v2 import CcsvConfigV2  # noqa: E402
from ccsv_fusion import se3_synthesize_pose  # noqa: E402
from model import pose as model_pose  # noqa: E402


def build_data_inventory() -> list[dict]:
    rows = []
    for name, sdir_name in SESSIONS.items():
        sdir = DATA_ROOT / sdir_name
        obs = sdir / "observer"
        raw_sub = list((sdir / "force/raw").iterdir())[0]
        health = json.loads((obs / "health.json").read_text(encoding="utf-8"))
        fc = read_jsonl(sdir / "force/control/a082_force_cycles.jsonl")
        fc_on = [r for r in fc if r.get("experiment_phase") == "shadow_on"]
        fc_on_valid = [r for r in fc_on if r.get("valid", False)]
        imu_b = read_jsonl(obs / "imu_base.jsonl")
        imu_p = read_jsonl(obs / "imu_platform.jsonl")
        fb = read_jsonl(obs / "feedback.jsonl")
        snaps = read_jsonl(obs / "snapshots.jsonl")
        raw_b = read_jsonl(raw_sub / "base_imu.jsonl")
        raw_p = read_jsonl(raw_sub / "platform_imu.jsonl")
        raw_fb = read_jsonl(raw_sub / "joint_feedback.jsonl")
        on_dur_s = (int(health["measurement_end_ns"]) - int(health["measurement_start_ns"])) * 1e-9
        rows.append(dict(
            session=name,
            dir_name=sdir_name,
            on_duration_s=round(on_dur_s, 6),
            obs_imu_base=len(imu_b),
            obs_imu_platform=len(imu_p),
            obs_feedback=len(fb),
            obs_snapshots=len(snaps),
            force_cycles_total=len(fc),
            force_on_cycles=len(fc_on),
            force_on_valid=len(fc_on_valid),
            raw_imu_base=len(raw_b),
            raw_imu_platform=len(raw_p),
            raw_feedback=len(raw_fb),
        ))
    return rows


def run_offline_replay_for_session(session_name: str) -> dict[int, dict]:
    """Independently replay CcsvOnlineEstimatorV2 from raw IMU + feedback streams.

    Returns mapping: snapshot shadow_sequence (or stamp_ns) -> dict with p_base, p_acc, p_cv, R_ver, etc.
    """
    sdir = DATA_ROOT / SESSIONS[session_name]
    obs = sdir / "observer"
    cal = load_calibration()
    geom = load_geometry()
    est = CcsvOnlineEstimatorV2(cal, geom, CcsvConfigV2())

    # Merge observer + force/raw IMU events with exact availability timestamps
    raw_sub = list((sdir / "force/raw").iterdir())[0]
    force_b = {int(r["ros_header_ns"]): r for r in read_jsonl(raw_sub / "base_imu.jsonl")}
    force_p = {int(r["ros_header_ns"]): r for r in read_jsonl(raw_sub / "platform_imu.jsonl")}

    events = []
    for side, fn, fmap in (("B", "imu_base.jsonl", force_b), ("P", "imu_platform.jsonl", force_p)):
        seen_h = set()
        for r in read_jsonl(obs / fn):
            if not (r.get("accel_available") and r.get("gyro_available")):
                continue
            h = int(r["header_ns"])
            if h in seen_h:
                continue
            seen_h.add(h)
            fr = fmap.get(h)
            avail = int(fr["monotonic_ns"]) if fr else int(r["receive_ns"])
            events.append((avail, 0, side, h, r["gyro_rad_s"], r["accel_m_s2"]))

    for fb in read_jsonl(obs / "feedback.jsonl"):
        events.append((int(fb["monotonic_ns"]), 1, "J", fb))

    # Sort strictly by availability time, IMU before joint at identical ns
    events.sort(key=lambda x: (x[0], x[1]))

    # Map stamp_ns -> replay snapshot details
    out_by_stamp: dict[int, dict] = {}
    for ev in events:
        if ev[1] == 0:
            avail, _, side, h, g, a = ev
            pkt = est.on_imu(side, avail, g, a, available_ns=avail, source_id_ns=h)
            if pkt is not None and est._anchor is not None and est._live_state is not None:
                an = est._anchor
                el = (avail - an.anchor_ns) * 1e-9
                p_cv = an.p0 + el * an.v0
                p_base = an.p0 + float(pkt["w_cv"]) * (p_cv - an.p0)
                p_acc, _ = model_pose(est._live_state, est.cal)
                out_by_stamp[int(pkt["stamp_ns"])] = dict(
                    p_base=p_base,
                    p_acc=p_acc,
                    p_cv=p_cv,
                    R_ver=Rotation.from_quat(pkt["quat_BP_xyzw"]).as_matrix(),
                    q_ccsv=np.asarray(pkt["q_pred_m"], dtype=float),
                    w_trans=float(pkt["w_trans"]),
                )
        else:
            est.on_joint_feedback(ev[3])
    return out_by_stamp


def main() -> None:
    inv = build_data_inventory()
    with (HERE / "data_inventory.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(inv[0].keys()))
        w.writeheader()
        w.writerows(inv)

    kin = make_kinematics()
    metric_rows = []
    gain_rows = []

    for sname in SESSIONS:
        pairs, meta = load_causal_pairs(sname)
        # Also get online snapshots for exact p_no_trans via replay/state_ns match
        # Note: when w_trans == 0, p_no_trans == p_ccsv identically.
        # When w_trans > 0, we use the exact online p_BP_m minus w_trans*(p_acc - p_cv)
        # from the replay at matching (anchor_ns, w_trans) or nearest stamp.
        sdir = DATA_ROOT / SESSIONS[sname]
        fc = read_jsonl(sdir / "force/control/a082_force_cycles.jsonl")
        fc_by_ns = {int(r["cycle_start_ns"]): r["snapshot"] for r in fc if r.get("experiment_phase") == "shadow_on" and r.get("valid")}

        # Compute exact ccsv_no_trans_q_m using online p_BP_m when w_trans == 0,
        # and replay p_no_trans when w_trans > 0
        replay_map = run_offline_replay_for_session(sname)
        replay_stamps = sorted(replay_map.keys())

        for p in pairs:
            if p["w_trans"] == 0.0:
                p["ccsv_no_trans_q_m"] = p["ccsv_q_m"]
            else:
                pkt = fc_by_ns[p["consume_ns"]]
                st = int(pkt["stamp_ns"])
                # Find closest replay stamp within 1ms (or exact)
                best = replay_map.get(st)
                if best is None and replay_stamps:
                    idx = int(np.searchsorted(replay_stamps, st))
                    cand = replay_stamps[min(idx, len(replay_stamps) - 1)]
                    if abs(cand - st) < 5_000_000:
                        best = replay_map[cand]
                if best is not None:
                    p_no_tr = best["p_base"]
                    R_euler = Rotation.from_quat(pkt["methods"]["ccsv"]["quat_BP_xyzw"]).as_euler("xyz")
                    q_nt = kin.inverse_kinematics(np.r_[p_no_tr, R_euler])
                    p["ccsv_no_trans_q_m"] = float(q_nt[p["axis"] - 1])

        phases = ["static", "transition", "sustained", "recovery", "all"]
        for ph in phases:
            sub_ph = pairs if ph == "all" else [p for p in pairs if p["phase"] == ph]
            if not sub_ph:
                continue
            for ax_label in ["all", "1", "2", "3", "4", "5", "6"]:
                sub = sub_ph if ax_label == "all" else [p for p in sub_ph if str(p["axis"]) == ax_label]
                if not sub:
                    continue
                qm = np.array([p["q_meas_m"] for p in sub])
                for mname, col in (
                    ("encoder_cv", "encoder_cv_q_m"),
                    ("dual_gyro", "dual_gyro_q_m"),
                    ("ccsv", "ccsv_q_m"),
                    ("ccsv_no_trans", "ccsv_no_trans_q_m"),
                ):
                    err = np.array([p[col] for p in sub]) - qm
                    m = compute_metrics(err)
                    se_nw = newey_west_se(err * 1e6)
                    metric_rows.append(dict(
                        session=sname,
                        phase=ph,
                        axis=ax_label,
                        method=mname,
                        n=m["n"],
                        rmse_um=round(m["rmse_um"], 4),
                        mae_um=round(m["mae_um"], 4),
                        bias_um=round(m["bias_um"], 4),
                        p95_um=round(m["p95_um"], 4),
                        bias_hac_se_um=round(se_nw, 4),
                    ))

            if ph in ("sustained", "all", "static"):
                qm = np.array([p["q_meas_m"] for p in sub_ph])
                r_cv = compute_metrics(np.array([p["encoder_cv_q_m"] for p in sub_ph]) - qm)["rmse_um"]
                r_gy = compute_metrics(np.array([p["dual_gyro_q_m"] for p in sub_ph]) - qm)["rmse_um"]
                r_cc = compute_metrics(np.array([p["ccsv_q_m"] for p in sub_ph]) - qm)["rmse_um"]
                r_nt = compute_metrics(np.array([p["ccsv_no_trans_q_m"] for p in sub_ph]) - qm)["rmse_um"]
                gain_rows.append(dict(
                    session=sname,
                    phase=ph,
                    n=len(sub_ph),
                    cv_rmse_um=round(r_cv, 4),
                    gyro_rmse_um=round(r_gy, 4),
                    ccsv_rmse_um=round(r_cc, 4),
                    no_trans_rmse_um=round(r_nt, 4),
                    gyro_vs_cv_pct=round((r_cv - r_gy) / r_cv * 100.0, 4),
                    ccsv_vs_cv_pct=round((r_cv - r_cc) / r_cv * 100.0, 4),
                    ccsv_vs_gyro_pct=round((r_gy - r_cc) / r_gy * 100.0, 4),
                    ccsv_vs_no_trans_pct=round((r_nt - r_cc) / r_nt * 100.0, 4),
                ))

    with (HERE / "metrics_by_session_phase_axis.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(metric_rows[0].keys()))
        w.writeheader()
        w.writerows(metric_rows)

    with (HERE / "paired_gains_summary.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(gain_rows[0].keys()))
        w.writeheader()
        w.writerows(gain_rows)

    print("Saved data_inventory.csv, metrics_by_session_phase_axis.csv, paired_gains_summary.csv")
    for g in gain_rows:
        print(g)


if __name__ == "__main__":
    main()
