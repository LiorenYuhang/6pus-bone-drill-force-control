"""A08.7 Frozen Analyzer: evaluates 6-axis slider prediction + 6-DOF FK pose reference error.

Works on any recorded session directory (A08.5/A08.6 dry-run or future A08.7 hardware runs).
All parameters are frozen in A087FrozenConfig.
"""
from __future__ import annotations

import argparse
import csv
from pathlib import Path
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial.transform import Rotation

HERE = Path(__file__).resolve().parent
AUDIT_DIR = HERE.parent / "dual_imu_6pus_antigravity_v3_1_audit_20261203"
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(AUDIT_DIR))

from a087_estimator import A087FrozenConfig, A087FrozenEstimator  # noqa: E402
from audit_common import (  # noqa: E402
    DATA_ROOT,
    SESSIONS,
    block_bootstrap_ci,
    build_raw_replay_stream,
    compute_metrics,
    load_calibration,
    load_geometry,
    load_raw_causal_pairs,
    make_kinematics,
    read_jsonl,
    steps_to_meters,
)


def load_a087_causal_pairs(sname: str):
    """Load causal pairs, picking first future feedback batch (> consume_ns) >= anchor_cycle + 1."""
    import json
    from audit_common import segment_motion_phases
    sdir = DATA_ROOT / SESSIONS[sname]
    obs = sdir / "observer"
    geom = load_geometry()
    force_cycles = read_jsonl(sdir / "force/control/a082_force_cycles.jsonl")
    feedback = read_jsonl(obs / "feedback.jsonl")
    health = json.loads((obs / "health.json").read_text(encoding="utf-8"))
    cues = read_jsonl(sdir / "disturbance_cues.jsonl") if (sdir / "disturbance_cues.jsonl").exists() else []
    raw_sub = list((sdir / "force/raw").iterdir())[0]
    raw_fb = read_jsonl(raw_sub / "joint_feedback.jsonl") if (raw_sub / "joint_feedback.jsonl").exists() else []

    all_fb_map = {int(r["raw"]["uart_cycle_sequence"]): r for r in feedback}
    for r in raw_fb:
        all_fb_map.setdefault(int(r["raw"]["uart_cycle_sequence"]), r)
    phase_win = segment_motion_phases(list(all_fb_map.values()), health, cues)

    fb_by_seq = {int(r["raw"]["uart_cycle_sequence"]): r for r in feedback}
    pairs, seen_targets = [], set()
    for cyc in force_cycles:
        if cyc.get("experiment_phase") != "shadow_on" or not cyc.get("valid", False):
            continue
        consume_ns = int(cyc["cycle_start_ns"])
        if not (phase_win.on_start_ns <= consume_ns < phase_win.on_end_ns):
            continue
        pkt = cyc.get("snapshot")
        if not pkt or not pkt.get("shadow_valid", True):
            continue
        state_ns = int(pkt["stamp_ns"])
        if state_ns > consume_ns:
            continue
        anchor_cycle = int(pkt["encoder_cycle"])
        # Pick first future batch >= anchor_cycle + 1 whose rx_done > consume_ns
        target_fb = None
        for offset in (1, 2):
            cand = fb_by_seq.get(anchor_cycle + offset)
            if cand is not None and max(int(x) for x in cand["raw"]["per_axis_rx_done_monotonic_ns"]) > consume_ns:
                target_fb = cand
                break
        if target_fb is None:
            continue
        target_cycle = int(target_fb["raw"]["uart_cycle_sequence"])
        target_ready_ns = int(target_fb["monotonic_ns"])
        fault_codes = target_fb["raw"].get("fault_codes", [0] * 6)
        rx_arr = [int(x) for x in target_fb["raw"]["per_axis_rx_done_monotonic_ns"]]
        q_meas_all = steps_to_meters(target_fb["raw"]["raw_steps"], geom)
        for ax in range(6):
            if int(fault_codes[ax]) != 0:
                continue
            target_rx_ns = rx_arr[ax]
            if not (phase_win.on_start_ns <= target_rx_ns < phase_win.on_end_ns):
                continue
            if not (state_ns <= consume_ns < target_rx_ns <= target_ready_ns):
                continue
            key = (target_cycle, ax + 1)
            if key in seen_targets:
                continue
            seen_targets.add(key)
            pairs.append(dict(
                session=sname, axis=ax + 1, phase=phase_win.classify(target_rx_ns),
                state_ns=state_ns, anchor_ns=int(pkt["anchor_ns"]), anchor_cycle=anchor_cycle,
                consume_ns=consume_ns, target_cycle=target_cycle, target_rx_ns=target_rx_ns,
                target_ready_ns=target_ready_ns, q_meas_m=float(q_meas_all[ax]),
            ))
    return pairs, dict(phase_win=phase_win)


def evaluate_session(sname: str) -> tuple[list[dict], list[dict]]:
    cal = load_calibration()
    geom = load_geometry()
    kin = make_kinematics()
    pairs, _ = load_a087_causal_pairs(sname)
    events, _ = build_raw_replay_stream(sname)

    sdir = DATA_ROOT / SESSIONS[sname]
    fb_by_seq = {int(r["raw"]["uart_cycle_sequence"]): r for r in read_jsonl(sdir / "observer/feedback.jsonl")}

    est = A087FrozenEstimator(cal, geom, A087FrozenConfig())
    snaps = {}
    for ev in events:
        if ev[1] == 0:
            avail, _, side, src, h, g, a = ev
            pkt = est.on_imu(side, src, g, a, available_ns=avail, source_id_ns=h)
            if pkt is not None:
                snaps[int(pkt["stamp_ns"])] = pkt
        else:
            est.on_joint_feedback(ev[3])

    stamps = sorted(snaps.keys())
    methods = ("encoder_cv", "dual_gyro", "platform_acc", "v32_adaptive")

    # 1) 6-axis slider errors at causal consume_ns (disabled in static w_cv < 0.2 for v32_adaptive)
    slider_errs = {m: [] for m in methods}
    slider_meta = []
    # 2) 6-DOF FK pose reference errors (per unique target_cycle)
    pose_errs = {m: [] for m in methods}  # each item: [dx, dy, dz, droll, dpitch, dyaw]
    pose_meta = []
    seen_fk_cycles = set()

    for p in pairs:
        st = p["state_ns"]
        pkt = snaps.get(st)
        if pkt is None:
            idx = int(np.searchsorted(stamps, st)) - 1
            if idx < 0:
                continue
            pkt = snaps[stamps[idx]]

        lead_s = (p["consume_ns"] - p["state_ns"]) * 1e-9
        ax = p["axis"] - 1
        qm = p["q_meas_m"]
        slider_meta.append(p)

        for m, pk, rk in (
            ("encoder_cv", "p_cv", "R_cv"),
            ("dual_gyro", "p_gyro", "R_gyro"),
            ("platform_acc", "p_plat", "R_plat"),
            ("v32_adaptive", "p_v32", "R_v32"),
        ):
            use_lead = lead_s if not (m == "v32_adaptive" and pkt["w_cv"] < 0.2) else 0.0
            p_eval = pkt[pk] + use_lead * pkt["v0"]
            R_eval = Rotation.from_rotvec(use_lead * pkt["nu0"]).as_matrix() @ pkt[rk]
            q_pred = kin.inverse_kinematics(np.r_[p_eval, Rotation.from_matrix(R_eval).as_euler("xyz")])
            slider_errs[m].append(float(q_pred[ax]) - qm)

        tc = p["target_cycle"]
        if tc not in seen_fk_cycles and tc in fb_by_seq:
            seen_fk_cycles.add(tc)
            q_meas_6 = steps_to_meters(fb_by_seq[tc]["raw"]["raw_steps"], geom)
            pose_fk = np.asarray(kin.forward_kinematics(q_meas_6), dtype=float)
            R_fk = Rotation.from_euler("xyz", pose_fk[3:]).as_matrix()
            pose_meta.append(p)
            for m, pk, rk in (
                ("encoder_cv", "p_cv", "R_cv"),
                ("dual_gyro", "p_gyro", "R_gyro"),
                ("platform_acc", "p_plat", "R_plat"),
                ("v32_adaptive", "p_v32", "R_v32"),
            ):
                use_lead = lead_s if not (m == "v32_adaptive" and pkt["w_cv"] < 0.2) else 0.0
                p_eval = pkt[pk] + use_lead * pkt["v0"]
                R_eval = Rotation.from_rotvec(use_lead * pkt["nu0"]).as_matrix() @ pkt[rk]
                dp = p_eval - pose_fk[:3]
                dR = Rotation.from_matrix(R_eval @ R_fk.T).as_rotvec()
                pose_errs[m].append(np.r_[dp, dR])

    t0_ns = slider_meta[0]["target_rx_ns"] if slider_meta else 0
    phases = np.array([p["phase"] for p in slider_meta])
    blks_all = np.array([int((p["target_rx_ns"] - t0_ns) // 1_000_000_000) for p in slider_meta], dtype=np.int64)

    slider_rows = []
    for ph in ("static", "sustained", "all"):
        mask = np.ones(len(slider_meta), dtype=bool) if ph == "all" else (phases == ph)
        if not np.any(mask):
            continue
        blks = blks_all[mask]
        e_cv = np.asarray(slider_errs["encoder_cv"], float)[mask]
        e_gy = np.asarray(slider_errs["dual_gyro"], float)[mask]
        for m in methods:
            e_m = np.asarray(slider_errs[m], float)[mask]
            met = compute_metrics(e_m)
            ci_cv = block_bootstrap_ci(e_m, e_cv, blks)
            ci_gy = block_bootstrap_ci(e_m, e_gy, blks)
            slider_rows.append(dict(
                session=sname, phase=ph, method=m, n=met["n"],
                n_blocks=ci_cv["n_blocks"], n_eff_blocks=ci_cv["n_eff_blocks"],
                rmse_um=round(met["rmse_um"], 4), mae_um=round(met["mae_um"], 4),
                bias_um=round(met["bias_um"], 4), p95_um=round(met["p95_um"], 4),
                gain_vs_cv_pct=round(ci_cv["gain_pct"], 4),
                ci95_vs_cv=f"[{ci_cv['ci_lo']:.2f}, {ci_cv['ci_hi']:.2f}]",
                gain_vs_gyro_pct=round(ci_gy["gain_pct"], 4),
                ci95_vs_gyro=f"[{ci_gy['ci_lo']:.2f}, {ci_gy['ci_hi']:.2f}]",
            ))

    # 6-DOF FK Pose Reference summary
    fk_rows = []
    p_phases = np.array([p["phase"] for p in pose_meta])
    for ph in ("static", "sustained", "all"):
        mask = np.ones(len(pose_meta), dtype=bool) if ph == "all" else (p_phases == ph)
        if not np.any(mask):
            continue
        for m in methods:
            arr = np.asarray(pose_errs[m], float)[mask]
            pos_rmse_mm = float(np.sqrt(np.mean(np.sum(arr[:, :3] ** 2, axis=1))) * 1e3)
            rot_rmse_mrad = float(np.sqrt(np.mean(np.sum(arr[:, 3:] ** 2, axis=1))) * 1e3)
            xyz_rmse_mm = (np.sqrt(np.mean(arr[:, :3] ** 2, axis=0)) * 1e3).tolist()
            rpy_rmse_mrad = (np.sqrt(np.mean(arr[:, 3:] ** 2, axis=0)) * 1e3).tolist()
            fk_rows.append(dict(
                session=sname, phase=ph, method=m, n_cycles=int(np.sum(mask)),
                pos_3d_rmse_mm=round(pos_rmse_mm, 4),
                rot_3d_rmse_mrad=round(rot_rmse_mrad, 4),
                x_mm=round(xyz_rmse_mm[0], 4), y_mm=round(xyz_rmse_mm[1], 4), z_mm=round(xyz_rmse_mm[2], 4),
                rx_mrad=round(rpy_rmse_mrad[0], 4), ry_mrad=round(rpy_rmse_mrad[1], 4), rz_mrad=round(rpy_rmse_mrad[2], 4),
            ))
    return slider_rows, fk_rows


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sessions", nargs="+", default=["A085", "A086_3", "A086_2"])
    args = parser.parse_args()

    all_slider, all_fk = [], []
    for s in args.sessions:
        sr, fr = evaluate_session(s)
        all_slider.extend(sr)
        all_fk.extend(fr)

    with (HERE / "a087_dryrun_slider_metrics.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(all_slider[0].keys()))
        w.writeheader()
        w.writerows(all_slider)

    with (HERE / "a087_dryrun_fk_pose_reference.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(all_fk[0].keys()))
        w.writeheader()
        w.writerows(all_fk)

    print("Saved A08.7 dry-run CSVs:")
    for r in all_slider:
        if r["phase"] in ("sustained", "static"):
            print(f"  {r['session']:6s} {r['phase']:9s} {r['method']:12s}: RMSE={r['rmse_um']:7.3f} um, /CV={r['gain_vs_cv_pct']:+6.2f}% {r['ci95_vs_cv']}, /Gyro={r['gain_vs_gyro_pct']:+5.2f}%")
    print("6-DOF FK Pose Reference (Kinematic Reference Only):")
    for r in all_fk:
        if r["phase"] in ("sustained", "static"):
            print(f"  {r['session']:6s} {r['phase']:9s} {r['method']:12s}: 3D_Pos={r['pos_3d_rmse_mm']:.4f} mm (x={r['x_mm']},y={r['y_mm']},z={r['z_mm']}), 3D_Rot={r['rot_3d_rmse_mrad']:.4f} mrad")


if __name__ == "__main__":
    main()
