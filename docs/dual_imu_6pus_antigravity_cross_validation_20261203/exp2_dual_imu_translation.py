"""Experiment 2: Dual-IMU translational information contribution & physical signal diagnostics."""
from __future__ import annotations

import csv
from pathlib import Path
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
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
    read_jsonl,
)
from online_estimator_v2 import CcsvOnlineEstimatorV2  # noqa: E402
from ccsv_verifier_v2 import CcsvConfigV2  # noqa: E402
from model import inputs as model_inputs, pose as model_pose  # noqa: E402


def load_raw_streams(session_name: str):
    sdir = DATA_ROOT / SESSIONS[session_name]
    obs = sdir / "observer"
    raw_sub = list((sdir / "force/raw").iterdir())[0]
    force_b = {int(r["ros_header_ns"]): r for r in read_jsonl(raw_sub / "base_imu.jsonl")}
    force_p = {int(r["ros_header_ns"]): r for r in read_jsonl(raw_sub / "platform_imu.jsonl")}

    imu_events = []
    for side, fn, fmap in (("B", "imu_base.jsonl", force_b), ("P", "imu_platform.jsonl", force_p)):
        seen = set()
        for r in read_jsonl(obs / fn):
            if not (r.get("accel_available") and r.get("gyro_available")):
                continue
            h = int(r["header_ns"])
            if h in seen:
                continue
            seen.add(h)
            fr = fmap.get(h)
            avail = int(fr["monotonic_ns"]) if fr else int(r["receive_ns"])
            imu_events.append((avail, side, h, np.asarray(r["gyro_rad_s"], float), np.asarray(r["accel_m_s2"], float)))
    fb_events = [(int(fb["monotonic_ns"]), fb) for fb in read_jsonl(obs / "feedback.jsonl")]

    pairs, meta = load_causal_pairs(session_name)
    return imu_events, fb_events, pairs, meta


def run_mode(mode: str, cal: dict, geom: dict, imu_events, fb_events, pairs: list[dict], quiet_g_B: np.ndarray) -> dict:
    """Run one of: gyro_only, base_acc, platform_acc, dual_acc_nogate, ccsv_full."""
    est = CcsvOnlineEstimatorV2(cal, geom, CcsvConfigV2())
    C_B = np.asarray(cal["C_B_IB"], float)
    C_P = np.asarray(cal["C_P_IP"], float)
    baB = np.asarray(cal["biases"]["accel_bias_B"], float)
    baP = np.asarray(cal["biases"]["accel_bias_P"], float)

    events = [(avail, 0, side, h, g, a) for avail, side, h, g, a in imu_events]
    events.extend((t_fb, 1, "J", fb) for t_fb, fb in fb_events)
    events.sort(key=lambda x: (x[0], x[1]))

    # Group pairs by consume_ns
    by_consume: dict[int, list[dict]] = {}
    for p in pairs:
        by_consume.setdefault(p["consume_ns"], []).append(p)
    consume_groups = sorted(by_consume.items())
    c_idx, n_c = 0, len(consume_groups)

    kin = make_kinematics()
    last_pkt = None
    last_p_acc = None
    last_p_cv = None
    last_R_gyro = None

    errs_by_phase: dict[str, list[float]] = {"static": [], "transition": [], "sustained": [], "recovery": [], "all": []}
    dp_by_phase: dict[str, list[float]] = {"static": [], "sustained": [], "all": []}
    cred_logs = []

    for ev in events:
        t_ev = ev[0]
        while c_idx < n_c and consume_groups[c_idx][0] < t_ev:
            _, plist = consume_groups[c_idx]
            if last_pkt is not None and last_p_acc is not None and last_p_cv is not None:
                if mode == "ccsv_full":
                    q_pred = last_pkt["q_pred_m"]
                elif mode == "gyro_only":
                    R_euler = Rotation.from_matrix(last_R_gyro).as_euler("xyz")
                    q_pred = kin.inverse_kinematics(np.r_[last_p_cv, R_euler])
                else:
                    # Ungated translational propagation: p_acc + R_gyro
                    R_euler = Rotation.from_matrix(last_R_gyro).as_euler("xyz")
                    q_pred = kin.inverse_kinematics(np.r_[last_p_acc, R_euler])
                dp_mm = float(np.linalg.norm(last_p_acc - last_p_cv) * 1e3)
                for p in plist:
                    e = float(q_pred[p["axis"] - 1]) - p["q_meas_m"]
                    errs_by_phase[p["phase"]].append(e)
                    errs_by_phase["all"].append(e)
                ph0 = plist[0]["phase"]
                if ph0 in dp_by_phase:
                    dp_by_phase[ph0].append(dp_mm)
                dp_by_phase["all"].append(dp_mm)
                cred_logs.append((ph0, float(last_pkt["w_trans"]), float(last_pkt["separability"]), float(last_pkt["f_trans_orth"])))
            c_idx += 1

        if ev[1] == 0:
            avail, _, side, h, g, a = ev
            a_use = a
            if mode == "base_acc" and side == "P":
                R_cur = est._live_state.R if est._live_state is not None else np.eye(3)
                a_use = baP + C_P.T @ (R_cur.T @ quiet_g_B)
            elif mode == "platform_acc" and side == "B":
                a_use = baB + C_B.T @ quiet_g_B
            pkt = est.on_imu(side, avail, g, a_use, available_ns=avail, source_id_ns=h)
            if pkt is not None:
                last_pkt = pkt
                if est._anchor is not None and est._live_state is not None:
                    el = (avail - est._anchor.anchor_ns) * 1e-9
                    last_p_cv = est._anchor.p0 + el * est._anchor.v0
                    last_p_acc, _ = model_pose(est._live_state, est.cal)
                    last_R_gyro = est._live_rot_d.copy()
        else:
            est.on_joint_feedback(ev[3])

    out = {}
    for ph in ("static", "transition", "sustained", "recovery", "all"):
        out[ph] = compute_metrics(np.asarray(errs_by_phase[ph]))
    out["dp_sustained_rms_mm"] = float(np.sqrt(np.mean(np.square(dp_by_phase["sustained"])))) if dp_by_phase["sustained"] else float("nan")
    out["dp_static_rms_mm"] = float(np.sqrt(np.mean(np.square(dp_by_phase["static"])))) if dp_by_phase["static"] else float("nan")
    sust_cred = [c for c in cred_logs if c[0] == "sustained"]
    out["w_trans_pos_frac"] = float(np.mean([c[1] > 0 for c in sust_cred])) if sust_cred else 0.0
    out["sep_mean"] = float(np.mean([c[2] for c in sust_cred])) if sust_cred else float("nan")
    out["f_trans_mean"] = float(np.mean([c[3] for c in sust_cred])) if sust_cred else float("nan")
    return out


def analyze_accel_physics(session_name: str, cal: dict, imu_events, pairs: list[dict], pw) -> dict:
    """Compute physical differential acceleration signal vs noise floor."""
    C_B = np.asarray(cal["C_B_IB"], float)
    C_P = np.asarray(cal["C_P_IP"], float)
    baB = np.asarray(cal["biases"]["accel_bias_B"], float)
    baP = np.asarray(cal["biases"]["accel_bias_P"], float)

    b_samples = [(t, C_B @ (a - baB)) for t, s, _, _, a in imu_events if s == "B"]
    p_samples = [(t, C_P @ (a - baP)) for t, s, _, _, a in imu_events if s == "P"]
    b_samples.sort(key=lambda x: x[0])
    p_samples.sort(key=lambda x: x[0])

    # Static gravity in B frame during initial quiet window
    t_static_end = pw.motion_start_ns if pw.motion_start_ns else pw.on_end_ns
    fB_static = np.array([f for t, f in b_samples if pw.on_start_ns <= t < t_static_end])
    fP_static = np.array([f for t, f in p_samples if pw.on_start_ns <= t < t_static_end])
    quiet_g_B = np.mean(fB_static, axis=0)

    # Differential accel in static vs sustained (using nearest P to B, assuming small R~I for rough norm)
    p_ts = np.array([t for t, _ in p_samples], dtype=np.int64)
    p_vals = np.array([f for _, f in p_samples], dtype=float)

    diff_static = []
    diff_sust = []
    for t, fB in b_samples:
        idx = int(np.searchsorted(p_ts, t))
        if idx >= len(p_ts):
            idx = len(p_ts) - 1
        if abs(int(p_ts[idx]) - t) > 5_000_000:
            continue
        df = p_vals[idx] - fB
        ph = pw.classify(t)
        if ph == "static" and t >= pw.on_start_ns:
            diff_static.append(df)
        elif ph == "sustained":
            diff_sust.append(df)

    diff_static = np.asarray(diff_static)
    diff_sust = np.asarray(diff_sust)
    return dict(
        quiet_g_B=quiet_g_B,
        fB_static_std_mps2=np.std(fB_static, axis=0).tolist(),
        fP_static_std_mps2=np.std(fP_static, axis=0).tolist(),
        diff_static_mean_mps2=np.mean(diff_static, axis=0).tolist() if len(diff_static) else [0, 0, 0],
        diff_static_std_mps2=np.std(diff_static, axis=0).tolist() if len(diff_static) else [0, 0, 0],
        diff_sust_rms_mps2=np.sqrt(np.mean(diff_sust ** 2, axis=0)).tolist() if len(diff_sust) else [0, 0, 0],
        diff_sust_centered_rms_mps2=np.std(diff_sust, axis=0).tolist() if len(diff_sust) else [0, 0, 0],
    )


def main() -> None:
    cal = load_calibration()
    geom = load_geometry()
    modes = ("gyro_only", "base_acc", "platform_acc", "dual_acc_nogate", "ccsv_full")
    rows = []
    physics_summary = {}

    for sname in ("A085", "A086_3", "A086_1", "A086_2"):
        print(f"Running Experiment 2 on {sname}...")
        imu_ev, fb_ev, pairs, meta = load_raw_streams(sname)
        phys = analyze_accel_physics(sname, cal, imu_ev, pairs, meta["phase_win"])
        physics_summary[sname] = phys
        quiet_g_B = phys["quiet_g_B"]
        print(f"  Static fB std (m/s^2): {[round(x,4) for x in phys['fB_static_std_mps2']]}")
        print(f"  Static diff mean (m/s^2): {[round(x,4) for x in phys['diff_static_mean_mps2']]}")
        print(f"  Sustained diff centered std (m/s^2): {[round(x,4) for x in phys['diff_sust_centered_rms_mps2']]}")

        for mode in modes:
            res = run_mode(mode, cal, geom, imu_ev, fb_ev, pairs, quiet_g_B)
            for ph in ("static", "transition", "sustained", "recovery", "all"):
                m = res[ph]
                if m["n"] == 0:
                    continue
                rows.append(dict(
                    session=sname,
                    mode=mode,
                    phase=ph,
                    n=m["n"],
                    rmse_um=round(m["rmse_um"], 4),
                    mae_um=round(m["mae_um"], 4),
                    bias_um=round(m["bias_um"], 4),
                    p95_um=round(m["p95_um"], 4),
                    dp_sustained_rms_mm=round(res["dp_sustained_rms_mm"], 4),
                    dp_static_rms_mm=round(res["dp_static_rms_mm"], 4),
                    w_trans_pos_frac=round(res["w_trans_pos_frac"], 4),
                    sep_mean=round(res["sep_mean"], 4),
                    f_trans_mean=round(res["f_trans_mean"], 4),
                ))

    out_csv = HERE / "exp2_dual_imu_translation.csv"
    with out_csv.open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    print(f"Saved {out_csv}")

    # Plot Figure 2: 5-mode RMSE comparison on A085 and A086_3 sustained + static
    fig, axes = plt.subplots(1, 2, figsize=(12.5, 5.0), layout="constrained")
    x = np.arange(len(modes))
    width = 0.35
    for idx, ph in enumerate(("sustained", "static")):
        for j, sname in enumerate(("A085", "A086_3")):
            vals = []
            for m in modes:
                match = [r["rmse_um"] for r in rows if r["session"] == sname and r["mode"] == m and r["phase"] == ph]
                vals.append(match[0] if match else 0.0)
            axes[idx].bar(x + (j - 0.5) * width, vals, width, label=sname)
        axes[idx].set_xticks(x)
        axes[idx].set_xticklabels(["Gyro\nOnly", "Base\nAcc", "Platform\nAcc", "Dual Acc\n(No Gate)", "CCSV\nFull"])
        axes[idx].set_ylabel("6-Axis Prediction RMSE (µm)")
        axes[idx].set_title(f"Dual-IMU Translation Ablation ({ph.capitalize()} Phase)")
        axes[idx].legend()
        axes[idx].grid(axis="y", alpha=0.3)

    fig.savefig(HERE / "fig2_dual_imu_translation.png", dpi=160)
    plt.close(fig)
    print("Saved fig2_dual_imu_translation.png")


if __name__ == "__main__":
    main()
