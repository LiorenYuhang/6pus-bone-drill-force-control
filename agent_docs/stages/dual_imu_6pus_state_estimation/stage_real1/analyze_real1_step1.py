"""Stage Real-1 Step 1 real-hardware analysis, CSV export, and plotting."""
from __future__ import annotations

import csv
import json
import math
from pathlib import Path
import sys
import numpy as np
from scipy.spatial.transform import Rotation
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


def _load_jsonl(path: Path) -> list[dict]:
    rows = []
    with path.open() as f:
        for line in f:
            if line.strip():
                rows.append(json.loads(line))
    return rows


def _rms(arr) -> float:
    a = np.asarray(arr, dtype=float)
    return float(np.sqrt(np.mean(a * a))) if len(a) else 0.0


def _pct(arr, q: float) -> float:
    a = np.asarray(arr, dtype=float)
    return float(np.percentile(a, q)) if len(a) else 0.0


def _att_deg(vec3) -> list[float]:
    return [float(math.degrees(x)) for x in vec3]


def _rot_deg(mat) -> list[float]:
    if not mat:
        return [0.0, 0.0, 0.0]
    return Rotation.from_matrix(np.asarray(mat, dtype=float)).as_euler("xyz", degrees=True).tolist()


def build_merged_50hz(run_dir: Path) -> tuple[list[dict], dict]:
    rep = json.loads((run_dir / "experiment_report.json").read_text())
    p0 = np.asarray(rep["plan"]["initial_pose_m_rad"][:3], dtype=float)
    details = {r["command_seq"]: r for r in _load_jsonl(run_dir / "control/parent_reference_details.jsonl")}
    pcycles = {r["command_seq"]: r for r in _load_jsonl(run_dir / "control/parent_cycles.jsonl")}
    tracking = _load_jsonl(run_dir / "control/tracking.jsonl")
    t0_ns = next((r["ns"] for r in tracking if r.get("phase") == "stabilize"), tracking[0]["ns"])

    merged = []
    for tr in tracking:
        seq = tr.get("command_seq")
        det = details.get(seq, {})
        att = det.get("attitude") or {}
        cyc = pcycles.get(seq, {})
        leg = att.get("legacy") or {}
        vib = att.get("sim3_vibration") or {}
        sh = att.get("real1_shadow") or {}
        t_s = (tr["ns"] - t0_ns) * 1e-9
        base_rpy = _rot_deg(leg.get("base_rotation_mechanical"))
        plat_err = _att_deg(leg.get("platform_error_world_rad", [0.0, 0.0, 0.0]))
        ladrc_res = _att_deg(leg.get("ladrc_residual_rad", [0.0, 0.0, 0.0]))
        fk_pose = tr.get("actual_pose_m_rad") or [float("nan")] * 6
        tgt_pose = tr.get("target_pose_m_rad") or [float("nan")] * 6
        sh_req = sh.get("shadow_requested_p_m")
        sh_coord = sh.get("shadow_coordinated_pose_m_rad")
        sh_req_off_mm = ((np.asarray(sh_req) - p0) * 1000.0).tolist() if sh_req else [0.0, 0.0, 0.0]
        sh_coord_off_mm = ((np.asarray(sh_coord[:3]) - p0) * 1000.0).tolist() if sh_coord else [0.0, 0.0, 0.0]
        a_b = vib.get("a_b_dyn_W") or [0.0, 0.0, 0.0]
        a_p = vib.get("a_p_dyn_W") or [0.0, 0.0, 0.0]
        p_ff = [x * 1000.0 for x in (vib.get("p_ff_W") or [0.0, 0.0, 0.0])]
        p_fb = [x * 1000.0 for x in (vib.get("p_fb_W") or [0.0, 0.0, 0.0])]
        p_off_b = [x * 1000.0 for x in (vib.get("p_offset_B") or [0.0, 0.0, 0.0])]
        sh_dsteps = sh.get("shadow_delta_steps_vs_dispatched") or [0.0] * 6
        ref_ms = (cyc["reference_end_ns"] - cyc["reference_start_ns"]) * 1e-6 if "reference_end_ns" in cyc else 0.0
        par_ms = (cyc["work_end_ns"] - cyc["cycle_start_ns"]) * 1e-6 if "work_end_ns" in cyc else 0.0
        row = dict(
            t_s=t_s, command_seq=seq, phase=tr.get("phase"),
            mode=att.get("stage_d_mode") or (tr.get("attitude") or {}).get("stage_d_mode"),
            stage_elapsed_s=float(att.get("stage_d_elapsed_s", 0.0)),
            base_roll_deg=base_rpy[0], base_pitch_deg=base_rpy[1], base_yaw_deg=base_rpy[2],
            plat_err_roll_deg=plat_err[0], plat_err_pitch_deg=plat_err[1], plat_err_yaw_deg=plat_err[2],
            ladrc_roll_deg=ladrc_res[0], ladrc_pitch_deg=ladrc_res[1], ladrc_yaw_deg=ladrc_res[2],
            fk_x_mm=(fk_pose[0] - p0[0]) * 1000.0, fk_y_mm=(fk_pose[1] - p0[1]) * 1000.0, fk_z_mm=(fk_pose[2] - p0[2]) * 1000.0,
            fk_roll_deg=math.degrees(fk_pose[3]), fk_pitch_deg=math.degrees(fk_pose[4]), fk_yaw_deg=math.degrees(fk_pose[5]),
            tgt_x_mm=(tgt_pose[0] - p0[0]) * 1000.0, tgt_y_mm=(tgt_pose[1] - p0[1]) * 1000.0, tgt_z_mm=(tgt_pose[2] - p0[2]) * 1000.0,
            a_b_x=a_b[0], a_b_y=a_b[1], a_b_z=a_b[2], a_p_x=a_p[0], a_p_y=a_p[1], a_p_z=a_p[2],
            p_ff_x_mm=p_ff[0], p_ff_y_mm=p_ff[1], p_ff_z_mm=p_ff[2],
            p_fb_x_mm=p_fb[0], p_fb_y_mm=p_fb[1], p_fb_z_mm=p_fb[2],
            p_off_b_x_mm=p_off_b[0], p_off_b_y_mm=p_off_b[1], p_off_b_z_mm=p_off_b[2],
            sh_req_x_mm=sh_req_off_mm[0], sh_req_y_mm=sh_req_off_mm[1], sh_req_z_mm=sh_req_off_mm[2],
            sh_coord_x_mm=sh_coord_off_mm[0], sh_coord_y_mm=sh_coord_off_mm[1], sh_coord_z_mm=sh_coord_off_mm[2],
            disp_p_err_m=float(sh.get("dispatched_p_error_from_p0_m", 0.0)),
            sh_locked=bool(sh.get("shadow_mode_locked", False)),
            sh_sat=bool(sh.get("shadow_saturated", False)),
            sh_in_bounds=bool(sh.get("shadow_within_stroke_bounds", True)),
            sh_compute_ms=float(sh.get("shadow_compute_ns", 0)) * 1e-6,
            ref_compute_ms=ref_ms, parent_work_ms=par_ms,
            imu_age_ms=float(max((cyc.get("imu_age_ms") or {}).values(), default=0.0)) if isinstance(cyc.get("imu_age_ms"), dict) else float(cyc.get("imu_age_ms", 0.0)),
            child_cycle_ms=float(tr.get("cycle_ms", 0.0)),
            wake_lateness_ms=float(tr.get("wake_lateness_ns", 0.0)) * 1e-6,
            max_abs_err_steps=max(abs(x) for x in tr.get("position_error_steps", [0.0])),
            max_current_ma=max(abs(x) for x in tr.get("currents_ma", [0.0])),
        )
        for i in range(6):
            row[f"tgt_step_{i+1}"] = float(tr["target_positions_steps"][i])
            row[f"act_step_{i+1}"] = float(tr["actual_positions_steps"][i])
            row[f"err_step_{i+1}"] = float(tr["position_error_steps"][i])
            row[f"cur_ma_{i+1}"] = float(tr["currents_ma"][i])
            row[f"force_g_{i+1}"] = float(tr["force_2c_g"][i])
            row[f"sh_dstep_{i+1}"] = float(sh_dsteps[i])
        merged.append(row)
    return merged, rep


def _win_stats(rows: list[dict]) -> dict:
    if not rows:
        return {"n": 0}
    out = {"n": len(rows)}
    for ax in ("roll", "pitch", "yaw"):
        b = [r[f"base_{ax}_deg"] for r in rows]
        p = [r[f"plat_err_{ax}_deg"] for r in rows]
        b_rms, p_rms = _rms(b), _rms(p)
        out[f"base_{ax}_rms_deg"] = round(b_rms, 4)
        out[f"base_{ax}_max_deg"] = round(max(abs(x) for x in b), 4)
        out[f"plat_err_{ax}_rms_deg"] = round(p_rms, 4)
        out[f"plat_err_{ax}_max_deg"] = round(max(abs(x) for x in p), 4)
        out[f"attenuation_{ax}_pct"] = round((1.0 - p_rms / b_rms) * 100.0, 2) if b_rms > 0.05 else None
    for ax in ("x", "y", "z"):
        ab = [r[f"a_b_{ax}"] for r in rows]
        req = [r[f"sh_req_{ax}_mm"] for r in rows]
        crd = [r[f"sh_coord_{ax}_mm"] for r in rows]
        out[f"a_b_{ax}_rms_m_s2"] = round(_rms(ab), 4)
        out[f"a_b_{ax}_max_m_s2"] = round(max(abs(x) for x in ab), 4)
        out[f"sh_req_{ax}_rms_mm"] = round(_rms(req), 4)
        out[f"sh_req_{ax}_max_mm"] = round(max(abs(x) for x in req), 4)
        out[f"sh_coord_{ax}_rms_mm"] = round(_rms(crd), 4)
        out[f"sh_coord_{ax}_max_mm"] = round(max(abs(x) for x in crd), 4)
    out["max_sh_delta_steps"] = round(max(max(abs(r[f"sh_dstep_{i}"]) for i in range(1, 7)) for r in rows), 3)
    out["sh_saturated_pct"] = round(100.0 * sum(1 for r in rows if r["sh_sat"]) / len(rows), 2)
    out["sh_all_in_stroke_bounds"] = all(r["sh_in_bounds"] for r in rows)
    out["max_track_err_steps"] = round(max(r["max_abs_err_steps"] for r in rows), 3)
    out["max_current_ma"] = round(max(r["max_current_ma"] for r in rows), 1)
    return out


def compute_summary(merged: list[dict], rep: dict, run_dir: Path) -> dict:
    stab = [r for r in merged if r["phase"] == "stabilize"]
    w_base = [r for r in stab if 0.0 <= r["t_s"] < 5.0]
    w_still = [r for r in stab if 5.0 <= r["t_s"] < 15.0]
    w_dist = [r for r in stab if 15.0 <= r["t_s"] < 22.0]
    w_tail = [r for r in stab if 22.0 <= r["t_s"] <= 25.5]
    w_fhold = [r for r in merged if r["phase"] == "final_hold"]
    raw_dir = next((run_dir / "raw").glob("Stage_Real1_*"))
    raw_sum = json.loads((raw_dir / "summary.json").read_text())
    ch_sum = json.loads((run_dir / "control/child_health_summary.json").read_text())
    est_sum = json.loads((run_dir / "estimator/health.json").read_text())

    fhold_ax = {}
    if w_fhold:
        for i in range(1, 7):
            errs = [r[f"err_step_{i}"] for r in w_fhold]
            fhold_ax[f"axis_{i}"] = dict(
                start_err_steps=round(errs[0], 3),
                end_err_steps=round(errs[-1], 3),
                min_err_steps=round(min(errs), 3),
                max_err_steps=round(max(errs), 3),
                pct_within_2steps=round(100.0 * sum(1 for e in errs if abs(e) <= 2.0) / len(errs), 1),
            )
    sh_stab = [r for r in stab if r["sh_locked"]]
    return dict(
        outcome=rep.get("outcome"), error=rep.get("error"),
        all_mode3_confirmed=rep.get("all_mode3_confirmed"),
        all_mode0_exit_confirmed=rep.get("all_mode0_exit_confirmed"),
        serial_closed=rep.get("serial_closed"),
        stages=rep.get("stages"),
        hardware_write_count=rep.get("hardware_write_count"),
        shadow_audit=dict(
            stabilize_rows=len(stab), shadow_locked_rows=len(sh_stab),
            max_dispatched_p_error_from_p0_m=max((abs(r["disp_p_err_m"]) for r in stab), default=0.0),
            max_tgt_xyz_from_p0_mm=round(max((max(abs(r["tgt_x_mm"]), abs(r["tgt_y_mm"]), abs(r["tgt_z_mm"])) for r in stab), default=0.0), 6),
            all_shadow_within_stroke=all(r["sh_in_bounds"] for r in sh_stab),
        ),
        timing_health=dict(
            parent_work_ms_p50=round(_pct([r["parent_work_ms"] for r in merged], 50), 3),
            parent_work_ms_p95=round(_pct([r["parent_work_ms"] for r in merged], 95), 3),
            parent_work_ms_max=round(max(r["parent_work_ms"] for r in merged), 3),
            shadow_compute_ms_p50=round(_pct([r["sh_compute_ms"] for r in sh_stab], 50), 3),
            shadow_compute_ms_max=round(max((r["sh_compute_ms"] for r in sh_stab), default=0.0), 3),
            imu_age_ms_p95=round(_pct([r["imu_age_ms"] for r in merged], 95), 3),
            imu_age_ms_max=round(max(r["imu_age_ms"] for r in merged), 3),
            child_cycle_ms_p95=round(_pct([r["child_cycle_ms"] for r in merged], 95), 3),
            child_cycle_ms_max=round(max(r["child_cycle_ms"] for r in merged), 3),
            child_max_wake_lateness_ms=round(ch_sum["max_wake_lateness_ns"] * 1e-6, 3),
            child_tx_timeouts=ch_sum["tx_timeouts"],
            base_imu_frames=raw_sum["received"]["base_imu"],
            platform_imu_frames=raw_sum["received"]["platform_imu"],
            base_imu_max_gap_ms=round(raw_sum["maximum_callback_gap_ns"]["base_imu"] * 1e-6, 3),
            platform_imu_max_gap_ms=round(raw_sum["maximum_callback_gap_ns"]["platform_imu"] * 1e-6, 3),
            estimator_frames=est_sum["output_count"],
        ),
        windows=dict(
            baseline_0_5s=_win_stats(w_base),
            stationary_shadow_5_15s=_win_stats(w_still),
            handheld_disturb_15_22s=_win_stats(w_dist),
            pre_runout_22_25s=_win_stats(w_tail),
            full_stabilize_0_25s=_win_stats(stab),
        ),
        final_hold_detail=dict(n_rows=len(w_fhold), axes=fhold_ax),
    )


def export_csvs(merged: list[dict], run_dir: Path, out_dir: Path) -> None:
    out_dir.mkdir(parents=True, exist_ok=True)
    if merged:
        fields = list(merged[0].keys())
        with (out_dir / "step1_control_shadow_50hz.csv").open("w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=fields)
            w.writeheader()
            w.writerows(merged)

    raw_dir = next((run_dir / "raw").glob("Stage_Real1_*"))
    base_rows = _load_jsonl(raw_dir / "base_imu.jsonl")
    plat_rows = _load_jsonl(raw_dir / "platform_imu.jsonl")
    t0_ns = base_rows[0]["monotonic_ns"]
    n = min(len(base_rows), len(plat_rows))
    cols = [
        "t_imu_s", "base_rx_ns", "plat_rx_ns",
        "base_ax", "base_ay", "base_az", "base_gx", "base_gy", "base_gz",
        "plat_ax", "plat_ay", "plat_az", "plat_gx", "plat_gy", "plat_gz",
    ]
    with (out_dir / "step1_imu_200hz.csv").open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(cols)
        for i in range(n):
            b, p = base_rows[i], plat_rows[i]
            ba, bg = b["raw"]["linear_acceleration"], b["raw"]["angular_velocity"]
            pa, pg = p["raw"]["linear_acceleration"], p["raw"]["angular_velocity"]
            w.writerow([
                round((b["monotonic_ns"] - t0_ns) * 1e-9, 6),
                b["monotonic_ns"], p["monotonic_ns"],
                ba["x"], ba["y"], ba["z"], bg["x"], bg["y"], bg["z"],
                pa["x"], pa["y"], pa["z"], pg["x"], pg["y"], pg["z"],
            ])


def _shade_windows(ax) -> None:
    ax.axvspan(0, 5, color="#e8f4f8", alpha=0.5, label="Baseline (0-5s)")
    ax.axvspan(5, 15, color="#eef8e8", alpha=0.5, label="Still Shadow (5-15s)")
    ax.axvspan(15, 22, color="#fff3e0", alpha=0.5, label="Handheld (15-22s)")
    ax.axvspan(22, 25, color="#f3e5f5", alpha=0.4, label="Pre-runout (22-25s)")


def plot_fig1_fig2(merged: list[dict], out_dir: Path) -> None:
    stab = [r for r in merged if r["phase"] == "stabilize"]
    t = [r["t_s"] for r in stab]

    fig, axes = plt.subplots(3, 1, figsize=(11, 8), sharex=True)
    for ax_i, (name, lbl) in enumerate([("roll", "Roll [deg]"), ("pitch", "Pitch [deg]"), ("yaw", "Yaw [deg]")]):
        ax = axes[ax_i]
        _shade_windows(ax)
        ax.plot(t, [r[f"base_{name}_deg"] for r in stab], label="Base IMU disturbance", lw=1.2, color="#1f77b4")
        ax.plot(t, [r[f"plat_err_{name}_deg"] for r in stab], label="Platform world error", lw=1.2, color="#d62728")
        ax.set_ylabel(lbl)
        ax.grid(True, alpha=0.3)
        if ax_i == 0:
            ax.legend(loc="upper left", ncol=3, fontsize=8)
    axes[0].set_title("Stage Real-1 Step 1: Original Force Attitude Stabilization (Base vs Platform Error)")
    axes[-1].set_xlabel("Time since stabilize start [s]")
    fig.tight_layout()
    fig.savefig(out_dir / "fig1_attitude_stabilization.png", dpi=150)
    plt.close(fig)

    fig, axes = plt.subplots(3, 2, figsize=(13, 8), sharex="col")
    for i, ax_name in enumerate(("x", "y", "z")):
        a0, a1 = axes[i, 0], axes[i, 1]
        _shade_windows(a0)
        a0.plot(t, [r[f"a_b_{ax_name}"] for r in stab], lw=1.0, color="#2ca02c", label=f"Base a_dyn_{ax_name.upper()} [m/s^2]")
        a0.set_ylabel(f"a_b_{ax_name.upper()} [m/s^2]")
        a0.grid(True, alpha=0.3)
        _shade_windows(a1)
        a1.plot(t, [r[f"sh_req_{ax_name}_mm"] for r in stab], lw=1.1, color="#ff7f0e", label="Shadow requested [mm]")
        a1.plot(t, [r[f"sh_coord_{ax_name}_mm"] for r in stab], lw=1.1, color="#1f77b4", label="Shadow coordinated [mm]")
        a1.plot(t, [r[f"tgt_{ax_name}_mm"] for r in stab], lw=1.0, ls="--", color="black", label="Dispatched XYZ (0 mm)")
        a1.set_ylabel(f"d{ax_name.upper()} [mm]")
        a1.grid(True, alpha=0.3)
        if i == 0:
            a1.legend(loc="upper left", ncol=2, fontsize=8)
    axes[0, 0].set_title("Base Dynamic Linear Acceleration (World Frame)")
    axes[0, 1].set_title("XYZ Shadow Compensation Request vs Dispatched (Hard-Locked 0 mm)")
    axes[-1, 0].set_xlabel("Time [s]")
    axes[-1, 1].set_xlabel("Time [s]")
    fig.tight_layout()
    fig.savefig(out_dir / "fig2_xyz_shadow_request.png", dpi=150)
    plt.close(fig)


def plot_fig3_fig4(merged: list[dict], out_dir: Path) -> None:
    t_all = [r["t_s"] for r in merged]
    stab = [r for r in merged if r["phase"] == "stabilize"]
    t_st = [r["t_s"] for r in stab]

    fig, axes = plt.subplots(3, 1, figsize=(12, 8.5), sharex=True)
    for i in range(1, 7):
        axes[0].plot(t_all, [r[f"act_step_{i}"] for r in merged], lw=1.0, label=f"M{i} act")
        axes[1].plot(t_all, [r[f"err_step_{i}"] for r in merged], lw=1.0, label=f"M{i} err")
    axes[0].set_ylabel("Motor pos [steps]"); axes[0].legend(ncol=6, fontsize=8); axes[0].grid(True, alpha=0.3)
    axes[1].axhline(2.0, color="r", ls="--", lw=0.8); axes[1].axhline(-2.0, color="r", ls="--", lw=0.8)
    axes[1].set_ylabel("Track err [steps]"); axes[1].legend(ncol=6, fontsize=8); axes[1].grid(True, alpha=0.3)
    for i in range(1, 7):
        axes[2].plot(t_st, [r[f"sh_dstep_{i}"] for r in stab], lw=1.0, label=f"M{i} shadow_dstep")
    axes[2].set_ylabel("Shadow dStep"); axes[2].set_xlabel("Time since stabilize start [s]")
    axes[2].legend(ncol=6, fontsize=8); axes[2].grid(True, alpha=0.3)
    axes[0].set_title("6-Axis Encoders, Tracking Error (+/-2 step final_hold tol), & Shadow Motor Delta Steps")
    fig.tight_layout()
    fig.savefig(out_dir / "fig3_motors_shadow_and_final_hold.png", dpi=150)
    plt.close(fig)

    fig, axes = plt.subplots(3, 1, figsize=(11, 7), sharex=True)
    axes[0].plot(t_all, [r["parent_work_ms"] for r in merged], lw=0.9, label="Parent work [ms]")
    axes[0].plot(t_st, [r["sh_compute_ms"] for r in stab], lw=0.9, label="Shadow coord [ms]")
    axes[0].set_ylabel("Compute [ms]"); axes[0].legend(); axes[0].grid(True, alpha=0.3)
    axes[1].plot(t_all, [r["imu_age_ms"] for r in merged], lw=0.9, color="#d62728", label="IMU age [ms]")
    axes[1].axhline(100.0, color="k", ls="--", lw=0.8, label="100ms hard limit")
    axes[1].set_ylabel("IMU age [ms]"); axes[1].legend(); axes[1].grid(True, alpha=0.3)
    axes[2].plot(t_all, [r["child_cycle_ms"] for r in merged], lw=0.9, color="#2ca02c", label="Child UART cycle [ms]")
    axes[2].set_ylabel("Child [ms]"); axes[2].set_xlabel("Time [s]"); axes[2].legend(); axes[2].grid(True, alpha=0.3)
    axes[0].set_title("Real-Time Execution Health (50 Hz Control Chain on NUC13)")
    fig.tight_layout()
    fig.savefig(out_dir / "fig4_realtime_timing_health.png", dpi=150)
    plt.close(fig)


def main() -> int:
    run_dir = Path(sys.argv[1]).resolve()
    out_dir = run_dir / "analysis"
    merged, rep = build_merged_50hz(run_dir)
    summary = compute_summary(merged, rep, run_dir)
    export_csvs(merged, run_dir, out_dir)
    plot_fig1_fig2(merged, out_dir)
    plot_fig3_fig4(merged, out_dir)
    (out_dir / "step1_summary_metrics.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(json.dumps(summary, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
