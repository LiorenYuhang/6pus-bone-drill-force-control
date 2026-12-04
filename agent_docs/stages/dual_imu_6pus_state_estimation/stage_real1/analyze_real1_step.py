"""Reusable Stage Real-1 Step 2/3/4 real-hardware analyzer, CSV exporter & plotter."""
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
    with path.open() as f:
        return [json.loads(line) for line in f if line.strip()]


def _rms(a) -> float:
    x = np.asarray(a, dtype=float)
    return float(np.sqrt(np.mean(x * x))) if len(x) else 0.0


def _pct(a, q: float) -> float:
    x = np.asarray(a, dtype=float)
    return float(np.percentile(x, q)) if len(x) else 0.0


def _rot_deg(mat) -> list[float]:
    if not mat:
        return [0.0, 0.0, 0.0]
    return Rotation.from_matrix(np.asarray(mat, dtype=float)).as_euler("xyz", degrees=True).tolist()


def load_merged(run_dir: Path) -> tuple[list[dict], dict]:
    rep = json.loads((run_dir / "experiment_report.json").read_text())
    p0 = np.asarray(rep["plan"]["initial_pose_m_rad"][:3], dtype=float)
    details = {r["command_seq"]: r for r in _load_jsonl(run_dir / "control/parent_reference_details.jsonl")}
    pcycles = {r["command_seq"]: r for r in _load_jsonl(run_dir / "control/parent_cycles.jsonl")}
    tracking = _load_jsonl(run_dir / "control/tracking.jsonl")
    t0_ns = next((r["ns"] for r in tracking if r.get("phase") == "stabilize"), tracking[0]["ns"])

    rows = []
    for tr in tracking:
        seq = tr.get("command_seq")
        det, cyc = details.get(seq, {}), pcycles.get(seq, {})
        att = det.get("attitude") or {}
        leg, vib = att.get("legacy") or {}, att.get("sim3_vibration") or {}
        b_rpy = _rot_deg(leg.get("base_rotation_mechanical"))
        p_err = [math.degrees(x) for x in leg.get("platform_error_world_rad", [0.0, 0.0, 0.0])]
        fk = tr.get("actual_pose_m_rad") or [float("nan")] * 6
        tgt = tr.get("target_pose_m_rad") or [float("nan")] * 6
        ab = vib.get("a_b_dyn_W") or [0.0, 0.0, 0.0]
        ap = vib.get("a_p_dyn_W") or [0.0, 0.0, 0.0]
        poff = [x * 1000.0 for x in (vib.get("p_offset_B") or [0.0, 0.0, 0.0])]
        age = cyc.get("imu_age_ms")
        imu_age = float(max(age.values(), default=0.0)) if isinstance(age, dict) else float(age or 0.0)
        par_ms = (cyc["work_end_ns"] - cyc["cycle_start_ns"]) * 1e-6 if "work_end_ns" in cyc else 0.0
        r = dict(
            t_s=(tr["ns"] - t0_ns) * 1e-9, seq=seq, phase=tr.get("phase"),
            mode=att.get("stage_d_mode") or (tr.get("attitude") or {}).get("stage_d_mode"),
            base_roll_deg=b_rpy[0], base_pitch_deg=b_rpy[1], base_yaw_deg=b_rpy[2],
            plat_err_roll_deg=p_err[0], plat_err_pitch_deg=p_err[1], plat_err_yaw_deg=p_err[2],
            tgt_x_mm=(tgt[0] - p0[0]) * 1000.0, tgt_y_mm=(tgt[1] - p0[1]) * 1000.0, tgt_z_mm=(tgt[2] - p0[2]) * 1000.0,
            fk_x_mm=(fk[0] - p0[0]) * 1000.0, fk_y_mm=(fk[1] - p0[1]) * 1000.0, fk_z_mm=(fk[2] - p0[2]) * 1000.0,
            req_x_mm=poff[0], req_y_mm=poff[1], req_z_mm=poff[2],
            a_b_x=ab[0], a_b_y=ab[1], a_b_z=ab[2], a_p_x=ap[0], a_p_y=ap[1], a_p_z=ap[2],
            sat=bool(att.get("reference_saturated", False)),
            parent_work_ms=par_ms, imu_age_ms=imu_age, child_cycle_ms=float(tr.get("cycle_ms", 0.0)),
            max_err_steps=max(abs(x) for x in tr.get("position_error_steps", [0.0])),
            max_cur_ma=max(abs(x) for x in tr.get("currents_ma", [0.0])),
        )
        for i in range(6):
            r[f"act_step_{i+1}"] = float(tr["actual_positions_steps"][i])
            r[f"err_step_{i+1}"] = float(tr["position_error_steps"][i])
        rows.append(r)
    return rows, rep


def _xyz_att_stats(sub: list[dict]) -> dict:
    if not sub:
        return {"n": 0}
    d = {"n": len(sub)}
    for ax in ("x", "y", "z"):
        ab = [r[f"a_b_{ax}"] for r in sub]
        ap = [r[f"a_p_{ax}"] for r in sub]
        rb, rp = _rms(ab), _rms(ap)
        d[f"a_b_{ax}_rms"] = round(rb, 4)
        d[f"a_p_{ax}_rms"] = round(rp, 4)
        d[f"a_b_{ax}_max"] = round(max(abs(v) for v in ab), 4)
        d[f"a_p_{ax}_max"] = round(max(abs(v) for v in ap), 4)
        d[f"xyz_acc_attenuation_{ax}_pct"] = round((1.0 - rp / rb) * 100.0, 2) if rb > 0.05 else None
        d[f"tgt_{ax}_max_mm"] = round(max(abs(r[f"tgt_{ax}_mm"]) for r in sub), 4)
        d[f"fk_{ax}_ptp_mm"] = round(max(r[f"fk_{ax}_mm"] for r in sub) - min(r[f"fk_{ax}_mm"] for r in sub), 4)
    for ax in ("roll", "pitch", "yaw"):
        br, pr = _rms([r[f"base_{ax}_deg"] for r in sub]), _rms([r[f"plat_err_{ax}_deg"] for r in sub])
        d[f"base_{ax}_rms_deg"] = round(br, 4)
        d[f"plat_err_{ax}_rms_deg"] = round(pr, 4)
        d[f"att_attenuation_{ax}_pct"] = round((1.0 - pr / br) * 100.0, 2) if br > 0.05 else None
    d["slider_ptp_steps"] = [round(max(r[f"act_step_{i}"] for r in sub) - min(r[f"act_step_{i}"] for r in sub), 2) for i in range(1, 7)]
    d["max_slider_ptp_steps"] = max(d["slider_ptp_steps"])
    d["max_track_err_steps"] = round(max(r["max_err_steps"] for r in sub), 3)
    d["max_current_ma"] = round(max(r["max_cur_ma"] for r in sub), 1)
    d["saturated_pct"] = round(100.0 * sum(1 for r in sub if r["sat"]) / len(sub), 2)
    return d


def summarize_run(rows: list[dict], rep: dict, run_dir: Path) -> dict:
    stab = [r for r in rows if r["phase"] == "stabilize"]
    base = [r for r in stab if r["mode"] == "legacy_attitude"]
    active = [r for r in stab if r["mode"] == "six_dof"]
    raw_dir = next((run_dir / "raw").glob("Stage_Real1_*"))
    raw_sum = json.loads((raw_dir / "summary.json").read_text())
    ch_sum = json.loads((run_dir / "control/child_health_summary.json").read_text())
    return dict(
        outcome=rep.get("outcome"), error=rep.get("error"),
        all_mode3_confirmed=rep.get("all_mode3_confirmed"),
        all_mode0_exit_confirmed=rep.get("all_mode0_exit_confirmed"),
        serial_closed=rep.get("serial_closed"),
        stages=rep.get("stages"),
        timing=dict(
            parent_work_ms_p50=round(_pct([r["parent_work_ms"] for r in rows], 50), 3),
            parent_work_ms_p95=round(_pct([r["parent_work_ms"] for r in rows], 95), 3),
            parent_work_ms_max=round(max(r["parent_work_ms"] for r in rows), 3),
            imu_age_ms_p95=round(_pct([r["imu_age_ms"] for r in rows], 95), 3),
            imu_age_ms_max=round(max(r["imu_age_ms"] for r in rows), 3),
            child_tx_timeouts=ch_sum["tx_timeouts"],
            child_max_wake_lateness_ms=round(ch_sum["max_wake_lateness_ns"] * 1e-6, 3),
            base_imu_max_gap_ms=round(raw_sum["maximum_callback_gap_ns"]["base_imu"] * 1e-6, 3),
            platform_imu_max_gap_ms=round(raw_sum["maximum_callback_gap_ns"]["platform_imu"] * 1e-6, 3),
        ),
        baseline=_xyz_att_stats(base),
        active_six_dof=_xyz_att_stats(active),
    )


def export_and_plot(rows: list[dict], summary: dict, run_dir: Path) -> None:
    out_dir = run_dir / "analysis"
    out_dir.mkdir(parents=True, exist_ok=True)
    with (out_dir / "control_50hz.csv").open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    (out_dir / "summary_metrics.json").write_text(json.dumps(summary, indent=2) + "\n")

    stab = [r for r in rows if r["phase"] == "stabilize"]
    t = [r["t_s"] for r in stab]
    fig, axes = plt.subplots(3, 1, figsize=(11, 8.5), sharex=True)
    for ax_n, col in (("x", "#1f77b4"), ("y", "#ff7f0e"), ("z", "#2ca02c")):
        axes[0].plot(t, [r[f"a_b_{ax_n}"] for r in stab], lw=1.0, alpha=0.8, label=f"Base a_{ax_n.upper()}")
        axes[0].plot(t, [r[f"a_p_{ax_n}"] for r in stab], lw=1.0, ls="--", label=f"Plat a_{ax_n.upper()}")
        axes[1].plot(t, [r[f"tgt_{ax_n}_mm"] for r in stab], lw=1.1, color=col, label=f"Cmd d{ax_n.upper()} [mm]")
        axes[1].plot(t, [r[f"fk_{ax_n}_mm"] for r in stab], lw=0.9, ls="--", color=col, alpha=0.7, label=f"FK d{ax_n.upper()} [mm]")
    for i in range(1, 7):
        axes[2].plot(t, [r[f"act_step_{i}"] - stab[0][f"act_step_{i}"] for r in stab], lw=0.9, label=f"dM{i}")
    for ax, yl in zip(axes, ("Dyn Accel [m/s^2]", "XYZ Offset [mm]", "Slider dStep")):
        ax.axvline(5.0, color="k", ls=":", lw=1.0)
        ax.set_ylabel(yl); ax.grid(True, alpha=0.3); ax.legend(ncol=6, fontsize=7.5)
    axes[0].set_title(f"{run_dir.name}: Base/Platform Accel, XYZ Command/FK, and 6-Axis Slider Motion")
    axes[-1].set_xlabel("Time since stabilize start [s]")
    fig.tight_layout()
    fig.savefig(out_dir / "fig_xyz_and_sliders.png", dpi=150)
    plt.close(fig)


def main() -> int:
    run_dir = Path(sys.argv[1]).resolve()
    rows, rep = load_merged(run_dir)
    summary = summarize_run(rows, rep, run_dir)
    export_and_plot(rows, summary, run_dir)
    print(json.dumps(summary, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
