"""Independent raw data loader, causal alignment, phase segmentation, and metrics."""
from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path
import sys
from typing import Any

import numpy as np
from scipy.spatial.transform import Rotation
import yaml

ROOT = Path("/home/lyapunov/6pus_bone_drill_force_control_state_estimation")
STAGES = ROOT / "agent_docs/stages/dual_imu_6pus_state_estimation"
for _p in (
    STAGES / "ccsv_online_v2_1_a072",
    STAGES / "state_feedback_research",
    STAGES / "stage_c",
    STAGES / "eskf_v1",
    ROOT / "bone_ws/src/pus6_kinematics",
):
    s = str(_p)
    if s not in sys.path:
        sys.path.insert(0, s)

from estimation import GeometryStream  # noqa: E402

DATA_ROOT = ROOT / "results/dual_imu_6pus_state_estimation"
CALIB_PATH = DATA_ROOT / "extrinsic_calibration/dual_imu_extrinsics_20261128_01.json"
GEOM_PATH = ROOT / "bone_ws/src/pus6_kinematics/config/6pus_geometry.yaml"

SESSIONS = {
    "A085": "ccsv_a085_live_20261203_100018_944331995",
    "A086_1": "ccsv_a086_live_20261203_101612_566833616",
    "A086_2": "ccsv_a086_live_20261203_101804_638407563",
    "A086_3": "ccsv_a086_live_20261203_101955_906582803",
}


def read_jsonl(path: Path) -> list[dict[str, Any]]:
    with path.open("r", encoding="utf-8") as f:
        return [json.loads(line) for line in f if line.strip()]


def load_geometry() -> dict[str, Any]:
    return yaml.safe_load(GEOM_PATH.read_text(encoding="utf-8"))


def load_calibration() -> dict[str, Any]:
    return json.loads(CALIB_PATH.read_text(encoding="utf-8"))


def make_kinematics():
    return GeometryStream(load_geometry()).baseline.kin


def steps_to_meters(raw_steps: np.ndarray, geom: dict[str, Any]) -> np.ndarray:
    act = geom["actuator"]
    home_m = np.asarray(act["operating_home_stroke_m"], dtype=float)
    home_steps = np.asarray(act["operating_home_raw_steps"], dtype=float)
    mps = float(act["meters_per_step"])
    return home_m + (np.asarray(raw_steps, dtype=float) - home_steps) * mps


@dataclass
class PhaseWindow:
    on_start_ns: int
    motion_start_ns: int | None
    motion_end_ns: int | None
    transition_end_ns: int | None
    on_end_ns: int

    def classify(self, ts_ns: int) -> str:
        if self.motion_start_ns is None:
            return "static"
        if ts_ns < self.motion_start_ns:
            return "static"
        if self.transition_end_ns is not None and ts_ns < self.transition_end_ns:
            return "transition"
        if self.motion_end_ns is None or ts_ns < self.motion_end_ns:
            return "sustained"
        return "recovery"


def segment_motion_phases(
    feedback_rows: list[dict[str, Any]],
    health: dict[str, Any],
    cues_rows: list[dict[str, Any]],
) -> PhaseWindow:
    """Independent implementation of encoder-based motion phase segmentation.

    Uses per-axis rx_done_monotonic_ns in a 200 ms trailing window to compute
    step spans, baseline quiet span + 2 steps threshold, >=2 axes for >=3 batches.
    """
    on_start_ns = int(health["measurement_start_ns"])
    on_end_ns = int(health["measurement_end_ns"])

    # First cue prompt time (start prompt)
    prompt_start_ns = on_start_ns + 2_000_000_000
    for c in cues_rows:
        if str(c.get("event", "")).lower() == "start":
            t = c.get("notification_ack_ns") or c.get("cue_ns")
            if t is not None:
                prompt_start_ns = min(int(t), on_start_ns + 2_000_000_000)
                break

    # Build per-batch (max_rx_ns, raw_steps[6])
    batches = []
    for fb in feedback_rows:
        raw = fb["raw"]
        if any(int(fc) != 0 for fc in raw.get("fault_codes", [0] * 6)):
            continue
        rx = np.asarray(raw["per_axis_rx_done_monotonic_ns"], dtype=np.int64)
        steps = np.asarray(raw["raw_steps"], dtype=np.int64)
        batches.append((int(np.max(rx)), steps))
    batches.sort(key=lambda x: x[0])

    times = np.array([b[0] for b in batches], dtype=np.int64)
    steps_arr = np.stack([b[1] for b in batches], axis=0)
    win_ns = 200_000_000
    spans = np.zeros_like(steps_arr)
    for i, t in enumerate(times):
        j0 = int(np.searchsorted(times, t - win_ns, side="left"))
        spans[i] = np.ptp(steps_arr[j0 : i + 1], axis=0)

    quiet_mask = (times >= on_start_ns + win_ns) & (times < prompt_start_ns)
    baseline = np.max(spans[quiet_mask], axis=0) if np.any(quiet_mask) else np.zeros(6, dtype=np.int64)
    thresh = baseline + 2

    after_end = on_end_ns + 10_000_000_000
    moving = (np.count_nonzero(spans > thresh, axis=1) >= 2) & (times >= on_start_ns) & (times < after_end)
    streaks = np.flatnonzero(moving[:-2] & moving[1:-1] & moving[2:])
    if len(streaks) == 0:
        return PhaseWindow(on_start_ns, None, None, None, on_end_ns)

    motion_start_ns = int(times[streaks[0]])
    last_ns = int(times[streaks[-1] + 2])
    valid_before_stop = times[times < after_end]
    motion_end_ns = last_ns if (len(valid_before_stop) and int(valid_before_stop[-1]) - last_ns >= 500_000_000) else None
    transition_end_ns = min(motion_start_ns + 400_000_000, min(motion_end_ns or on_end_ns, on_end_ns))
    return PhaseWindow(on_start_ns, motion_start_ns, motion_end_ns, transition_end_ns, on_end_ns)


def compute_metrics(err_m: np.ndarray) -> dict[str, float]:
    """Compute RMSE, MAE, Bias (pred - meas), P95 abs error in micrometers."""
    err_um = np.asarray(err_m, dtype=float) * 1e6
    if err_um.size == 0:
        return dict(n=0, rmse_um=float("nan"), mae_um=float("nan"), bias_um=float("nan"), p95_um=float("nan"))
    return dict(
        n=int(err_um.size),
        rmse_um=float(np.sqrt(np.mean(err_um ** 2))),
        mae_um=float(np.mean(np.abs(err_um))),
        bias_um=float(np.mean(err_um)),
        p95_um=float(np.percentile(np.abs(err_um), 95)),
    )


def newey_west_se(x: np.ndarray, max_lag: int | None = None) -> float:
    """HAC standard error for autocorrelated time series."""
    x = np.asarray(x, dtype=float)
    n = len(x)
    if n < 2:
        return float("nan")
    if max_lag is None:
        max_lag = max(1, int(round(n ** (1.0 / 3.0))))
    xc = x - np.mean(x)
    gamma0 = float(np.dot(xc, xc) / n)
    var = gamma0
    for lag in range(1, min(max_lag, n - 1) + 1):
        w = 1.0 - lag / (max_lag + 1.0)
        gamma_l = float(np.dot(xc[lag:], xc[:-lag]) / n)
        var += 2.0 * w * gamma_l
    return float(math.sqrt(max(0.0, var / n)))


def load_causal_pairs(session_name: str) -> tuple[list[dict[str, Any]], dict[str, Any]]:
    """Independently reconstruct causal (state, target_cycle, axis) pairs from raw observer logs."""
    sdir = DATA_ROOT / SESSIONS[session_name]
    obs = sdir / "observer"
    geom = load_geometry()
    kin = make_kinematics()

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
    fb_sorted = sorted(fb_by_seq.values(), key=lambda r: int(r["monotonic_ns"]))

    pairs: list[dict[str, Any]] = []
    seen_targets: set[tuple[int, int]] = set()
    valid_cycles = 0
    nonfault_axes = 0

    # Count non-fault axes in ON window
    for fb in fb_sorted:
        rx = fb["raw"]["per_axis_rx_done_monotonic_ns"]
        fcs = fb["raw"].get("fault_codes", [0] * 6)
        for ax in range(6):
            if int(fcs[ax]) == 0 and phase_win.on_start_ns <= int(rx[ax]) < phase_win.on_end_ns:
                nonfault_axes += 1

    for cyc in force_cycles:
        if cyc.get("experiment_phase") != "shadow_on" or not cyc.get("valid", False):
            continue
        valid_cycles += 1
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
        target_cycle = anchor_cycle + 1
        target_fb = fb_by_seq.get(target_cycle)
        if target_fb is None:
            continue

        target_ready_ns = int(target_fb["monotonic_ns"])
        fault_codes = target_fb["raw"].get("fault_codes", [0] * 6)
        rx_arr = [int(x) for x in target_fb["raw"]["per_axis_rx_done_monotonic_ns"]]
        q_meas_all = steps_to_meters(target_fb["raw"]["raw_steps"], geom)

        # Anchor pose from FK of anchor_cycle
        anchor_fb = fb_by_seq.get(anchor_cycle)
        if anchor_fb is None:
            continue
        q_anchor_m = steps_to_meters(anchor_fb["raw"]["raw_steps"], geom)
        pose0 = np.asarray(kin.forward_kinematics(q_anchor_m), dtype=float)
        p0 = pose0[:3]
        anchor_ns = int(pkt["anchor_ns"])

        methods = pkt["methods"]
        p_cv = np.asarray(methods["encoder_cv"]["p_BP_m"], dtype=float)
        p_ccsv = np.asarray(methods["ccsv"]["p_BP_m"], dtype=float)
        R_ccsv_euler = Rotation.from_quat(methods["ccsv"]["quat_BP_xyzw"]).as_euler("xyz")

        q_cv_all = np.asarray(methods["encoder_cv"]["q_pred_m"], dtype=float)
        q_gyro_all = np.asarray(methods["dual_gyro"]["q_pred_m"], dtype=float)
        q_ccsv_all = np.asarray(methods["ccsv"]["q_pred_m"], dtype=float)

        w_cv = float(pkt["w_cv"])
        w_trans = float(pkt["w_trans"])
        p_no_trans = p0 + w_cv * (p_cv - p0)
        q_no_trans_all = np.asarray(kin.inverse_kinematics(np.r_[p_no_trans, R_ccsv_euler]), dtype=float)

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
                session=session_name,
                axis=ax + 1,
                phase=phase_win.classify(target_rx_ns),
                state_ns=state_ns,
                anchor_ns=anchor_ns,
                anchor_cycle=anchor_cycle,
                consume_ns=consume_ns,
                target_cycle=target_cycle,
                target_rx_ns=target_rx_ns,
                target_ready_ns=target_ready_ns,
                lead_ms=(target_rx_ns - consume_ns) * 1e-6,
                q_meas_m=float(q_meas_all[ax]),
                encoder_cv_q_m=float(q_cv_all[ax]),
                dual_gyro_q_m=float(q_gyro_all[ax]),
                ccsv_q_m=float(q_ccsv_all[ax]),
                ccsv_no_trans_q_m=float(q_no_trans_all[ax]),
                w_cv=w_cv,
                w_rot=float(pkt["w_rot"]),
                w_trans=w_trans,
                p_cv_x=float(p_cv[0]),
                p_cv_y=float(p_cv[1]),
                p_cv_z=float(p_cv[2]),
                p_ccsv_x=float(p_ccsv[0]),
                p_ccsv_y=float(p_ccsv[1]),
                p_ccsv_z=float(p_ccsv[2]),
            ))

    meta = dict(
        session=session_name,
        valid_cycles=valid_cycles,
        common_axes=len(pairs),
        nonfault_axes=nonfault_axes,
        phase_win=phase_win,
    )
    return pairs, meta
