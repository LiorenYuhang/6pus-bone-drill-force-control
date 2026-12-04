"""Independent raw-data loader & causal pairing for V3.1 Second-Round Scientific Audit.

Reads ONLY from raw hardware logs, calibration JSON, geometry YAML, and original online code.
Never reads any V1/V2/V3/V3.1 intermediate CSVs.
"""
from __future__ import annotations

from bisect import bisect_left
from dataclasses import dataclass
import json
import math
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
        if self.motion_start_ns is None or ts_ns < self.motion_start_ns:
            return "static"
        if self.transition_end_ns is not None and ts_ns < self.transition_end_ns:
            return "transition"
        if self.motion_end_ns is None or ts_ns < self.motion_end_ns:
            return "sustained"
        return "recovery"


def segment_motion_phases(feedback_rows: list[dict], health: dict, cues_rows: list[dict]) -> PhaseWindow:
    on_start_ns = int(health["measurement_start_ns"])
    on_end_ns = int(health["measurement_end_ns"])
    prompt_start_ns = on_start_ns + 2_000_000_000
    for c in cues_rows:
        if str(c.get("event", "")).lower() == "start":
            t = c.get("notification_ack_ns") or c.get("cue_ns")
            if t is not None:
                prompt_start_ns = min(int(t), on_start_ns + 2_000_000_000)
                break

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


def effective_sample_size(x: np.ndarray, max_lag: int = 40) -> float:
    """Compute effective sample size N_eff = N / (1 + 2 * sum(rho_k)) via initial positive sequence."""
    x = np.asarray(x, dtype=float)
    n = len(x)
    if n < 10:
        return float(n)
    xc = x - np.mean(x)
    var = float(np.dot(xc, xc))
    if var <= 1e-30:
        return float(n)
    tau = 1.0
    for k in range(1, min(max_lag, n // 4)):
        rho = float(np.dot(xc[k:], xc[:-k]) / var)
        if rho <= 0.0:
            break
        tau += 2.0 * rho
    return float(max(1.0, n / tau))


def block_bootstrap_ci(
    err_cand_m: np.ndarray,
    err_base_m: np.ndarray,
    block_ids: np.ndarray,
    n_boot: int = 3000,
    seed: int = 20261203,
) -> dict[str, float]:
    """Stationary / autocorrelation-adjusted block bootstrap 95% CI + effective independent blocks."""
    unique_blocks = np.unique(block_ids)
    n_blocks = len(unique_blocks)
    sq_c = [err_cand_m[block_ids == b] ** 2 for b in unique_blocks]
    sq_b = [err_base_m[block_ids == b] ** 2 for b in unique_blocks]
    counts = np.array([len(x) for x in sq_c], dtype=float)
    sum_c = np.array([float(np.sum(x)) for x in sq_c])
    sum_b = np.array([float(np.sum(x)) for x in sq_b])

    point_c = math.sqrt(float(np.sum(sum_c) / np.sum(counts)))
    point_b = math.sqrt(float(np.sum(sum_b) / np.sum(counts)))
    point_pct = (point_b - point_c) / point_b * 100.0

    blk_diff = np.array([math.sqrt(sb / cnt) - math.sqrt(sc / cnt) for sc, sb, cnt in zip(sum_c, sum_b, counts)])
    n_eff_blocks = effective_sample_size(blk_diff)

    if n_blocks < 2:
        return dict(gain_pct=point_pct, ci_lo=float("nan"), ci_hi=float("nan"), n_blocks=n_blocks, n_eff_blocks=n_eff_blocks)

    # Politis-Romano Stationary Bootstrap: mean macro-block length L = max(1, round(n_blocks / n_eff_blocks))
    mean_len = max(1.0, n_blocks / max(n_eff_blocks, 1.0))
    p_stop = 1.0 / mean_len

    rng = np.random.default_rng(seed)
    boot_pcts = np.empty(n_boot, dtype=float)
    for i in range(n_boot):
        idx = np.empty(n_blocks, dtype=np.int64)
        cur = int(rng.integers(0, n_blocks))
        for j in range(n_blocks):
            idx[j] = cur
            if rng.random() < p_stop:
                cur = int(rng.integers(0, n_blocks))
            else:
                cur = (cur + 1) % n_blocks
        tot = float(np.sum(counts[idx]))
        rc = math.sqrt(float(np.sum(sum_c[idx])) / tot)
        rb = math.sqrt(float(np.sum(sum_b[idx])) / tot)
        boot_pcts[i] = (rb - rc) / rb * 100.0
    lo, hi = np.percentile(boot_pcts, [2.5, 97.5])
    return dict(gain_pct=point_pct, ci_lo=float(lo), ci_hi=float(hi), n_blocks=n_blocks, n_eff_blocks=round(n_eff_blocks, 2))


def build_raw_replay_stream(session_name: str) -> tuple[list[tuple], dict[str, Any]]:
    """Strictly causal event stream using ONLY observer/force receipt times (zero future snapshot peeking)."""
    sdir = DATA_ROOT / SESSIONS[session_name]
    obs = sdir / "observer"
    raw_sub = list((sdir / "force/raw").iterdir())[0]

    imu_events = []
    for side, obs_fn, force_fn in (
        ("B", "imu_base.jsonl", "base_imu.jsonl"),
        ("P", "imu_platform.jsonl", "platform_imu.jsonl"),
    ):
        obs_rows = read_jsonl(obs / obs_fn)
        force_rows = read_jsonl(raw_sub / force_fn)
        recorded = {int(r["ros_header_ns"]): r for r in force_rows}
        # Causal initial clock offset from first 200 samples (~1s quiet) only
        init_diffs = [int(r["ros_now_ns"]) - int(r["monotonic_ns"]) for r in force_rows[:200]]
        offset_init = int(np.median(init_diffs)) if init_diffs else 0

        by_id = {}
        for r in obs_rows:
            if not (r.get("accel_available") and r.get("gyro_available")):
                continue
            h = int(r["header_ns"])
            fr = recorded.get(h)
            if fr:
                avail = int(fr["monotonic_ns"])
                src = avail - int(fr["ros_now_ns"] - h)
            else:
                avail = int(r["receive_ns"])
                src = h - offset_init
            avail = max(avail, src)
            by_id.setdefault(h, (avail, 0, side, src, h, np.asarray(r["gyro_rad_s"], float), np.asarray(r["accel_m_s2"], float)))
        imu_events.extend(by_id.values())

    fb_rows = read_jsonl(obs / "feedback.jsonl")
    fb_events = [(int(fb["monotonic_ns"]), 1, "J", fb) for fb in fb_rows]
    events = imu_events + fb_events
    events.sort(key=lambda x: (x[0], x[1]))
    return events, dict(fb_rows=fb_rows)


def load_raw_causal_pairs(session_name: str) -> tuple[list[dict[str, Any]], dict[str, Any]]:
    sdir = DATA_ROOT / SESSIONS[session_name]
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
    fb_sorted = sorted(fb_by_seq.values(), key=lambda r: int(r["monotonic_ns"]))

    pairs: list[dict[str, Any]] = []
    seen_targets: set[tuple[int, int]] = set()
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
        target_cycle = anchor_cycle + 1
        target_fb = fb_by_seq.get(target_cycle)
        if target_fb is None:
            continue
        target_ready_ns = int(target_fb["monotonic_ns"])
        fault_codes = target_fb["raw"].get("fault_codes", [0] * 6)
        rx_arr = [int(x) for x in target_fb["raw"]["per_axis_rx_done_monotonic_ns"]]
        q_meas_all = steps_to_meters(target_fb["raw"]["raw_steps"], geom)
        methods = pkt["methods"]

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
                anchor_ns=int(pkt["anchor_ns"]),
                anchor_cycle=anchor_cycle,
                consume_ns=consume_ns,
                target_cycle=target_cycle,
                target_rx_ns=target_rx_ns,
                target_ready_ns=target_ready_ns,
                q_meas_m=float(q_meas_all[ax]),
                online_cv_q_m=float(methods["encoder_cv"]["q_pred_m"][ax]),
                online_gyro_q_m=float(methods["dual_gyro"]["q_pred_m"][ax]),
                online_ccsv_q_m=float(methods["ccsv"]["q_pred_m"][ax]),
            ))
    return pairs, dict(phase_win=phase_win)
