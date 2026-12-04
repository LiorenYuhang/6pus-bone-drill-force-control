"""Read-only replay at the original A08 scored state and target timestamps."""
from __future__ import annotations

from bisect import bisect_left
import csv
from dataclasses import dataclass
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
STAGES = ROOT / "agent_docs/stages/dual_imu_6pus_state_estimation"
sys.path.insert(0, str(STAGES / "ccsv_online_v2_1_a072"))
import bootstrap_v2

import numpy as np
from scipy.spatial.transform import Rotation
import yaml

from calibration_cases import load
from model import inputs, mechanical, pose
from online_estimator_v2 import CcsvOnlineEstimatorV2


DATA_ROOT = ROOT / "results/dual_imu_6pus_state_estimation"
SESSIONS = {
    "A085": "ccsv_a085_live_20261203_100018_944331995",
    "A086_1": "ccsv_a086_live_20261203_101612_566833616",
    "A086_2": "ccsv_a086_live_20261203_101804_638407563",
    "A086_3": "ccsv_a086_live_20261203_101955_906582803",
}
METHOD_COLUMNS = ("encoder_cv", "dual_gyro", "ccsv", "ccsv_no_trans")
PHASES = ("static", "transition", "sustained", "recovery")
AGE_LIMIT_NS = 25_000_000


def rows(path):
    import json
    with path.open() as stream:
        return [json.loads(line) for line in stream]


def array3(d):
    return tuple(d[k] for k in "xyz")


@dataclass
class Session:
    name: str
    batches: list
    imu: list
    states: list
    pairs: list
    anchor_index: dict
    geometry: dict
    anchors: dict
    quiet_base_accel: np.ndarray
    manifest: dict


class GeometryCache:
    """Cache only the calibration-independent, causal FK/axis fits."""
    def __init__(self, anchors, axes):
        self.anchors = anchors
        self.axes = axes

    def ingest(self, event, origin):
        _ = origin
        anchor, variance = self.anchors[event["monotonic_ns"]]
        for axis, value in zip(self.axes, variance):
            axis.slope_variance = value
        return anchor


def imu_events(force, observer, packets, key):
    # Force collector timestamps are an independent receipt proxy. Where a
    # shadow packet certifies the source identity, bound its replay arrival by
    # its first use and prior distinct identity. The payload is always raw.
    recorded = {r["ros_header_ns"]: r for r in force}
    offset = int(np.median([r["ros_now_ns"]-r["monotonic_ns"] for r in force]))
    used = {}
    for p in packets:
        identity = p["imu_source_id_ns"][key]
        used.setdefault(identity, (int(p["stamp_ns"]), int(p["imu_source_ns"][key])))
    if not set(used).issubset(r["header_ns"] for r in observer):
        raise ValueError(f"{key}: unavailable raw shadow source payload")
    identities = sorted(used)
    event_by_id = {}
    for r in observer:
        if not (r["accel_available"] and r["gyro_available"]):
            continue
        h = int(r["header_ns"])
        force_record = recorded.get(h)
        if force_record:
            g, a = (array3(force_record["raw"][channel]) for channel in ("angular_velocity", "linear_acceleration"))
            if not (np.allclose(g, r["gyro_rad_s"], rtol=0, atol=1e-12)
                    and np.allclose(a, r["accel_m_s2"], rtol=0, atol=1e-12)):
                raise ValueError(f"{key}: payload mismatch at IMU identity {h}")
            available = int(force_record["monotonic_ns"])
            source = available - int(force_record["ros_now_ns"]-h)
        else:
            available, source = int(r["receive_ns"]), h-offset
        previous = bisect_left(identities, h)-1
        lower = used[identities[previous]][0]+1 if previous >= 0 else 0
        if h in used:
            stop, source = used[h]
            available = stop if key == "B" else min(available, stop)
        available = max(available, lower, source)
        # Fallback proxy may lag one source behind. Never admit it before the
        # previous observed shadow identity or out of its source order.
        event_by_id.setdefault(h, (available, source, key, h, tuple(r["gyro_rad_s"]), tuple(r["accel_m_s2"])))
    return list(event_by_id.values()), dict(observed=len(observer), unique=len(event_by_id),
                                           force_payload_matches=sum(h in recorded for h in event_by_id),
                                           shadow_source_identities=len(used))


def load_session(name, calibration):
    path = DATA_ROOT / SESSIONS[name]
    geometry = yaml.safe_load(bootstrap_v2.DEFAULT_GEOMETRY.read_text())
    structure, = (path / "force/raw").iterdir()
    force = {p.stem: rows(p) for p in sorted(structure.glob("*.jsonl"))}
    observer = {p.stem: rows(p) for p in sorted((path/"observer").glob("*.jsonl"))}
    shadow_inputs = rows(path / "force/control/a082_force_cycles.jsonl")
    force_perf = rows(path / "force/control/child_perf_cycles.jsonl")
    summary = load(path / "a085_analysis/summary.json")
    with (path / "translation_ablation/paired_output_ablation.csv").open(newline="") as stream:
        paired = list(csv.DictReader(stream))
    packets = [r["packet"] for r in observer["snapshots"] if r["packet"]["shadow_valid"]]
    states_all = {p["stamp_ns"]: p for p in packets}
    pairs = [{**row, **{k: int(row[k]) for k in
                        ("axis", "state_ns", "anchor_cycle", "target_cycle", "consume_ns", "target_rx_ns", "target_ready_ns")},
              **{k: float(row[k]) for k in ("q_meas_m", *[f"{m}_q_m" for m in METHOD_COLUMNS])}}
             for row in paired]
    assert len({(r["target_cycle"], r["axis"]) for r in pairs}) == len(pairs) == summary["prediction"]["common_axes"]
    feedback = {r["raw"]["uart_cycle_sequence"]: r for r in observer["feedback"]}
    native = {p["encoder_cycle"]: (p["anchor_ns"], tuple(p["encoder_rx_ns"])) for p in packets}
    states = sorted({r["state_ns"] for r in pairs})
    state_index = {t: i for i, t in enumerate(states)}
    for r in pairs:
        assert r["state_ns"] <= r["consume_ns"] < r["target_rx_ns"] <= r["target_ready_ns"]
        packet = states_all[r["state_ns"]]
        assert r["anchor_cycle"] == packet["encoder_cycle"] < r["target_cycle"]
        r["index"] = state_index[r["state_ns"]]
        target = feedback[r["target_cycle"]]
        assert target["raw"]["per_axis_rx_done_monotonic_ns"][r["axis"]-1] == r["target_rx_ns"]
        cfg = geometry["actuator"]
        axis = r["axis"]-1
        target_pos = cfg["operating_home_stroke_m"][axis] + cfg["meters_per_step"] * (
            target["raw"]["raw_steps"][axis] - cfg["operating_home_raw_steps"][axis])
        assert abs(target_pos - r["q_meas_m"]) < 1e-12
    # Native packets certify exact encoder admission time for these batches.
    # For unlogged anchors, use the independent subscriber receipt proxy.
    force_batches = {r["raw"]["uart_cycle_sequence"]: r for r in force["joint_feedback"]}
    batches = []
    for cycle, packet in feedback.items():
        axis_rx = tuple(packet["raw"]["per_axis_rx_done_monotonic_ns"])
        true = native.get(cycle)
        if cycle in force_batches:
            raw = force_batches[cycle]["raw"]
            assert all(raw[k] == packet["raw"][k] for k in ("per_axis_rx_done_monotonic_ns", "raw_steps", "fault_codes"))
        if true:
            assert axis_rx == true[1]
            available = true[0]
        else:
            available = packet["monotonic_ns"]
        if max(axis_rx) > available or any(packet["raw"]["fault_codes"]):
            continue
        batches.append((available, {"monotonic_ns": available, "raw": packet["raw"]}))
    # Proxy-only observations must remain in increasing UART cycle order.
    batches.sort(key=lambda r: r[1]["raw"]["uart_cycle_sequence"])
    admitted = []
    for t, row in batches:
        if admitted and admitted[-1][0] >= t:
            if row["raw"]["uart_cycle_sequence"] not in native:
                continue
            while admitted and admitted[-1][0] >= t:
                if admitted[-1][1]["raw"]["uart_cycle_sequence"] in native:
                    raise ValueError("conflicting true anchor ordering")
                admitted.pop()
        admitted.append((t, row))
    batches = admitted
    imu = []
    manifest = dict(path=str(path), force_counts={k: len(v) for k, v in force.items()},
                    observer_counts={k: len(v) for k, v in observer.items()}, force_cycles=len(force_perf),
                    force_shadow_cycles=len(shadow_inputs), paired_axes=len(pairs), query_states=len(states),
                    recorded_nonfaulted_axes=summary["prediction"]["recorded_nonfaulted_axes"],
                    possible_by_phase={s: v["recorded_nonfaulted_axes"] for s,v in summary["prediction"]["segments"].items()},
                    possible_by_axis={s: {int(a): v["recorded_nonfaulted_axes"] for a, v in g["by_axis"].items()}
                                      for s,g in summary["prediction"]["segments"].items()},
                    windows_ns=summary["phase_intervals_ns"], window_ns=summary["window_ns"],
                    raw_batches_using_certified_shadow_admission=sum(r["raw"]["uart_cycle_sequence"] in native for _, r in batches),
                    raw_batches_using_observer_proxy=sum(r["raw"]["uart_cycle_sequence"] not in native for _, r in batches))
    for side, key in (("base", "B"), ("platform", "P")):
        events, manifest[side] = imu_events(force[f"{side}_imu"], observer[f"imu_{side}"], packets, key)
        imu.extend(events)
    frozen = CcsvOnlineEstimatorV2(calibration, geometry)
    origin = batches[0][0]
    # Use the same geometry update order and per-axis slope variance as CCSV.
    anchors = {}
    for t, row in batches:
        anchor = frozen.geo.ingest(row, origin)
        anchors[t] = (anchor, tuple(getattr(a, "slope_variance", None) for a in frozen.geo.axes))
    lo = summary["window_ns"][0]
    quiet = [array3(r["raw"]["linear_acceleration"]) for r in force["base_imu"]
             if lo-2_000_000_000 <= r["monotonic_ns"] < lo-1_000_000_000]
    if not quiet:
        raise ValueError("no pre-window data for the shared gravity direction")
    manifest["gravity_initialization_frames"] = len(quiet)
    return Session(name, batches, imu, [(t, states_all[t]) for t in states], pairs,
                   {p["encoder_cycle"]: p["anchor_ns"] for p in packets}, geometry, anchors,
                   np.median(quiet, axis=0), manifest)


def timeline(session, delay_ns=(0, 0), *, add_states=True):
    events = [(t+delay_ns[side == "P"], 0, (source, side, h, g, a)) for t, source, side, h, g, a in session.imu]
    events.extend((t, 1, row) for t, row in session.batches)
    if add_states:
        events.extend((t, 2, (i, p)) for i, (t, p) in enumerate(session.states))
    return sorted(events, key=lambda row: (row[0], row[1]))


class QueryEstimator(CcsvOnlineEstimatorV2):
    def _emit_state(self, *args):
        # Emission has no estimator feedback. Skip unused intermediate outputs.
        return None

    def sample(self, stamp, expected, check_identities):
        raw, age, health, _, _ = self._sensor_health(stamp)
        if (self._anchor is None or self._anchor.anchor_ns != expected["anchor_ns"]
                or self._live_state is None or self._live_raw is None or raw is None
                or stamp > self._live_raw_until_ns or self._encoder_age(stamp) > self.max_encoder_hold_ns):
            return None
        if check_identities and any(self._last_imu_source[k] > expected["imu_source_id_ns"][k] for k in ("B", "P")):
            return None
        state, rotation = self._live_state, self._live_rot_d
        self._live_state = state.copy()
        try:
            if stamp > self._live_cur_ns:
                self._live_rot_d = self._propagate(self._live_state, rotation, self._live_raw,
                                                   (stamp-self._live_cur_ns)*1e-9)
            p = CcsvOnlineEstimatorV2._emit_state(self, stamp, age, health)
            if not p["state_valid"]:
                return None
            pa, _, va, _, _ = mechanical(self._live_state, self.cal, self._live_raw)
            pc = self._anchor.p0 + (stamp-self._anchor.anchor_ns)*1e-9*self._anchor.v0
            b, g, fb, fp = inputs(self._live_state, self.cal, self._live_raw)
            r = Rotation.from_quat(p["quat_BP_xyzw"]).as_matrix()
            unweighted = self._safe_ik(p["p_BP_m"] + (1-p["w_trans"])*(pa-pc), r)
            no_trans = self._safe_ik(p["p_BP_m"] - p["w_trans"]*(pa-pc), r)
            vector = np.full(6, np.nan) if unweighted is None or no_trans is None else unweighted-no_trans
            return (p, pa, va, pa-pc, vector, self._live_state.R @ fp - fb, b, g, raw)
        finally:
            self._live_state, self._live_rot_d = state, rotation


def replay_ccsv(session, case):
    est = QueryEstimator(case["cal"], session.geometry)
    est.geo = GeometryCache(session.anchors, est.geo.axes)
    n = len(session.states)
    result = {k: np.full((n, size), np.nan) for k, size in (
        ("p", 3), ("v", 3), ("q", 6), ("quaternion", 4), ("acc_p", 3), ("acc_v", 3),
        ("unweighted_dp", 3), ("unweighted_dq", 6), ("df", 3), ("gyro_B", 3), ("gyro_P", 3),
        ("last_res", 6), ("ages_ms", 2), ("confidence", 7))}
    for t, kind, row in timeline(session, case["delay_ns"]):
        if kind == 0:
            source, side, identity, g, a = row
            est.on_imu(side, source, g, a, available_ns=t, source_id_ns=identity)
        elif kind == 1:
            est.on_joint_feedback(row)
        else:
            i, packet = row
            computed = est.sample(t, packet, case["delay_ns"] == (0, 0))
            if computed is None:
                continue
            p, pa, va, dp, dq, df, b, g, _ = computed
            values = (p["p_BP_m"], p["v_BP_m_s"], p["q_pred_m"], p["quat_BP_xyzw"], pa, va, dp, dq, df, b, g,
                      p["last_closed_chain_res_um"], [(t-est._imu_latest[k][0])*1e-6 for k in ("B", "P")],
                      [p[k] if p[k] is not None else np.nan for k in ("w_cv", "w_rot", "w_trans", "f_trans_orth",
                                                                       "separability", "substep_blocked", "gram_cond")])
            for key, value in zip(result, values):
                result[key][i] = value
    return result, est.health_snapshot()
