"""Strict causal SE(3) benchmark for Closed-Chain Subspace-Verified Dual-IMU Fusion.

Zero hardware writes, zero ROS/serial imports. Evaluates paired held-out raw encoder
predictions across primary runs, unseen held-out real runs, history/delay stress tests,
and gyro/accel fault-injection scenarios.
"""
from __future__ import annotations

import argparse
import csv
import json
from collections import Counter, deque
from pathlib import Path
import socket
import sys
import numpy as np
from scipy.spatial.transform import Rotation

sys.dont_write_bytecode = True
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / "stage_c"))

from ccsv_fusion import CcsvConfig, ClosedChainSubspaceVerifier, se3_synthesize_pose
import encoder_gap_replay as egr
from reuse_c import ROOT, bundle, extrinsics
from data import load
from estimation import GeometryStream
from initialization import endpoint_from_mechanical
from model import nominal_step, pose
from reuse import channel

ALL_RUNS = {
    **egr.RUNS,
    "stage_d2": "Stage_D_real_20261128_02",
    "stage_e1_2": "Stage_E1_real_20261128_02",
    "stage_g1": "Stage_G1_real_20261129_142011",
    "stage_g21": "Stage_G21_real_20261129_190615",
    "stage_g22_active": "Stage_G22_active_20261129_203507",
    "stage_g22_real": "Stage_G22_real_20261129_202229",
}


def rate_data_faulted(data, receive_delay_ns: int, accel_bias: float, gyro_bias: float):
    events = {}
    ab = np.array([accel_bias, -0.7 * accel_bias, 0.5 * accel_bias], dtype=float)
    gb = np.array([gyro_bias, -0.6 * gyro_bias, 0.4 * gyro_bias], dtype=float)
    for side, rows in [("B", data.base), ("P", data.platform)]:
        for row in rows:
            g, gv = channel(row, "angular_velocity")
            a, av = channel(row, "linear_acceleration")
            stamp = row["monotonic_ns"] + receive_delay_ns
            entry = events.setdefault(stamp, {})
            if gv and av:
                ga = np.asarray(g, dtype=float) + (gb if side == "P" else 0.0)
                aa = np.asarray(a, dtype=float) + (ab if side == "P" else 0.0)
                entry[side] = (ga, aa)
            else:
                entry[side] = None
    raw, src, outputs = {"B": None, "P": None}, {"B": None, "P": None}, []
    for stamp, event in sorted(events.items()):
        for side, val in event.items():
            raw[side], src[side] = val, stamp
        outputs.append((dict(raw), dict(src)))
    return np.array(sorted(events), dtype="int64"), outputs


def propagate_anchor(anchor, targets, imu_stamps, timeline, cal, b, kin):
    t0 = anchor["stamp"]
    em = int(np.searchsorted(imu_stamps, t0, side="right") - 1)
    if em < 0 or (start_raw := egr.at(t0, em, timeline)) is None:
        return []
    state = endpoint_from_mechanical(anchor["p"], anchor["R"], anchor["v"], start_raw, b)
    r0, p0, v0, nu0 = (anchor[k] for k in ("R", "p", "v", "omega"))
    wb0 = cal.C_B_IB @ (start_raw["gB"] - state.bgB)
    wp0 = cal.C_P_IP @ (start_raw["gP"] - state.bgP)
    b_prior, p_prior = r0 @ wp0 - nu0, r0.T @ (wb0 + nu0)
    rot_p = rot_b = rot_d = r0
    cur, out = t0, []
    for stamp, horizon, axis, actual, ready_ns in sorted(targets):
        while cur < stamp:
            nxt = int(imu_stamps[em + 1]) if em + 1 < len(imu_stamps) else stamp
            stop = min(stamp, nxt)
            raw = egr.at(stop, em, timeline)
            if raw is None:
                return out
            dt = (stop - cur) * 1e-9
            wb = cal.C_B_IB @ (raw["gB"] - state.bgB)
            wp = cal.C_P_IP @ (raw["gP"] - state.bgP)
            rot_p = egr.rotation_update(rot_p, b_prior, wp, dt)
            rot_b = egr.rotation_update(rot_b, wb, p_prior, dt)
            rot_d = egr.rotation_update(rot_d, wb, wp, dt)
            nominal_step(state, cal, raw, dt)
            cur = stop
            if stop == nxt and em + 1 < len(imu_stamps):
                em += 1
        el = (stamp - t0) * 1e-9
        pcv, rcv = p0 + el * v0, egr.exp(el * nu0) @ r0
        pd, rd = pose(state, cal)
        qs = [kin.inverse_kinematics(np.r_[p, Rotation.from_matrix(r).as_euler("xyz")])[axis]
              for p, r in ((p0, r0), (pcv, rcv), (pcv, rot_p), (pcv, rot_b), (pcv, rot_d), (pd, rd))]
        out.append(dict(
            anchor_ns=t0, target_rx_ns=stamp, ready_ns=ready_ns, horizon=horizon, axis=axis,
            actual=actual, q_hold=qs[0], q_cv=qs[1], q_plat=qs[2], q_base=qs[3], q_gyro=qs[4], q_iner=qs[5],
            p0=p0, r0=r0, pcv=pcv, rcv=rcv, rgyro=rot_d, pacc=pd,
        ))
    return out


def extract_records(data, name: str, b, history_s: float, delay_ns: int, accel_bias: float, gyro_bias: float):
    cal = extrinsics(b)
    stamps, imu = rate_data_faulted(data, delay_ns, accel_bias, gyro_bias)
    windows = egr.tracking_windows(data, name)
    geo = GeometryStream(data.metadata["geometry"], window=history_s)
    actuator = data.metadata["geometry"]["actuator"]
    joint = data.joints
    origin = joint[0]["monotonic_ns"]
    values = [egr.step_values(row, actuator) for row in joint]
    recs = []
    for i, row in enumerate(joint):
        t = row["monotonic_ns"]
        anchor = geo.ingest(row, origin)
        active_end = next((hi for lo, hi in windows if lo <= t <= hi), None)
        if i % egr.ANCHOR_STRIDE or i + max(egr.HORIZONS) >= len(joint) or active_end is None or anchor is None:
            continue
        targets = []
        for n in egr.HORIZONS:
            j = i + n
            if values[j] is None:
                continue
            rx, q = values[j]
            ready_ns = int(joint[j]["monotonic_ns"])
            for axis in range(6):
                ts = int(rx[axis])
                if t < ts <= min(active_end, t + 120_000_000):
                    targets.append((ts, n, axis, q[axis], ready_ns))
        recs.extend(propagate_anchor(anchor, targets, stamps, imu, cal, b, geo.baseline.kin))
    return recs, geo.baseline.kin


def _pilot_causal_weights(items: list[dict], window_ns: int = 2_000_000_000) -> np.ndarray:
    by_ready = sorted(range(len(items)), key=lambda k: items[k]["ready_ns"])
    by_anchor = sorted(range(len(items)), key=lambda k: items[k]["anchor_ns"])
    hist: deque[int] = deque()
    nxt, last_t, g = 0, None, 0.0
    out = np.zeros(len(items))
    for i in by_anchor:
        t = items[i]["anchor_ns"]
        if t != last_t:
            last_t = t
            while nxt < len(by_ready) and items[by_ready[nxt]]["ready_ns"] < t:
                hist.append(by_ready[nxt]); nxt += 1
            while hist and items[hist[0]]["ready_ns"] < t - window_ns:
                hist.popleft()
            g = 0.0
            if hist and len({items[k]["ready_ns"] for k in hist}) >= 4:
                d = np.array([items[k]["q_iner"] - items[k]["q_gyro"] for k in hist])
                r = np.array([items[k]["actual"] - items[k]["q_gyro"] for k in hist])
                d2 = float(d @ d)
                if d2 > 1e-16:
                    g = float(np.clip((d @ r) / (1.05 * d2), 0.0, 1.0))
        out[i] = g
    return out


def _score_se3_with_verifier(items: list[dict], obs_source: list[dict], kin, cfg: CcsvConfig):
    obs_order = sorted(obs_source, key=lambda r: r["ready_ns"])
    by_anchor: dict[int, list[int]] = {}
    for idx, it in enumerate(items):
        by_anchor.setdefault(it["anchor_ns"], []).append(idx)
    ver = ClosedChainSubspaceVerifier(cfg)
    nxt = 0
    q_pred = np.zeros(len(items))
    creds = [None] * len(items)
    for t in sorted(by_anchor):
        while nxt < len(obs_order) and obs_order[nxt]["ready_ns"] < t:
            o = obs_order[nxt]
            assert o["anchor_ns"] < o["ready_ns"] < t, "Causality violation!"
            ver.observe(o["ready_ns"], o["actual"], o["q_hold"], o["q_cv"], o["q_gyro"], o["q_iner"])
            nxt += 1
        idxs = by_anchor[t]
        d_cv_rms = float(np.sqrt(np.mean([(items[k]["q_cv"] - items[k]["q_hold"]) ** 2 for k in idxs])))
        cred = ver.verify_at(t, cur_d_cv_rms=d_cv_rms)
        for i in idxs:
            it = items[i]
            p_v, R_v = se3_synthesize_pose(it["p0"], it["r0"], it["pcv"], it["rcv"], it["rgyro"], it["pacc"], cred)
            q_pred[i] = kin.inverse_kinematics(np.r_[p_v, Rotation.from_matrix(R_v).as_euler("xyz")])[it["axis"]]
            creds[i] = cred
    return q_pred, creds


def evaluate_case(recs: list[dict], kin, cfg: CcsvConfig) -> tuple[dict, list[dict]]:
    h1_items = [r for r in recs if r["horizon"] == 1]
    res, trace = {}, []
    for h in egr.HORIZONS:
        items = [r for r in recs if r["horizon"] == h]
        if not items:
            continue
        truth = np.array([r["actual"] for r in items])
        q_ccsv, creds = _score_se3_with_verifier(items, items, kin, cfg)
        q_h1tr, _ = _score_se3_with_verifier(items, h1_items, kin, cfg)
        pil_w = _pilot_causal_weights(items)
        q_gyro = np.array([r["q_gyro"] for r in items])
        q_iner = np.array([r["q_iner"] for r in items])
        preds = dict(
            fk_hold=np.array([r["q_hold"] for r in items]),
            fk_cv=np.array([r["q_cv"] for r in items]),
            platform_gyro=np.array([r["q_plat"] for r in items]),
            base_gyro=np.array([r["q_base"] for r in items]),
            dual_gyro=q_gyro,
            dual_inertial=q_iner,
            fixed_025=q_gyro + 0.25 * (q_iner - q_gyro),
            fixed_050=q_gyro + 0.50 * (q_iner - q_gyro),
            fixed_075=q_gyro + 0.75 * (q_iner - q_gyro),
            pilot_joint_lambda=q_gyro + pil_w * (q_iner - q_gyro),
            ccsv_se3=q_ccsv,
            ccsv_se3_h1_transfer=q_h1tr,
        )
        rmse_um = {k: round(float(1e6 * np.sqrt(np.mean((truth - v) ** 2))), 3) for k, v in preds.items()}
        dt_ms = np.array([r["target_rx_ns"] - r["anchor_ns"] for r in items]) * 1e-6
        res[str(h)] = dict(
            samples=len(items), median_ms=round(float(np.median(dt_ms)), 2),
            rmse_um=rmse_um,
            gain_ccsv_vs_fk_cv_pct=round(100.0 * (1.0 - rmse_um["ccsv_se3"] / rmse_um["fk_cv"]), 2),
            gain_ccsv_vs_dual_gyro_pct=round(100.0 * (1.0 - rmse_um["ccsv_se3"] / rmse_um["dual_gyro"]), 2),
            w_cv_p50=round(float(np.median([c.w_cv for c in creds])), 3),
            w_rot_p50=round(float(np.median([c.w_rot for c in creds])), 3),
            w_trans_p50=round(float(np.median([c.w_trans for c in creds])), 3),
            sep_p50=round(float(np.median([c.separability for c in creds])), 3),
            mode_counts=dict(Counter(c.mode for c in creds)),
        )
        if h == 1:
            seen_t = set()
            for it, c in zip(items, creds):
                if it["anchor_ns"] not in seen_t:
                    seen_t.add(it["anchor_ns"])
                    trace.append(dict(
                        anchor_ns=it["anchor_ns"], w_cv=c.w_cv, w_rot=c.w_rot, w_trans=c.w_trans,
                        f_cv=c.f_cv, f_rot=c.f_rot, f_trans_orth=c.f_trans_orth,
                        separability=c.separability, mode=c.mode,
                    ))
    return res, trace


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--runs", nargs="+", choices=sorted(ALL_RUNS), default=["shadow", "quiet", "y_active", "m1"])
    p.add_argument("--history-ms", type=float, default=100.0)
    p.add_argument("--imu-delay-ms", type=float, default=0.0)
    p.add_argument("--accel-bias", type=float, default=0.0, help="Inject Platform accel bias [m/s^2]")
    p.add_argument("--gyro-bias", type=float, default=0.0, help="Inject Platform gyro bias [rad/s]")
    a = p.parse_args()
    a.out.mkdir(parents=True, exist_ok=False)
    b, cfg = bundle(), CcsvConfig()
    cases = {}
    for name in a.runs:
        data = load(ROOT / "results/dual_imu_6pus_state_estimation" / ALL_RUNS[name], name)
        recs, kin = extract_records(data, name, b, a.history_ms / 1000.0, round(a.imu_delay_ms * 1e6), a.accel_bias, a.gyro_bias)
        metrics, trace = evaluate_case(recs, kin, cfg)
        cases[name] = dict(source=data.source, metrics=metrics)
        if trace:
            with (a.out / f"{name}_credibility_h1.csv").open("w", newline="") as f:
                w = csv.DictWriter(f, fieldnames=list(trace[0].keys()))
                w.writeheader(); w.writerows(trace)
        m1, m4 = metrics.get("1", {}).get("rmse_um", {}), metrics.get("4", {}).get("rmse_um", {})
        print(
            f"{name:16s} h1(16ms): hold={m1.get('fk_hold')} cv={m1.get('fk_cv')} dg={m1.get('dual_gyro')} "
            f"di={m1.get('dual_inertial')} pil={m1.get('pilot_joint_lambda')} CCSV={m1.get('ccsv_se3')} | "
            f"h4(76ms): hold={m4.get('fk_hold')} dg={m4.get('dual_gyro')} di={m4.get('dual_inertial')} "
            f"pil={m4.get('pilot_joint_lambda')} CCSV={m4.get('ccsv_se3')} H1tr={m4.get('ccsv_se3_h1_transfer')}",
            flush=True,
        )
    hw = sorted({m.split(".")[0] for m in sys.modules} & {"serial", "rclpy", "pus6_motor_driver"})
    assert not hw, f"Unexpected hardware modules: {hw}"
    summary = dict(
        host=socket.gethostname(), hardware_write_count=0, imported_hardware_modules=hw,
        history_ms=a.history_ms, imu_delay_ms=a.imu_delay_ms,
        accel_bias_m_s2=a.accel_bias, gyro_bias_rad_s=a.gyro_bias,
        config=cfg.__dict__, cases=cases,
    )
    (a.out / "summary.json").write_text(json.dumps(summary, indent=2, ensure_ascii=False) + "\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
