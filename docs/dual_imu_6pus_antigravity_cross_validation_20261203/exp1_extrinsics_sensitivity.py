"""Experiment 1: Extrinsic calibration ±1σ OAT & Monte Carlo sensitivity analysis."""
from __future__ import annotations

from concurrent.futures import ProcessPoolExecutor
from copy import deepcopy
import csv
import json
from pathlib import Path
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.optimize._numdiff import approx_derivative
from scipy.spatial.transform import Rotation

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from common_io import (  # noqa: E402
    CALIB_PATH,
    DATA_ROOT,
    SESSIONS,
    compute_metrics,
    load_causal_pairs,
    load_geometry,
    read_jsonl,
)
from online_estimator_v2 import CcsvOnlineEstimatorV2  # noqa: E402
from ccsv_verifier_v2 import CcsvConfigV2  # noqa: E402
from model import pose as model_pose  # noqa: E402

GROUPS = ("rot_B", "lever_B", "rot_P", "lever_P", "gyro_bias_B", "gyro_bias_P", "accel_bias_B", "accel_bias_P")
LABELS = tuple(f"{g}_{ax}" for g in GROUPS for ax in "xyz") + ("host_B", "host_P")
GUARD_NS = 4_000_000  # 4 ms causal buffer for signed time-offset perturbations


def build_joint_calibration_covariance():
    """Independently compute the 26-parameter mechanical covariance from Stage A & B fits."""
    nom = json.loads(CALIB_PATH.read_text(encoding="utf-8"))
    a = json.loads((CALIB_PATH.parent / "A_rx_batch_fit_20261127_223600/result.json").read_text(encoding="utf-8"))
    b = json.loads((CALIB_PATH.parent / "B_rigid_fit_20261128_02/result.json").read_text(encoding="utf-8"))

    ca = np.asarray(a["information"]["covariance"], dtype=float)
    cb = np.asarray(b["covariance_including_A_bias_prior"], dtype=float)
    cross = np.asarray(b["cross_covariance_A_B"], dtype=float)
    joint = np.block([[ca, cross], [cross.T, cb]])
    mean = np.r_[a["parameters"], b["parameters"]]
    fixed = np.asarray(b["T_B_P_measured"], dtype=float)
    C_B_nom = np.asarray(nom["C_B_IB"], dtype=float)
    C_P_nom = np.asarray(nom["C_P_IP"], dtype=float)

    def to_mech(x: np.ndarray) -> np.ndarray:
        c_p = Rotation.from_rotvec(x[:3]).as_matrix()
        l_p = x[3:6]
        c_rel = Rotation.from_rotvec(x[16:19]).as_matrix()
        l_rel = x[19:22]
        c_b = fixed[:3, :3] @ c_p @ c_rel.T
        l_b = fixed[:3, 3] + fixed[:3, :3] @ l_p - c_b @ l_rel
        db = Rotation.from_matrix(c_b @ C_B_nom.T).as_rotvec()
        dp = Rotation.from_matrix(c_p @ C_P_nom.T).as_rotvec()
        return np.r_[db, l_b, dp, l_p, x[22:25], x[6:9], x[25:28], x[9:12], x[15] - x[28], x[15]]

    center = np.r_[
        np.zeros(3), nom["l_B_m"], np.zeros(3), nom["l_P_m"],
        *[nom["biases"][k] for k in GROUPS[4:]],
        nom["time_offsets_s"]["base_to_fk"], nom["time_offsets_s"]["platform_to_fk"],
    ]
    jac = approx_derivative(to_mech, mean, method="3-point")
    cov = jac @ joint @ jac.T
    sigma = np.sqrt(np.diag(cov))
    return nom, center, sigma, mean, joint, to_mech


def apply_perturbation(nom: dict, delta: np.ndarray) -> dict:
    cal = deepcopy(nom)
    cal["C_B_IB"] = (Rotation.from_rotvec(delta[0:3]).as_matrix() @ np.asarray(cal["C_B_IB"])).tolist()
    cal["l_B_m"] = (np.asarray(cal["l_B_m"]) + delta[3:6]).tolist()
    cal["C_P_IP"] = (Rotation.from_rotvec(delta[6:9]).as_matrix() @ np.asarray(cal["C_P_IP"])).tolist()
    cal["l_P_m"] = (np.asarray(cal["l_P_m"]) + delta[9:12]).tolist()
    for i, key in enumerate(GROUPS[4:]):
        cal["biases"][key] = (np.asarray(cal["biases"][key]) + delta[12 + 3 * i : 15 + 3 * i]).tolist()
    return cal


def load_session_streams(session_name: str):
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
            imu_events.append((avail, side, h, tuple(r["gyro_rad_s"]), tuple(r["accel_m_s2"])))
    fb_events = [(int(fb["monotonic_ns"]), fb) for fb in read_jsonl(obs / "feedback.jsonl")]

    pairs, meta = load_causal_pairs(session_name)
    sustained_pairs = [p for p in pairs if p["phase"] == "sustained"]
    # Group sustained pairs by consume_ns
    by_consume: dict[int, list[dict]] = {}
    for p in sustained_pairs:
        by_consume.setdefault(p["consume_ns"], []).append(p)
    return imu_events, fb_events, sorted(by_consume.items()), meta


class _AnchorCache:
    """Cache calibration-independent FK + causal velocity fits across perturbations."""
    def __init__(self, anchors, axes):
        self.anchors = anchors
        self.axes = axes

    def ingest(self, event, origin):
        _ = origin
        anchor, variances = self.anchors[event["monotonic_ns"]]
        for ax, var in zip(self.axes, variances):
            ax.slope_variance = var
        return anchor


def precompute_anchors(geom: dict, fb_events):
    from estimation import GeometryStream
    from fast_line import FastCausalLine
    geo = GeometryStream(geom, window=0.10)
    geo.axes = [FastCausalLine(0.10) for _ in geo.axes]
    origin = None
    anchors = {}
    for t_fb, fb in fb_events:
        raw = fb["raw"]
        if any(int(fc) != 0 for fc in raw.get("fault_codes", [0] * 6)):
            continue
        if origin is None:
            origin = t_fb
        ev = dict(monotonic_ns=t_fb, raw=dict(
            raw_steps=np.asarray(raw["raw_steps"], float),
            per_axis_rx_done_monotonic_ns=np.asarray(raw["per_axis_rx_done_monotonic_ns"], np.int64),
            fault_codes=[0] * 6,
        ))
        try:
            an = geo.ingest(ev, origin)
        except Exception:
            an = None
        anchors[t_fb] = (an, [ax.slope_variance for ax in geo.axes])
    return anchors


def eval_case(cal: dict, geom: dict, imu_events, fb_events, consume_groups, anchors, delay_ns=(0, 0)) -> dict:
    est = CcsvOnlineEstimatorV2(cal, geom, CcsvConfigV2())
    est.geo = _AnchorCache(anchors, est.geo.axes)
    events = []
    for avail, side, h, g, a in imu_events:
        d = delay_ns[0] if side == "B" else delay_ns[1]
        events.append((avail + d, 0, side, h, g, a))
    for t_fb, fb in fb_events:
        events.append((t_fb, 1, "J", fb))
    events.sort(key=lambda x: (x[0], x[1]))

    # Step through events and sample state at each consume_ns
    c_idx = 0
    n_c = len(consume_groups)
    last_pkt = None
    last_p_acc = None
    last_p_cv = None

    errs_ccsv = []
    errs_gyro = []
    dp_acc_cv_mm = []
    w_trans_list = []

    for ev in events:
        t_ev = ev[0]
        while c_idx < n_c and consume_groups[c_idx][0] < t_ev:
            c_ns, plist = consume_groups[c_idx]
            if last_pkt is not None:
                q_ccsv = last_pkt["q_pred_m"]
                # Dual gyro prediction: p_cv + R_gyro
                # Note: est._live_rot_d is R_gyro at last_pkt time
                for p in plist:
                    ax = p["axis"] - 1
                    errs_ccsv.append(q_ccsv[ax] - p["q_meas_m"])
                w_trans_list.append(float(last_pkt["w_trans"]))
                if last_p_acc is not None and last_p_cv is not None:
                    dp_acc_cv_mm.append(float(np.linalg.norm(last_p_acc - last_p_cv) * 1e3))
            c_idx += 1

        if ev[1] == 0:
            avail, _, side, h, g, a = ev
            pkt = est.on_imu(side, avail, g, a, available_ns=avail, source_id_ns=h)
            if pkt is not None:
                last_pkt = pkt
                if est._anchor is not None and est._live_state is not None:
                    el = (avail - est._anchor.anchor_ns) * 1e-9
                    last_p_cv = est._anchor.p0 + el * est._anchor.v0
                    last_p_acc, _ = model_pose(est._live_state, est.cal)
        else:
            est.on_joint_feedback(ev[3])

    m_ccsv = compute_metrics(np.asarray(errs_ccsv))
    return dict(
        n=m_ccsv["n"],
        ccsv_rmse_um=m_ccsv["rmse_um"],
        dp_acc_cv_rms_mm=float(np.sqrt(np.mean(np.square(dp_acc_cv_mm)))) if dp_acc_cv_mm else float("nan"),
        w_trans_mean=float(np.mean(w_trans_list)) if w_trans_list else 0.0,
        w_trans_pos_frac=float(np.mean(np.asarray(w_trans_list) > 0.0)) if w_trans_list else 0.0,
    )


_WORKER_CTX = {}


def _init_worker(ctx):
    _WORKER_CTX.update(ctx)


def _run_worker(task):
    case_name, grp, cal_p, delay_ns, ref_key = task
    r = eval_case(
        cal_p, _WORKER_CTX["geom"], _WORKER_CTX["imu_ev"],
        _WORKER_CTX["fb_ev"], _WORKER_CTX["consume_groups"],
        _WORKER_CTX["anchors"], delay_ns=delay_ns,
    )
    return case_name, grp, ref_key, r


def main() -> None:
    nom, center, sigma, mean, joint, to_mech = build_joint_calibration_covariance()
    geom = load_geometry()

    print("Calibration 1-sigma uncertainties:")
    for lbl, s in zip(LABELS, sigma):
        print(f"  {lbl:16s}: {s:.6e}")

    rng = np.random.default_rng(20261203)
    mc_draws = 30
    mc_fits = rng.multivariate_normal(mean, joint, size=mc_draws, method="eigh")

    results = []
    for sname in ("A085", "A086_3"):
        print(f"\nRunning Experiment 1 on {sname}...")
        imu_ev, fb_ev, consume_groups, _ = load_session_streams(sname)
        anchors = precompute_anchors(geom, fb_ev)

        res_nom = eval_case(nom, geom, imu_ev, fb_ev, consume_groups, anchors, delay_ns=(0, 0))
        res_tref = eval_case(nom, geom, imu_ev, fb_ev, consume_groups, anchors, delay_ns=(GUARD_NS, GUARD_NS))
        results.append(dict(session=sname, case="nominal", group="baseline", **res_nom))
        results.append(dict(session=sname, case="timing_reference", group="baseline", **res_tref))

        tasks = []
        for idx, lbl in enumerate(LABELS):
            grp = lbl.rsplit("_", 1)[0] if idx < 24 else "time_offset"
            for sign in (-1, 1):
                delta = np.zeros(len(LABELS))
                delta[idx] = sign * sigma[idx]
                cal_p = apply_perturbation(nom, delta)
                if idx >= 24:
                    wait = (GUARD_NS - int(round(1e9 * delta[24])), GUARD_NS - int(round(1e9 * delta[25])))
                    ref_key = "tref"
                else:
                    wait = (0, 0)
                    ref_key = "nom"
                tasks.append((f"{lbl}_{sign:+d}sigma", grp, cal_p, wait, ref_key))

        for i in range(mc_draws):
            delta = to_mech(mc_fits[i]) - center
            wait = (
                max(0, GUARD_NS - int(round(1e9 * delta[24]))),
                max(0, GUARD_NS - int(round(1e9 * delta[25]))),
            )
            cal_p = apply_perturbation(nom, delta)
            tasks.append((f"mc_{i:03d}", "MC", cal_p, wait, "tref"))

        ctx = dict(geom=geom, imu_ev=imu_ev, fb_ev=fb_ev, consume_groups=consume_groups, anchors=anchors)
        with ProcessPoolExecutor(max_workers=8, initializer=_init_worker, initargs=(ctx,)) as ex:
            for case_name, grp, ref_key, r in ex.map(_run_worker, tasks):
                base_ref = res_tref if ref_key == "tref" else res_nom
                r["delta_rmse_um"] = r["ccsv_rmse_um"] - base_ref["ccsv_rmse_um"]
                r["delta_dp_mm"] = r["dp_acc_cv_rms_mm"] - base_ref["dp_acc_cv_rms_mm"]
                results.append(dict(session=sname, case=case_name, group=grp, **r))

    # Fill missing delta fields for baselines
    for r in results:
        r.setdefault("delta_rmse_um", 0.0)
        r.setdefault("delta_dp_mm", 0.0)

    out_csv = HERE / "exp1_extrinsics_sensitivity.csv"
    with out_csv.open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(results[0].keys()))
        w.writeheader()
        w.writerows(results)
    print(f"Saved {out_csv}")

    # Plot Figure 1: Group max |delta RMSE| and Monte Carlo distribution
    fig, axes = plt.subplots(1, 2, figsize=(13, 5.2), layout="constrained")
    group_order = ["rot_B", "rot_P", "lever_B", "lever_P", "gyro_bias_B", "gyro_bias_P", "accel_bias_B", "accel_bias_P", "time_offset"]
    x = np.arange(len(group_order))
    width = 0.36
    for j, sname in enumerate(("A085", "A086_3")):
        vals = []
        for g in group_order:
            sub = [abs(r["delta_rmse_um"]) for r in results if r["session"] == sname and r["group"] == g]
            vals.append(max(sub) if sub else 0.0)
        axes[0].bar(x + (j - 0.5) * width, vals, width, label=sname)
    axes[0].set_xticks(x)
    axes[0].set_xticklabels(group_order, rotation=35, ha="right")
    axes[0].set_ylabel("Max |ΔRMSE| at ±1σ (µm)")
    axes[0].set_title("OAT ±1σ Extrinsic Sensitivity (Sustained Motion)")
    axes[0].legend()
    axes[0].grid(axis="y", alpha=0.3)

    for j, sname in enumerate(("A085", "A086_3")):
        mc_vals = [r["delta_rmse_um"] for r in results if r["session"] == sname and r["group"] == "MC"]
        axes[1].hist(mc_vals, bins=12, alpha=0.6, label=f"{sname} (std={np.std(mc_vals):.3f} µm)")
    axes[1].axvline(0.0, color="k", ls="--", lw=1.0)
    axes[1].set_xlabel("ΔRMSE vs Timing Reference (µm)")
    axes[1].set_ylabel("Monte Carlo Count (N=30)")
    axes[1].set_title("Joint Covariance Monte Carlo RMSE Spread")
    axes[1].legend()
    axes[1].grid(alpha=0.3)

    fig.savefig(HERE / "fig1_extrinsics_sensitivity.png", dpi=160)
    plt.close(fig)
    print("Saved fig1_extrinsics_sensitivity.png")


if __name__ == "__main__":
    main()
