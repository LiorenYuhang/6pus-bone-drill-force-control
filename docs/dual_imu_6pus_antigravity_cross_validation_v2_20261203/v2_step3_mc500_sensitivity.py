"""V2 Step 3: 500-draw Monte Carlo & ±1σ OAT extrinsic/bias sensitivity at exact online state_ns."""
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

from v2_common import (  # noqa: E402
    CALIB_PATH,
    build_exact_replay_stream,
    compute_metrics,
    load_causal_pairs,
    load_geometry,
)
from online_estimator_v2 import CcsvOnlineEstimatorV2  # noqa: E402
from ccsv_verifier_v2 import CcsvConfigV2  # noqa: E402
from model import pose as model_pose  # noqa: E402

GROUPS = ("rot_B", "lever_B", "rot_P", "lever_P", "gyro_bias_B", "gyro_bias_P", "accel_bias_B", "accel_bias_P")
LABELS = tuple(f"{g}_{ax}" for g in GROUPS for ax in "xyz") + ("host_B", "host_P")
GUARD_NS = 4_000_000  # 4 ms causal buffer for signed time-offset perturbations


class _AnchorCache:
    def __init__(self, anchors, axes):
        self.anchors = anchors
        self.axes = axes

    def ingest(self, event, origin):
        _ = origin
        anchor, variances = self.anchors[event["monotonic_ns"]]
        for ax, var in zip(self.axes, variances):
            ax.slope_variance = var
        return anchor


def precompute_anchors(geom: dict, events: list[tuple]):
    from estimation import GeometryStream
    from fast_line import FastCausalLine
    geo = GeometryStream(geom, window=0.10)
    geo.axes = [FastCausalLine(0.10) for _ in geo.axes]
    origin = None
    anchors = {}
    for ev in events:
        if ev[1] != 1:
            continue
        t_fb, _, _, fb = ev
        raw = fb["raw"]
        if any(int(fc) != 0 for fc in raw.get("fault_codes", [0] * 6)):
            continue
        if origin is None:
            origin = t_fb
        e = dict(monotonic_ns=t_fb, raw=dict(
            raw_steps=np.asarray(raw["raw_steps"], float),
            per_axis_rx_done_monotonic_ns=np.asarray(raw["per_axis_rx_done_monotonic_ns"], np.int64),
            fault_codes=[0] * 6,
        ))
        try:
            an = geo.ingest(e, origin)
        except Exception:
            an = None
        anchors[t_fb] = (an, [ax.slope_variance for ax in geo.axes])
    return anchors


def build_joint_cov():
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


def eval_case(cal: dict, geom: dict, events: list[tuple], sust_pairs: list[dict], anchors, delay_ns=(0, 0)) -> dict:
    est = CcsvOnlineEstimatorV2(cal, geom, CcsvConfigV2())
    est.geo = _AnchorCache(anchors, est.geo.axes)

    shifted = []
    for ev in events:
        if ev[1] == 0:
            avail, _, side, src, h, g, a = ev
            d = delay_ns[0] if side == "B" else delay_ns[1]
            shifted.append((avail + d, 0, side, src, h, g, a))
        else:
            shifted.append(ev)
    shifted.sort(key=lambda x: (x[0], x[1]))

    pkts_by_stamp = {}
    dp_by_stamp = {}
    for ev in shifted:
        if ev[1] == 0:
            avail, _, side, src, h, g, a = ev
            pkt = est.on_imu(side, src, g, a, available_ns=avail, source_id_ns=h)
            if pkt is not None and est._anchor is not None and est._live_state is not None:
                st = int(pkt["stamp_ns"])
                pkts_by_stamp[st] = pkt
                el = (avail - est._anchor.anchor_ns) * 1e-9
                p_cv = est._anchor.p0 + el * est._anchor.v0
                p_acc, _ = model_pose(est._live_state, est.cal)
                dp_by_stamp[st] = float(np.linalg.norm(p_acc - p_cv) * 1e3)
        else:
            est.on_joint_feedback(ev[3])

    stamps_sorted = sorted(pkts_by_stamp.keys())
    errs = []
    dps = []
    w_trs = []
    for p in sust_pairs:
        st = p["state_ns"]
        pkt = pkts_by_stamp.get(st)
        if pkt is None:
            idx = int(np.searchsorted(stamps_sorted, st)) - 1
            if idx < 0:
                continue
            st = stamps_sorted[idx]
            pkt = pkts_by_stamp[st]
        errs.append(float(pkt["q_pred_m"][p["axis"] - 1]) - p["q_meas_m"])
        dps.append(dp_by_stamp[st])
        w_trs.append(float(pkt["w_trans"]))

    m = compute_metrics(np.asarray(errs))
    return dict(
        n=m["n"],
        ccsv_rmse_um=m["rmse_um"],
        dp_acc_cv_rms_mm=float(np.sqrt(np.mean(np.square(dps)))) if dps else float("nan"),
        w_trans_pos_frac=float(np.mean(np.asarray(w_trs) > 0.0)) if w_trs else 0.0,
    )


_CTX = {}


def _init_w(ctx):
    _CTX.update(ctx)


def _run_w(task):
    case_name, grp, cal_p, delay_ns, ref_key = task
    r = eval_case(cal_p, _CTX["geom"], _CTX["events"], _CTX["sust_pairs"], _CTX["anchors"], delay_ns=delay_ns)
    return case_name, grp, ref_key, r


def main() -> None:
    nom, center, sigma, mean, joint, to_mech = build_joint_cov()
    geom = load_geometry()

    rng = np.random.default_rng(20261203)
    mc_draws = 500
    mc_fits = rng.multivariate_normal(mean, joint, size=mc_draws, method="eigh")

    results = []
    for sname in ("A085", "A086_3"):
        print(f"V2 Step 3 (OAT + MC500) on {sname}...")
        pairs, _ = load_causal_pairs(sname)
        sust_pairs = [p for p in pairs if p["phase"] == "sustained"]
        events, _ = build_exact_replay_stream(sname)
        anchors = precompute_anchors(geom, events)

        res_nom = eval_case(nom, geom, events, sust_pairs, anchors, delay_ns=(0, 0))
        res_tref = eval_case(nom, geom, events, sust_pairs, anchors, delay_ns=(GUARD_NS, GUARD_NS))
        results.append(dict(session=sname, case="nominal", group="baseline", delta_rmse_um=0.0, delta_dp_mm=0.0, **res_nom))
        results.append(dict(session=sname, case="timing_reference", group="baseline", delta_rmse_um=0.0, delta_dp_mm=0.0, **res_tref))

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

        ctx = dict(geom=geom, events=events, sust_pairs=sust_pairs, anchors=anchors)
        with ProcessPoolExecutor(max_workers=8, initializer=_init_w, initargs=(ctx,)) as ex:
            for case_name, grp, ref_key, r in ex.map(_run_w, tasks):
                base_ref = res_tref if ref_key == "tref" else res_nom
                r["delta_rmse_um"] = r["ccsv_rmse_um"] - base_ref["ccsv_rmse_um"]
                r["delta_dp_mm"] = r["dp_acc_cv_rms_mm"] - base_ref["dp_acc_cv_rms_mm"]
                results.append(dict(session=sname, case=case_name, group=grp, **r))

    out_csv = HERE / "v2_step3_mc500_sensitivity.csv"
    with out_csv.open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(results[0].keys()))
        w.writeheader()
        w.writerows(results)
    print(f"Saved {out_csv}")

    # Plot Figure 2: OAT ±1σ & MC500 Histogram
    fig, axes = plt.subplots(1, 2, figsize=(13.5, 5.2), layout="constrained")
    group_order = ["rot_B", "rot_P", "lever_B", "lever_P", "gyro_bias_B", "gyro_bias_P", "accel_bias_B", "accel_bias_P", "time_offset"]
    x = np.arange(len(group_order))
    width = 0.36
    for j, sname in enumerate(("A085", "A086_3")):
        vals = [max((abs(r["delta_rmse_um"]) for r in results if r["session"] == sname and r["group"] == g), default=0.0) for g in group_order]
        axes[0].bar(x + (j - 0.5) * width, vals, width, label=sname)
    axes[0].set_xticks(x)
    axes[0].set_xticklabels(group_order, rotation=35, ha="right")
    axes[0].set_ylabel("Max |ΔRMSE| at ±1σ (µm)")
    axes[0].set_title("V2 OAT ±1σ Sensitivity (at Exact state_ns)")
    axes[0].legend()
    axes[0].grid(axis="y", alpha=0.3)

    for sname in ("A085", "A086_3"):
        mc_vals = [r["delta_rmse_um"] for r in results if r["session"] == sname and r["group"] == "MC"]
        axes[1].hist(mc_vals, bins=25, alpha=0.55, label=f"{sname} (std={np.std(mc_vals):.3f} µm)")
    axes[1].axvline(0.0, color="k", ls="--", lw=1.0)
    axes[1].set_xlabel("ΔRMSE vs Timing Reference (µm)")
    axes[1].set_ylabel("Monte Carlo Count (N=500)")
    axes[1].set_title("Joint Covariance Monte Carlo Spread (N=500)")
    axes[1].legend()
    axes[1].grid(alpha=0.3)

    fig.savefig(HERE / "v2_fig2_mc500_sensitivity.png", dpi=160)
    plt.close(fig)
    print("Saved v2_fig2_mc500_sensitivity.png")


if __name__ == "__main__":
    main()
