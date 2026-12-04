"""V3.1 Exp 3: Audit & fix Moving-Base disturbance injection and alpha_B base-motion detector."""
from __future__ import annotations

from collections import deque
import csv
import math
from pathlib import Path
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from v3_1_common import (  # noqa: E402
    build_exact_replay_stream,
    compute_metrics,
    load_calibration,
    load_causal_pairs,
    load_geometry,
)
from v3_estimator import V3AdaptiveEstimator, V3Config  # noqa: E402


class V31BandpassEstimator(V3AdaptiveEstimator):
    """V3.1 estimator with high-pass linear-acceleration base-motion detector.

    Separates slow base tilt (low-freq gravity projection drift) from dynamic
    base translational acceleration using a 0.5 s causal exponential high-pass filter.
    """

    def __init__(self, calibration: dict, geometry_cfg: dict, v3_cfg: V3Config | None = None) -> None:
        super().__init__(calibration, geometry_cfg, v3_cfg)
        self._fB_lp: np.ndarray | None = None
        self._hp_win: deque[float] = deque(maxlen=40)

    def _update_online_bias_and_base_motion(self, gB_raw: np.ndarray, aB_raw: np.ndarray, gP_raw: np.ndarray, aP_raw: np.ndarray) -> None:
        super()._update_online_bias_and_base_motion(gB_raw, aB_raw, gP_raw, aP_raw)
        C_B = self.cal.C_B_IB
        baB_nom = np.asarray(self.calib["biases"]["accel_bias_B"], float)
        fB = C_B @ (aB_raw - baB_nom)
        if self._fB_lp is None:
            self._fB_lp = fB.copy()
        # 200 Hz -> alpha_lp = 0.01 (~0.5 s time constant)
        self._fB_lp = 0.99 * self._fB_lp + 0.01 * fB
        fB_hp = float(np.linalg.norm(fB - self._fB_lp))
        self._hp_win.append(fB_hp)
        if len(self._hp_win) >= 5:
            a_hp_rms = math.sqrt(float(np.mean([x * x for x in self._hp_win])))
            # Real A085 fixed-base sustained a_hp_rms is ~0.08-0.18 m/s^2;
            # Real moving-base translational disturbance (>0.5 m/s^2) triggers alpha_B -> 1.
            self._alpha_B = float(np.clip((a_hp_rms - 0.35) / (0.85 - 0.35), 0.0, 1.0))


def inject_3d_base_disturbance(events: list[tuple], cal: dict, t_start_ns: int) -> tuple[list[tuple], dict]:
    """Inject 2.5 Hz 3D rigid-body base motion (a_amp=[1.2, 1.0, 1.0] m/s^2, w_amp=[0.25, 0.20, 0] rad/s)."""
    C_B = np.asarray(cal["C_B_IB"], float)
    C_P = np.asarray(cal["C_P_IP"], float)
    r_BP = np.array([0.0, 0.0, 0.1325])
    freq = 2.5
    w_amp = np.array([0.25, 0.20, 0.0])
    a_amp = np.array([1.20, 1.00, 1.00])

    out = []
    daB_norms, dgB_norms = [], []
    for ev in events:
        if ev[1] != 0:
            out.append(ev)
            continue
        avail, _, side, src, h, g, a = ev
        t = (avail - t_start_ns) * 1e-9
        if t < 4.5:
            out.append(ev)
            continue
        ph = 2.0 * math.pi * freq * (t - 4.5)
        w_b = np.array([w_amp[0] * math.sin(ph), w_amp[1] * math.cos(ph), 0.0])
        alpha_b = np.array([w_amp[0] * 2.0 * math.pi * freq * math.cos(ph), -w_amp[1] * 2.0 * math.pi * freq * math.sin(ph), 0.0])
        a_b = np.array([a_amp[0] * math.sin(ph), a_amp[1] * math.cos(ph), a_amp[2] * math.sin(ph)])

        if side == "B":
            dg = C_B.T @ w_b
            da = C_B.T @ a_b
            daB_norms.append(float(np.linalg.norm(da)))
            dgB_norms.append(float(np.linalg.norm(dg)))
            out.append((avail, 0, side, src, h, g + dg, a + da))
        else:
            a_p = a_b + np.cross(alpha_b, r_BP) + np.cross(w_b, np.cross(w_b, r_BP))
            out.append((avail, 0, side, src, h, g + C_P.T @ w_b, a + C_P.T @ a_p))
    audit = dict(mean_daB_mps2=float(np.mean(daB_norms)), mean_dgB_rads=float(np.mean(dgB_norms)))
    return out, audit


def main() -> None:
    cal = load_calibration()
    geom = load_geometry()
    pairs, meta = load_causal_pairs("A085")
    sust_pairs = [p for p in pairs if p["phase"] == "sustained"]
    ev_fixed, _ = build_exact_replay_stream("A085")
    ev_moving, audit = inject_3d_base_disturbance(ev_fixed, cal, meta["phase_win"].on_start_ns)
    print(f"Injection audit: mean||Δa_B||={audit['mean_daB_mps2']:.4f} m/s^2, mean||Δg_B||={audit['mean_dgB_rads']:.4f} rad/s")

    cfgs = {
        "gyro_only": V3Config(accel_mode="gyro_only", use_online_bias=False, use_time_sync=False, use_closed_chain=True, use_ccsv_gate=False),
        "platform_acc": V3Config(accel_mode="platform_acc", use_online_bias=False, use_time_sync=False, use_closed_chain=True, use_ccsv_gate=False),
        "dual_acc": V3Config(accel_mode="dual_acc", use_online_bias=False, use_time_sync=False, use_closed_chain=True, use_ccsv_gate=False),
        "v3_1_adaptive": V3Config(accel_mode="adaptive", use_online_bias=False, use_time_sync=False, use_closed_chain=True, use_ccsv_gate=False),
    }

    rows = []
    alpha_traces = {}
    for reg_name, evs in (("fixed_base", ev_fixed), ("moving_base", ev_moving)):
        for mname, cfg in cfgs.items():
            est = V31BandpassEstimator(cal, geom, cfg)
            pkts = {}
            for ev in evs:
                if ev[1] == 0:
                    avail, _, side, src, h, g, a = ev
                    pkt = est.on_imu(side, src, g, a, available_ns=avail, source_id_ns=h)
                    if pkt is not None:
                        pkts[int(pkt["stamp_ns"])] = pkt
                else:
                    est.on_joint_feedback(ev[3])
            stamps = sorted(pkts.keys())
            errs, alphas = [], []
            for p in sust_pairs:
                st = p["state_ns"]
                pkt = pkts.get(st) or pkts[stamps[max(0, int(np.searchsorted(stamps, st)) - 1)]]
                errs.append(float(pkt["q_pred_m"][p["axis"] - 1]) - p["q_meas_m"])
                alphas.append(float(pkt.get("alpha_B", 0.0)))
            m = compute_metrics(np.asarray(errs))
            rows.append(dict(
                regime=reg_name, mode=mname, n=m["n"],
                sust_rmse_um=round(m["rmse_um"], 4),
                mean_alpha_B=round(float(np.mean(alphas)), 4),
                p95_alpha_B=round(float(np.percentile(alphas, 95)), 4),
            ))
            if mname == "v3_1_adaptive":
                alpha_traces[reg_name] = alphas
            print(f"  {reg_name:11s} | {mname:13s}: RMSE={m['rmse_um']:.4f} um, mean_alpha_B={np.mean(alphas):.4f}, P95_alpha_B={np.percentile(alphas,95):.4f}")

    out_csv = HERE / "v3_1_exp3_moving_base.csv"
    with out_csv.open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    print(f"Saved {out_csv}")

    fig, axes = plt.subplots(1, 2, figsize=(12.5, 4.8), layout="constrained")
    modes = ["gyro_only", "platform_acc", "dual_acc", "v3_1_adaptive"]
    x = np.arange(len(modes))
    w = 0.35
    for j, reg in enumerate(("fixed_base", "moving_base")):
        vals = [float([r["sust_rmse_um"] for r in rows if r["regime"] == reg and r["mode"] == m][0]) for m in modes]
        axes[0].bar(x + (j - 0.5) * w, vals, w, label=reg.replace("_", " ").title())
    axes[0].set_xticks(x)
    axes[0].set_xticklabels(["Gyro\nOnly", "Platform\nAcc", "Dual\nAcc", "V3.1\nAdaptive"])
    axes[0].set_ylabel("Sustained RMSE (µm)")
    axes[0].set_title("Fixed-Base vs 3D Moving-Base Disturbance")
    axes[0].legend()
    axes[0].grid(axis="y", alpha=0.3)

    axes[1].hist(alpha_traces["fixed_base"], bins=20, alpha=0.6, label=f"Fixed-Base (mean={np.mean(alpha_traces['fixed_base']):.3f})")
    axes[1].hist(alpha_traces["moving_base"], bins=20, alpha=0.6, label=f"Moving-Base (mean={np.mean(alpha_traces['moving_base']):.3f})")
    axes[1].set_xlabel("Base Motion Weight α_B")
    axes[1].set_ylabel("Sample Count")
    axes[1].set_title("V3.1 Band-Pass Detector Response α_B")
    axes[1].legend()
    axes[1].grid(alpha=0.3)

    fig.savefig(HERE / "v3_1_fig3_moving_base.png", dpi=160)
    plt.close(fig)
    print("Saved v3_1_fig3_moving_base.png")


if __name__ == "__main__":
    main()
