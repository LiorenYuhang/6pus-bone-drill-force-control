"""V2 Step 5: Paired statistical analysis with 1s block-bootstrap 95% CI & cross-session consistency."""
from __future__ import annotations

import csv
from pathlib import Path
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.stats import wilcoxon

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from v2_common import (  # noqa: E402
    SESSIONS,
    block_bootstrap_gain_ci,
    compute_metrics,
    load_causal_pairs,
)


def main() -> None:
    rows = []
    block_summary = []

    for sname in SESSIONS:
        pairs, _ = load_causal_pairs(sname)
        t0_ns = pairs[0]["target_rx_ns"] if pairs else 0

        for ph in ("static", "transition", "sustained", "recovery", "all"):
            sub = pairs if ph == "all" else [p for p in pairs if p["phase"] == ph]
            if not sub:
                continue
            qm = np.array([p["q_meas_m"] for p in sub])
            e_cv = np.array([p["encoder_cv_q_m"] for p in sub]) - qm
            e_gy = np.array([p["dual_gyro_q_m"] for p in sub]) - qm
            e_cc = np.array([p["ccsv_q_m"] for p in sub]) - qm
            blks = np.array([int((p["target_rx_ns"] - t0_ns) // 1_000_000_000) for p in sub], dtype=np.int64)

            m_cv = compute_metrics(e_cv)
            m_gy = compute_metrics(e_gy)
            m_cc = compute_metrics(e_cc)

            g_gy_cv, gy_lo, gy_hi = block_bootstrap_gain_ci(e_gy, e_cv, blks)
            g_cc_cv, cc_lo, cc_hi = block_bootstrap_gain_ci(e_cc, e_cv, blks)
            g_cc_gy, cg_lo, cg_hi = block_bootstrap_gain_ci(e_cc, e_gy, blks)

            # Paired block-level Wilcoxon test on block RMSE differences (accounting for autocorrelation)
            ublks = np.unique(blks)
            p_gy_cv, p_cc_gy = float("nan"), float("nan")
            if len(ublks) >= 6:
                d_gy_cv = [np.sqrt(np.mean(e_cv[blks == b] ** 2)) - np.sqrt(np.mean(e_gy[blks == b] ** 2)) for b in ublks]
                d_cc_gy = [np.sqrt(np.mean(e_gy[blks == b] ** 2)) - np.sqrt(np.mean(e_cc[blks == b] ** 2)) for b in ublks]
                try:
                    p_gy_cv = float(wilcoxon(d_gy_cv).pvalue)
                except Exception:
                    pass
                try:
                    p_cc_gy = float(wilcoxon(d_cc_gy).pvalue)
                except Exception:
                    pass

            rows.append(dict(
                session=sname,
                phase=ph,
                n_axes=len(sub),
                n_1s_blocks=len(ublks),
                cv_rmse_um=round(m_cv["rmse_um"], 4),
                gyro_rmse_um=round(m_gy["rmse_um"], 4),
                ccsv_rmse_um=round(m_cc["rmse_um"], 4),
                gyro_vs_cv_pct=round(g_gy_cv, 4),
                gyro_vs_cv_ci95=f"[{gy_lo:.3f}, {gy_hi:.3f}]" if np.isfinite(gy_lo) else "",
                gyro_vs_cv_wilcoxon_p=round(p_gy_cv, 5) if np.isfinite(p_gy_cv) else "",
                ccsv_vs_cv_pct=round(g_cc_cv, 4),
                ccsv_vs_cv_ci95=f"[{cc_lo:.3f}, {cc_hi:.3f}]" if np.isfinite(cc_lo) else "",
                ccsv_vs_gyro_pct=round(g_cc_gy, 4),
                ccsv_vs_gyro_ci95=f"[{cg_lo:.3f}, {cg_hi:.3f}]" if np.isfinite(cg_lo) else "",
                ccsv_vs_gyro_wilcoxon_p=round(p_cc_gy, 5) if np.isfinite(p_cc_gy) else "",
            ))
            if ph in ("sustained", "static", "all"):
                block_summary.append((sname, ph, len(ublks), g_gy_cv, gy_lo, gy_hi, g_cc_gy, cg_lo, cg_hi))

    out_csv = HERE / "v2_step5_paired_statistics.csv"
    with out_csv.open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    print(f"Saved {out_csv}")
    for r in rows:
        if r["phase"] in ("sustained", "static", "all"):
            print(
                f"{r['session']:6s} {r['phase']:9s} (blk={r['n_1s_blocks']:2d}): "
                f"Gyro/CV={r['gyro_vs_cv_pct']:+.3f}% {r['gyro_vs_cv_ci95']} (p={r['gyro_vs_cv_wilcoxon_p']}) | "
                f"CCSV/Gyro={r['ccsv_vs_gyro_pct']:+.3f}% {r['ccsv_vs_gyro_ci95']} (p={r['ccsv_vs_gyro_wilcoxon_p']})"
            )

    # Plot Figure 4: Cross-session 95% CI comparison
    fig, axes = plt.subplots(1, 2, figsize=(13, 5.0), layout="constrained")
    targets = [r for r in rows if (r["session"] in ("A085", "A086_1", "A086_3") and r["phase"] == "sustained") or (r["session"] == "A086_2" and r["phase"] == "static")]
    x = np.arange(len(targets))
    labels = [f"{r['session']}\n({r['phase']}, b={r['n_1s_blocks']})" for r in targets]

    for idx, (col, ci_col, title) in enumerate((
        ("gyro_vs_cv_pct", "gyro_vs_cv_ci95", "Dual Gyro vs Encoder CV (95% Block-Bootstrap CI)"),
        ("ccsv_vs_gyro_pct", "ccsv_vs_gyro_ci95", "CCSV Full vs Dual Gyro (95% Block-Bootstrap CI)"),
    )):
        pts, elo, ehi = [], [], []
        for r in targets:
            pt = float(r[col])
            pts.append(pt)
            if r[ci_col]:
                lo, hi = [float(v) for v in r[ci_col].strip("[]").split(",")]
                elo.append(max(0.0, pt - lo))
                ehi.append(max(0.0, hi - pt))
            else:
                elo.append(0.0)
                ehi.append(0.0)
        axes[idx].errorbar(x, pts, yerr=[elo, ehi], fmt="o", capsize=5, lw=1.8)
        axes[idx].axhline(0.0, color="k", ls="--", lw=1.0)
        axes[idx].set_xticks(x)
        axes[idx].set_xticklabels(labels)
        axes[idx].set_ylabel("RMSE Reduction (%)")
        axes[idx].set_title(title)
        axes[idx].grid(alpha=0.3)

    fig.savefig(HERE / "v2_fig4_paired_statistics.png", dpi=160)
    plt.close(fig)
    print("Saved v2_fig4_paired_statistics.png")


if __name__ == "__main__":
    main()
