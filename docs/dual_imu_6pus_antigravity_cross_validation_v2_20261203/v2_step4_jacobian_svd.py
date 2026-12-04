"""V2 Step 4: Characteristic-length-normalized 6PUS Jacobian SVD & right singular vector analysis."""
from __future__ import annotations

import csv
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
    DATA_ROOT,
    SESSIONS,
    load_causal_pairs,
    load_geometry,
    make_kinematics,
    read_jsonl,
    steps_to_meters,
)


def compute_ik_jacobian(kin, p: np.ndarray, R: np.ndarray) -> np.ndarray:
    def f(dx: np.ndarray) -> np.ndarray:
        p_pert = p + dx[:3]
        R_pert = Rotation.from_rotvec(dx[3:]).as_matrix() @ R
        euler = Rotation.from_matrix(R_pert).as_euler("xyz")
        return np.asarray(kin.inverse_kinematics(np.r_[p_pert, euler]), dtype=float)

    return approx_derivative(f, np.zeros(6), method="3-point")


def main() -> None:
    geom = load_geometry()
    kin = make_kinematics()

    # Characteristic length L_c = RMS radius of platform anchors in XY plane
    plat_anchors = np.asarray(kin.platform_anchors_body, dtype=float)
    L_c = float(np.sqrt(np.mean(np.sum(plat_anchors[:, :2] ** 2, axis=1))))
    print(f"Platform characteristic length L_c = {L_c:.6f} m ({L_c*1e3:.2f} mm)")

    D_inv = np.diag([1.0, 1.0, 1.0, 1.0 / L_c, 1.0 / L_c, 1.0 / L_c])
    quant_std_um = (25e-6 / np.sqrt(12.0)) * 1e6  # 7.217 um

    rows = []
    v_mats = {}
    svals_summary = {}

    for sname in ("A085", "A086_3"):
        sdir = DATA_ROOT / SESSIONS[sname]
        _, meta = load_causal_pairs(sname)
        pw = meta["phase_win"]
        fb_rows = read_jsonl(sdir / "observer/feedback.jsonl")

        for ph_target in ("static", "sustained"):
            sub_fb = [
                fb for fb in fb_rows
                if not any(int(fc) != 0 for fc in fb["raw"].get("fault_codes", [0] * 6))
                and pw.on_start_ns <= int(fb["monotonic_ns"]) < pw.on_end_ns
                and pw.classify(int(fb["monotonic_ns"])) == ph_target
            ]
            # Sample every 10th batch to cover full trajectory cleanly
            sampled = sub_fb[::10]
            svals_raw_list, svals_norm_list, cond_raw_list, cond_norm_list = [], [], [], []
            V_last = None
            for fb in sampled:
                q_m = steps_to_meters(fb["raw"]["raw_steps"], geom)
                pose_fk = np.asarray(kin.forward_kinematics(q_m), dtype=float)
                p_fk = pose_fk[:3]
                R_fk = Rotation.from_euler("xyz", pose_fk[3:]).as_matrix()
                J_raw = compute_ik_jacobian(kin, p_fk, R_fk)
                J_norm = J_raw @ D_inv

                sr = np.linalg.svd(J_raw, compute_uv=False)
                U, sn, Vt = np.linalg.svd(J_norm, full_matrices=True)
                svals_raw_list.append(sr)
                svals_norm_list.append(sn)
                cond_raw_list.append(sr[0] / sr[-1])
                cond_norm_list.append(sn[0] / sn[-1])
                V_last = Vt.T  # columns are right singular vectors

            sr_mean = np.mean(svals_raw_list, axis=0)
            sn_mean = np.mean(svals_norm_list, axis=0)
            svals_summary[(sname, ph_target)] = (sr_mean, sn_mean)
            v_mats[(sname, ph_target)] = V_last

            for idx in range(6):
                v_col = V_last[:, idx]
                dom_idx = int(np.argmax(np.abs(v_col)))
                dom_lbl = ["x", "y", "z", "Lc*roll", "Lc*pitch", "Lc*yaw"][dom_idx]
                pose_noise_um = quant_std_um / sn_mean[idx]
                rows.append(dict(
                    session=sname,
                    phase=ph_target,
                    mode_idx=idx + 1,
                    L_c_m=round(L_c, 6),
                    sigma_raw=round(float(sr_mean[idx]), 6),
                    sigma_norm=round(float(sn_mean[idx]), 6),
                    cond_raw_mean=round(float(np.mean(cond_raw_list)), 3),
                    cond_norm_mean=round(float(np.mean(cond_norm_list)), 3),
                    pose_noise_1sigma_um=round(float(pose_noise_um), 3),
                    dominant_dir=dom_lbl,
                    v_x=round(float(v_col[0]), 4),
                    v_y=round(float(v_col[1]), 4),
                    v_z=round(float(v_col[2]), 4),
                    v_roll=round(float(v_col[3]), 4),
                    v_pitch=round(float(v_col[4]), 4),
                    v_yaw=round(float(v_col[5]), 4),
                ))
            print(
                f"{sname} {ph_target:9s}: cond_raw={np.mean(cond_raw_list):.2f}, "
                f"cond_norm={np.mean(cond_norm_list):.2f}, "
                f"sn={[round(x,4) for x in sn_mean]}"
            )

    out_csv = HERE / "v2_step4_jacobian_svd.csv"
    with out_csv.open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    print(f"Saved {out_csv}")

    # Plot Figure 3: Normalized singular values + right singular vector heatmap (A085 sustained)
    fig, axes = plt.subplots(1, 2, figsize=(13, 5.0), layout="constrained")
    for sname, ls in (("A085", "o-"), ("A086_3", "s--")):
        for ph in ("static", "sustained"):
            _, sn = svals_summary[(sname, ph)]
            axes[0].plot(range(1, 7), sn, ls, label=f"{sname} {ph}")
    axes[0].set_yscale("log")
    axes[0].set_xticks(range(1, 7))
    axes[0].set_xlabel("Singular Mode Index")
    axes[0].set_ylabel("Normalized Singular Value (m / m)")
    axes[0].set_title(f"Length-Normalized 6PUS Jacobian SVD (L_c={L_c*1e3:.1f} mm)")
    axes[0].legend(fontsize=8)
    axes[0].grid(alpha=0.3)

    V_show = np.abs(v_mats[("A085", "sustained")])
    im = axes[1].imshow(V_show, cmap="YlGnBu", vmin=0.0, vmax=1.0)
    axes[1].set_xticks(range(6))
    axes[1].set_xticklabels([f"v{i+1}" for i in range(6)])
    axes[1].set_yticks(range(6))
    axes[1].set_yticklabels(["Δx", "Δy", "Δz", "Lc·Δroll", "Lc·Δpitch", "Lc·Δyaw"])
    axes[1].set_title("Right Singular Vector |V| (A085 Sustained)")
    for i in range(6):
        for j in range(6):
            axes[1].text(j, i, f"{V_show[i, j]:.2f}", ha="center", va="center",
                         color="white" if V_show[i, j] > 0.5 else "black", fontsize=8)
    fig.colorbar(im, ax=axes[1], fraction=0.046, pad=0.04)

    fig.savefig(HERE / "v2_fig3_jacobian_svd.png", dpi=160)
    plt.close(fig)
    print("Saved v2_fig3_jacobian_svd.png")


if __name__ == "__main__":
    main()
