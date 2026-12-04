"""Experiment 3: 6PUS closed-chain constraint contribution, Jacobian SVD, and 21D ESKF observability."""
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

from common_io import (  # noqa: E402
    DATA_ROOT,
    SESSIONS,
    compute_metrics,
    load_calibration,
    load_causal_pairs,
    load_geometry,
    make_kinematics,
    read_jsonl,
    steps_to_meters,
)
from model import EndpointESKF, Extrinsics, Noise, State, mechanical, pose as model_pose, pose_H  # noqa: E402
from initialization import endpoint_from_mechanical  # noqa: E402
from pus6_kinematics.kinematics_interface import KinematicsError  # noqa: E402


def compute_ik_jacobian(kin, p: np.ndarray, R: np.ndarray) -> np.ndarray:
    """Compute 6x6 Jacobian J_q = d(q)/d[dp, dtheta_left] at (p, R)."""
    def f(dx: np.ndarray) -> np.ndarray:
        p_pert = p + dx[:3]
        R_pert = Rotation.from_rotvec(dx[3:]).as_matrix() @ R
        euler = Rotation.from_matrix(R_pert).as_euler("xyz")
        return np.asarray(kin.inverse_kinematics(np.r_[p_pert, euler]), dtype=float)

    return approx_derivative(f, np.zeros(6), method="3-point")


def run_eskf_comparison(session_name: str, cal: dict, geom: dict):
    """Compare Dual-IMU Open-Loop vs Dual-IMU + 6PUS Closed-Chain ESKF vs CCSV Full."""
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
            imu_events.append((avail, 0, side, h, np.asarray(r["gyro_rad_s"], float), np.asarray(r["accel_m_s2"], float)))

    fb_events = [(int(fb["monotonic_ns"]), 1, "J", fb) for fb in read_jsonl(obs / "feedback.jsonl")]
    events = imu_events + fb_events
    events.sort(key=lambda x: (x[0], x[1]))

    pairs, meta = load_causal_pairs(session_name)
    pw = meta["phase_win"]
    kin = make_kinematics()

    ext = Extrinsics(
        C_B_IB=np.asarray(cal["C_B_IB"], float),
        C_P_IP=np.asarray(cal["C_P_IP"], float),
        l_B_m=np.asarray(cal["l_B_m"], float),
        l_P_m=np.asarray(cal["l_P_m"], float),
        status=cal["status"],
    )
    noise = Noise()

    # Measurement noise covariance for 6-DOF FK pose from encoder quantization (7.22 um)
    # Using J_q^-1 * (var_q * I_6) * J_q^-T
    var_q = (25e-6 / np.sqrt(12.0)) ** 2

    by_consume: dict[int, list[dict]] = {}
    for p in pairs:
        by_consume.setdefault(p["consume_ns"], []).append(p)
    consume_groups = sorted(by_consume.items())
    c_idx, n_c = 0, len(consume_groups)

    eskf_closed = None
    eskf_open = None
    latest_imu = {"B": None, "P": None}
    last_t = None

    # Diagnostics logs
    svd_logs = []
    cov_logs = []
    traj_logs = []
    errs_open, errs_closed, errs_ccsv = [], [], []
    errs_closed_sust, errs_open_sust, errs_ccsv_sust = [], [], []

    for ev in events:
        t_ev = ev[0]
        while c_idx < n_c and consume_groups[c_idx][0] < t_ev:
            c_ns, plist = consume_groups[c_idx]
            if eskf_closed is not None and latest_imu["B"] is not None and latest_imu["P"] is not None:
                raw_cur = dict(
                    gB=latest_imu["B"][0], aB=latest_imu["B"][1],
                    gP=latest_imu["P"][0], aP=latest_imu["P"][1],
                )
                p_cl, R_cl, v_cl, nu_cl, _ = eskf_closed.output(raw_cur)
                p_op, R_op, v_op, nu_op, _ = eskf_open.output(raw_cur)

                for p in plist:
                    ax = p["axis"] - 1
                    dt_p = (p["target_rx_ns"] - c_ns) * 1e-9
                    p_pred_cl = p_cl + dt_p * v_cl
                    R_pred_cl = Rotation.from_rotvec(dt_p * nu_cl).as_matrix() @ R_cl
                    q_cl = kin.inverse_kinematics(np.r_[p_pred_cl, Rotation.from_matrix(R_pred_cl).as_euler("xyz")])

                    p_pred_op = p_op + dt_p * v_op
                    R_pred_op = Rotation.from_rotvec(dt_p * nu_op).as_matrix() @ R_op
                    try:
                        q_op = kin.inverse_kinematics(np.r_[p_pred_op, Rotation.from_matrix(R_pred_op).as_euler("xyz")])
                        e_op = float(q_op[ax]) - p["q_meas_m"]
                    except KinematicsError:
                        e_op = float("nan")

                    e_cl = float(q_cl[ax]) - p["q_meas_m"]
                    e_cc = p["ccsv_q_m"] - p["q_meas_m"]
                    errs_closed.append(e_cl)
                    errs_open.append(e_op)
                    errs_ccsv.append(e_cc)
                    if p["phase"] == "sustained":
                        errs_closed_sust.append(e_cl)
                        errs_open_sust.append(e_op)
                        errs_ccsv_sust.append(e_cc)

                p0_ccsv = np.array([plist[0]["p_ccsv_x"], plist[0]["p_ccsv_y"], plist[0]["p_ccsv_z"]])
                traj_logs.append(dict(
                    t_s=(c_ns - pw.on_start_ns) * 1e-9,
                    phase=plist[0]["phase"],
                    p_cl=p_cl.tolist(),
                    p_op=p_op.tolist(),
                    p_ccsv=p0_ccsv.tolist(),
                    v_cl=v_cl.tolist(),
                    v_op=v_op.tolist(),
                ))
            c_idx += 1

        if ev[1] == 0:
            avail, _, side, h, g, a = ev
            latest_imu[side] = (g, a)
            if eskf_closed is not None and latest_imu["B"] is not None and latest_imu["P"] is not None:
                dt = (avail - last_t) * 1e-9 if last_t is not None else 0.0
                if 0.0 < dt <= 0.025:
                    raw_cur = dict(
                        gB=latest_imu["B"][0], aB=latest_imu["B"][1],
                        gP=latest_imu["P"][0], aP=latest_imu["P"][1],
                    )
                    eskf_closed.predict(raw_cur, dt)
                    eskf_open.predict(raw_cur, dt)
                last_t = avail
        else:
            fb = ev[3]
            if any(int(fc) != 0 for fc in fb["raw"].get("fault_codes", [0] * 6)):
                continue
            q_m = steps_to_meters(fb["raw"]["raw_steps"], geom)
            pose_fk = np.asarray(kin.forward_kinematics(q_m), dtype=float)
            p_fk = pose_fk[:3]
            R_fk = Rotation.from_euler("xyz", pose_fk[3:]).as_matrix()

            if eskf_closed is None:
                if latest_imu["B"] is not None and latest_imu["P"] is not None:
                    raw_init = dict(
                        gB=latest_imu["B"][0], aB=latest_imu["B"][1],
                        gP=latest_imu["P"][0], aP=latest_imu["P"][1],
                    )
                    s0 = endpoint_from_mechanical(p_fk, R_fk, np.zeros(3), raw_init, cal)
                    eskf_closed = EndpointESKF(s0.copy(), ext, noise, gate=None, robust_pose=True)
                    eskf_open = EndpointESKF(s0.copy(), ext, noise, gate=None, robust_pose=False)
                    last_t = ev[0]
            else:
                # Compute 6PUS Jacobian J_q = dq / d[dp, dtheta] and R_pose = J_q^-1 (var_q I) J_q^-T
                J_q = compute_ik_jacobian(kin, p_fk, R_fk)
                J_inv = np.linalg.inv(J_q)
                Rm = J_inv @ (var_q * np.eye(6)) @ J_inv.T
                Rm = 0.5 * (Rm + Rm.T)

                res_u = eskf_closed.update(p_fk, R_fk, Rm)
                # Closed-chain residual in slider space (um)
                p_hat, R_hat = model_pose(eskf_closed.state, ext)
                q_hat = np.asarray(kin.inverse_kinematics(np.r_[p_hat, Rotation.from_matrix(R_hat).as_euler("xyz")]), dtype=float)
                res_q_um = (q_m - q_hat) * 1e6

                # SVD of J_q (6x6) and H_q = J_q @ pose_H (6x21)
                svals_6 = np.linalg.svd(J_q, compute_uv=False)
                H_21 = J_q @ pose_H(eskf_closed.state, ext)
                svals_21 = np.linalg.svd(H_21, compute_uv=False)
                ph = pw.classify(ev[0])
                if pw.on_start_ns <= ev[0] < pw.on_end_ns:
                    svd_logs.append(dict(
                        phase=ph,
                        svals_6=svals_6.tolist(),
                        cond_6=float(svals_6[0] / max(svals_6[-1], 1e-12)),
                        svals_21=svals_21.tolist(),
                        res_q_rms_um=float(np.sqrt(np.mean(res_q_um ** 2))),
                        nis=float(res_u["nis"]),
                    ))
                    std_cl = np.sqrt(np.diag(eskf_closed.P))
                    std_op = np.sqrt(np.diag(eskf_open.P))
                    cov_logs.append(dict(
                        t_s=(ev[0] - pw.on_start_ns) * 1e-9,
                        phase=ph,
                        cl_pos_std_mm=float(np.linalg.norm(std_cl[0:3]) * 1e3),
                        op_pos_std_mm=float(np.linalg.norm(std_op[0:3]) * 1e3),
                        cl_vel_std_mms=float(np.linalg.norm(std_cl[3:6]) * 1e3),
                        op_vel_std_mms=float(np.linalg.norm(std_op[3:6]) * 1e3),
                        cl_rot_std_mrad=float(np.linalg.norm(std_cl[6:9]) * 1e3),
                        op_rot_std_mrad=float(np.linalg.norm(std_op[6:9]) * 1e3),
                        cl_ba_std=float(np.linalg.norm(std_cl[15:21])),
                    ))

    errs_open_arr = np.asarray(errs_open)
    valid_op = np.isfinite(errs_open_arr)
    errs_open_sust_arr = np.asarray(errs_open_sust)
    valid_op_s = np.isfinite(errs_open_sust_arr)

    summary = dict(
        session=session_name,
        all_open_rmse_um=compute_metrics(errs_open_arr[valid_op])["rmse_um"] if np.any(valid_op) else float("nan"),
        all_open_valid_frac=float(np.mean(valid_op)),
        all_closed_rmse_um=compute_metrics(np.asarray(errs_closed))["rmse_um"],
        all_ccsv_rmse_um=compute_metrics(np.asarray(errs_ccsv))["rmse_um"],
        sust_open_rmse_um=compute_metrics(errs_open_sust_arr[valid_op_s])["rmse_um"] if np.any(valid_op_s) else float("nan"),
        sust_closed_rmse_um=compute_metrics(np.asarray(errs_closed_sust))["rmse_um"],
        sust_ccsv_rmse_um=compute_metrics(np.asarray(errs_ccsv_sust))["rmse_um"],
        cond_6_mean=float(np.mean([r["cond_6"] for r in svd_logs])),
        cond_6_max=float(np.max([r["cond_6"] for r in svd_logs])),
        svals_6_mean=np.mean([r["svals_6"] for r in svd_logs], axis=0).tolist(),
        res_q_rms_um_mean=float(np.mean([r["res_q_rms_um"] for r in svd_logs])),
        cl_pos_std_end_mm=cov_logs[-1]["cl_pos_std_mm"] if cov_logs else float("nan"),
        op_pos_std_end_mm=cov_logs[-1]["op_pos_std_mm"] if cov_logs else float("nan"),
        cl_vel_std_end_mms=cov_logs[-1]["cl_vel_std_mms"] if cov_logs else float("nan"),
        op_vel_std_end_mms=cov_logs[-1]["op_vel_std_mms"] if cov_logs else float("nan"),
    )
    return summary, svd_logs, cov_logs, traj_logs


def main() -> None:
    cal = load_calibration()
    geom = load_geometry()
    summaries = []
    all_cov = {}
    all_traj = {}
    all_svd = {}

    for sname in ("A085", "A086_3"):
        print(f"Running Experiment 3 on {sname}...")
        summ, svd_logs, cov_logs, traj_logs = run_eskf_comparison(sname, cal, geom)
        summaries.append(summ)
        all_cov[sname] = cov_logs
        all_traj[sname] = traj_logs
        all_svd[sname] = svd_logs
        print(f"  {sname}: OpenRMSE={summ['sust_open_rmse_um']:.1f} um, ClosedESKF={summ['sust_closed_rmse_um']:.2f} um, CCSV={summ['sust_ccsv_rmse_um']:.2f} um")
        print(f"  J_q singular values mean: {[round(x, 4) for x in summ['svals_6_mean']]}, cond={summ['cond_6_mean']:.2f}")

    out_csv = HERE / "exp3_closed_chain_observability.csv"
    with out_csv.open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(summaries[0].keys()))
        w.writeheader()
        w.writerows(summaries)
    print(f"Saved {out_csv}")

    # Figure 3: Closed-chain observability (Jacobian SVD, pos/vel std, XYZ comparison)
    fig, axes = plt.subplots(2, 2, figsize=(13, 8.5), layout="constrained")

    # (0,0) J_q singular values across static vs sustained
    for sname, marker in (("A085", "o-"), ("A086_3", "s--")):
        s_stat = np.mean([r["svals_6"] for r in all_svd[sname] if r["phase"] == "static"], axis=0)
        s_sust = np.mean([r["svals_6"] for r in all_svd[sname] if r["phase"] == "sustained"], axis=0)
        axes[0, 0].plot(range(1, 7), s_stat, marker, label=f"{sname} Static")
        axes[0, 0].plot(range(1, 7), s_sust, marker, alpha=0.7, label=f"{sname} Sustained")
    axes[0, 0].set_yscale("log")
    axes[0, 0].set_xlabel("Singular Value Index")
    axes[0, 0].set_ylabel("Singular Value of J_q = ∂q/∂[p, θ]")
    axes[0, 0].set_title("6PUS Closed-Chain Jacobian Singular Values")
    axes[0, 0].legend(fontsize=8)
    axes[0, 0].grid(alpha=0.3)

    # (0,1) Position std: Open-loop vs Closed-Chain ESKF
    for sname in ("A085", "A086_3"):
        c = all_cov[sname]
        t = [r["t_s"] for r in c]
        axes[0, 1].plot(t, [r["op_pos_std_mm"] for r in c], "--", label=f"{sname} Open-Loop")
        axes[0, 1].plot(t, [r["cl_pos_std_mm"] for r in c], "-", label=f"{sname} +6PUS Closed-Chain")
    axes[0, 1].set_yscale("log")
    axes[0, 1].set_xlabel("Time in Shadow ON (s)")
    axes[0, 1].set_ylabel("Position 1σ Std (mm)")
    axes[0, 1].set_title("21D ESKF Position Uncertainty: Open-Loop vs Closed-Chain")
    axes[0, 1].legend(fontsize=8)
    axes[0, 1].grid(alpha=0.3)

    # (1,0) Velocity std: Open-loop vs Closed-Chain ESKF
    for sname in ("A085", "A086_3"):
        c = all_cov[sname]
        t = [r["t_s"] for r in c]
        axes[1, 0].plot(t, [r["op_vel_std_mms"] for r in c], "--", label=f"{sname} Open-Loop")
        axes[1, 0].plot(t, [r["cl_vel_std_mms"] for r in c], "-", label=f"{sname} +6PUS Closed-Chain")
    axes[1, 0].set_yscale("log")
    axes[1, 0].set_xlabel("Time in Shadow ON (s)")
    axes[1, 0].set_ylabel("Velocity 1σ Std (mm/s)")
    axes[1, 0].set_title("21D ESKF Velocity Uncertainty: Open-Loop vs Closed-Chain")
    axes[1, 0].legend(fontsize=8)
    axes[1, 0].grid(alpha=0.3)

    # (1,1) A085 XYZ estimation difference: Closed-Chain ESKF vs CCSV Full
    tr = all_traj["A085"]
    t_tr = [r["t_s"] for r in tr]
    dp_xyz = np.array([np.array(r["p_cl"]) - np.array(r["p_ccsv"]) for r in tr]) * 1e3
    for idx, ax_lbl in enumerate("XYZ"):
        axes[1, 1].plot(t_tr, dp_xyz[:, idx], label=f"Δ{ax_lbl} (ESKF - CCSV)", lw=0.9)
    axes[1, 1].set_xlabel("Time in Shadow ON (s)")
    axes[1, 1].set_ylabel("XYZ Difference (mm)")
    axes[1, 1].set_title("A085 Estimated XYZ: 21D Closed-Chain ESKF vs CCSV Full")
    axes[1, 1].legend(fontsize=8)
    axes[1, 1].grid(alpha=0.3)

    fig.savefig(HERE / "fig3_closed_chain_observability.png", dpi=160)
    plt.close(fig)
    print("Saved fig3_closed_chain_observability.png")


if __name__ == "__main__":
    main()
