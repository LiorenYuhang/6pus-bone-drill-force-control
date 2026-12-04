"""Matched endpoint ablations and local closure observability on A08 inputs."""
import argparse
from pathlib import Path

import offline_replay as replay
import numpy as np
from scipy.spatial.transform import Rotation

from initialization import endpoint_from_mechanical
from model import EndpointESKF, Noise, inputs, linearize, mechanical, pose, pose_H
from run_replay import save_json


MODES = ("gyro_only", "base_acc", "platform_acc", "dual_acc")
METHODS = tuple(f"{k}_short" for k in MODES) + tuple(f"{k}_open" for k in MODES) + (
    "dual_acc_closed", "dual_acc_free")
BLOCK_NS = 1_000_000_000
G = 9.80665


def mode_input(mode, state, cal, raw, g_ref):
    if mode == "dual_acc":
        return raw
    if mode == "base_acc":
        return dict(raw, aP=state.baP + cal.C_P_IP.T @ state.R.T @ g_ref)
    if mode == "platform_acc":
        return dict(raw, aB=state.baB + cal.C_B_IB.T @ g_ref)
    return dict(raw, aB=state.baB, aP=state.baP)


def query_arrays(n):
    return {key: np.full((n, d), np.nan) for key, d in (("p", 3), ("v", 3), ("quaternion", 4), ("q", 6))}


def fk_observability(kinematics, state, extrinsics, geo):
    pos, rot = geo["p"], geo["R"]
    q = kinematics.kin.inverse_kinematics(np.r_[pos, Rotation.from_matrix(rot).as_euler("xyz")])
    J, Jbar = kinematics.compute_constraint_jacobian(q, np.r_[pos, Rotation.from_matrix(rot).as_euler("xyz")])
    _, sv, V = np.linalg.svd(Jbar)
    Jp, Jr = J[:, :3], J[:, 3:]
    Q, _ = np.linalg.qr(Jr)
    marginal = Jp - Q @ (Q.T @ Jp)
    _, sv_t, V_t = np.linalg.svd(marginal, full_matrices=False)
    # LSB-only sensitivity is local, nominal-geometry and independent-axis.
    sigma_q = 25e-6 / np.sqrt(12)
    inv = np.linalg.inv(J)
    p_sigma = np.linalg.norm(inv[:3], axis=1) * sigma_q
    p_sigma_fixed_R = np.sqrt(np.diag(np.linalg.inv(Jp.T @ Jp))) * sigma_q
    # For the raw slider observation h(q), the pose chain rule is J Hpose.
    H = J @ pose_H(state, extrinsics)
    return dict(J_slider_over_pose=J.tolist(), H_slider_21=H.tolist(), scaled_singular_values=sv.tolist(),
                scaled_condition=float(sv[0]/sv[-1]), weak_pose_direction=V[-1].tolist(),
                marginal_xyz_singular_values=sv_t.tolist(), weak_xyz_direction=V_t[-1].tolist(),
                xyz_quant_sigma_um=(p_sigma*1e6).tolist(),
                xyz_quant_sigma_known_rotation_um=(p_sigma_fixed_R*1e6).tolist())


def verify_jacobian(kin, geo, analytical):
    step = 1e-7
    columns = []
    for col in range(6):
        dt, dr = np.split(np.eye(6)[col]*step, 2)
        q = [kin.inverse_kinematics(np.r_[geo["p"]+sign*dt,
                  Rotation.from_matrix(Rotation.from_rotvec(sign*dr).as_matrix()@geo["R"]).as_euler("xyz")])
             for sign in (-1, 1)]
        columns.append((np.array(q[1])-q[0])/(2*step))
    error = float(np.max(abs(np.asarray(columns).T-np.asarray(analytical))))
    if error > 1e-6:
        raise ValueError(f"geometric Jacobian convention mismatch: {error}")
    return error


def run(session, calibration, out):
    model = replay.CcsvOnlineEstimatorV2(calibration, session.geometry)
    e, kin, kinematics = model.cal, model.kin, model.geo.baseline
    n = len(session.states)
    data = {method: query_arrays(n) for method in METHODS}
    accel = {k: np.full((n, 3), np.nan) for k in ("fb", "fp_in_B", "gravity_in_B", "dynamic_B", "dynamic_P",
                                                "differential", "centripetal_B", "centripetal_P_in_B",
                                                "tangential_B", "tangential_P_in_B")}
    accel["source_skew_ms"] = np.full(n, np.nan)
    slots, states = {}, {}
    closed = None
    initial = block = last = None
    phi = np.eye(21)
    scales = None
    g_ref = e.C_B_IB @ (session.quiet_base_accel - calibration["biases"]["accel_bias_B"])
    g_ref *= G / np.linalg.norm(g_ref)
    previous_gyro = {}
    innovations, observability, local_stack = [], [], []
    stacked, jac_checks = [], []
    lower = session.manifest["window_ns"][0]

    def available(t):
        if len(slots) != 2 or any(t-slots[k][0] > replay.AGE_LIMIT_NS for k in ("B", "P")):
            return None
        return dict(gB=slots["B"][2], aB=slots["B"][3], gP=slots["P"][2], aP=slots["P"][3])

    def iso(mode):
        return mode.removesuffix("_short").removesuffix("_open") if mode != "dual_acc_free" else "dual_acc"

    def advance(start, end):
        nonlocal phi, g_ref
        # Query timestamps are common integration splits for every branch.
        while start < end:
            step = min(end-start, 10_000_000)
            dt = step*1e-9
            u = available(start+step)
            if u is None:
                if closed is not None:
                    closed.predict_missing(dt)
                for s in states.values():
                    s.d += s.w*dt
                F = np.zeros((21, 21)); F[:3, 3:6] = np.eye(3)
                phi = (np.eye(21) + F*dt) @ phi
            else:
                if closed is not None:
                    # Dynamics-only observability along the matched open run.
                    F, _ = linearize(states["dual_acc_open"], e, u)
                    A = F*dt
                    phi = (np.eye(21) + A + .5*A@A) @ phi
                    closed.predict(u, dt)
                wB = e.C_B_IB @ (u["gB"]-calibration["biases"]["gyro_bias_B"])
                mid_gravity = Rotation.from_rotvec(-.5*dt*wB).apply(g_ref)
                for name, s in states.items():
                    use = mode_input(iso(name), s, e, u, mid_gravity)
                    model._propagate(s, s.R, use, dt)
                g_ref = Rotation.from_rotvec(-dt*wB).apply(g_ref)
            start += step

    def mark_block():
        if len(local_stack) < 2:
            return
        stacked_matrix = np.concatenate(local_stack)
        _, singular, vt = np.linalg.svd(stacked_matrix, full_matrices=False)
        stacked.append(dict(block=int(block), rows=len(stacked_matrix), normalized_singular_values=(singular/singular[0]).tolist(),
                            rank_at_relative_1e3=int(np.sum(singular > singular[0]*1e-3)),
                            rank_at_relative_1e6=int(np.sum(singular > singular[0]*1e-6)),
                            weakest_state_direction=vt[-1].tolist()))

    def xyz_q(s, raw):
        p, r, v, _, _ = mechanical(s, e, raw)
        if np.isfinite(p).all() and np.isfinite(r).all():
            q = model._safe_ik(p, r)
        else:
            q = None
        return p, r, v, q

    def update_residual(s, geo, raw):
        p, _, _, q = xyz_q(s, raw)
        return dict(xyz_um=((p-geo["p"])*1e6).tolist(),
                    slider_um=None if q is None else ((q-geo["q"])*1e6).tolist())

    for stamp, kind, row in replay.timeline(session):
        if last is not None:
            advance(last, stamp)
        last = stamp
        if kind == 0:
            source, side, identity, g, a = row
            if not 0 <= stamp-source <= replay.AGE_LIMIT_NS or (side in slots and identity <= slots[side][1]):
                continue
            if side in slots:
                previous_gyro[side] = slots[side]
            slots[side] = (source, identity, np.asarray(g), np.asarray(a))
            continue
        raw = available(stamp)
        if kind == 1:
            geo = session.anchors[stamp][0]
            if geo is None or raw is None:
                continue
            seed = endpoint_from_mechanical(geo["p"], geo["R"], geo["v"], raw, calibration)
            if initial is None:
                initial = stamp
                states["dual_acc_free"] = seed.copy()
            block_index = (stamp-lower)//BLOCK_NS
            for name in MODES:
                states[f"{name}_short"] = seed.copy()
            if block != block_index:
                mark_block()
                local_stack.clear()
                phi = np.eye(21)
                block = block_index
                for name in MODES:
                    states[f"{name}_open"] = seed.copy()
                closed = EndpointESKF(seed.copy(), e, Noise(), robust_pose=True)
                scales = np.sqrt(np.diag(closed.P))
            else:
                op = update_residual(states["dual_acc_open"], geo, raw)
                prior = update_residual(closed.state, geo, raw)
                out_update = closed.update(geo["p"], geo["R"], geo["covariance"][:6, :6])
                posterior = update_residual(closed.state, geo, raw)
                innovations.append(dict(stamp_ns=stamp, block=block, open=op, closed_prior=prior,
                                        closed_posterior=posterior, weight=out_update["robust_weight"],
                                        accepted=out_update["accepted"]))
            obs = fk_observability(kinematics, seed, e, geo)
            observability.append(dict(stamp_ns=stamp, block=block, **obs))
            if len(observability) in (1, 300, 600, 900, 1200):
                jac_checks.append(verify_jacobian(kin, geo, obs["J_slider_over_pose"]))
            H = pose_H(states["dual_acc_open"], e)
            L = np.linalg.cholesky(geo["covariance"][:6,:6])
            local_stack.append(np.linalg.solve(L, (H@phi)*scales))
            continue
        if not states or raw is None:
            continue
        i, packet = row
        if any(slots[k][1] > packet["imu_source_id_ns"][k] for k in ("B", "P")):
            continue
        for name, s in (*states.items(), ("dual_acc_closed", closed.state)):
            p, r, v, q = xyz_q(s, raw)
            result = data[name]
            result["p"][i], result["v"][i] = p, v
            if q is not None and np.isfinite(v).all():
                result["q"][i], result["quaternion"][i] = q, Rotation.from_matrix(r).as_quat()
        s = states["dual_acc_short"]
        b, p, fb, fp = inputs(s, e, raw)
        fP = s.R @ fp
        accel["fb"][i], accel["fp_in_B"][i], accel["gravity_in_B"][i] = fb, fP, g_ref
        accel["dynamic_B"][i], accel["dynamic_P"][i] = fb-g_ref, fP-g_ref
        accel["differential"][i] = fP-fb
        accel["centripetal_B"][i] = np.cross(b, np.cross(b, e.l_B_m))
        accel["centripetal_P_in_B"][i] = s.R @ np.cross(p, np.cross(p, e.l_P_m))
        accel["source_skew_ms"][i] = (slots["P"][0]-slots["B"][0])*1e-6
        for side, w, install, bias, lever, output_rotation in (
            ("B", b, e.C_B_IB, s.bgB, e.l_B_m, np.eye(3)), ("P", p, e.C_P_IP, s.bgP, e.l_P_m, s.R)
        ):
            prev = previous_gyro.get(side)
            if prev is None:
                continue
            dt = (slots[side][0]-prev[0])*1e-9
            if 0 < dt <= .025:
                alpha = (w-install@(prev[2]-bias))/dt
                field = "tangential_B" if side == "B" else "tangential_P_in_B"
                accel[field][i] = output_rotation @ np.cross(alpha, lever)
    mark_block()
    (out/session.name).mkdir(parents=True, exist_ok=False)
    np.savez_compressed(out/session.name/"methods.npz", **{f"{n}__{k}": v for n,m in data.items() for k,v in m.items()})
    np.savez_compressed(out/session.name/"accel_diagnostics.npz", **accel)
    save_json(out/session.name/"closure.json", dict(innovations=innovations, jacobians=observability,
              relative_horizon_observability=stacked, fd_max_error=max(jac_checks),
              gravity_reference="pre-window Base quiet median, fixed norm, causal dual-gyro transport",
              initial_stamp_ns=initial, reinitialize_interval_ns=BLOCK_NS,
              scope="mapped lower rank is numerical, conditional on model, scales and one-second window"))
    return {k: int(np.isfinite(v["q"]).all(axis=1).sum()) for k,v in data.items()}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--sessions", nargs="+", choices=replay.SESSIONS, default=list(replay.SESSIONS))
    args = parser.parse_args()
    calibration = replay.load(replay.bootstrap_v2.DEFAULT_CALIBRATION)
    for name in args.sessions:
        print(name, run(replay.load_session(name, calibration), calibration, args.out), flush=True)


if __name__ == "__main__":
    main()
