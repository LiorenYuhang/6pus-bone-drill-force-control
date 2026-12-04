"""200 Hz Asynchronous Event-Driven Online CCSV-DIF State Estimator.

Wraps the unmodified ClosedChainSubspaceVerifier and se3_synthesize_pose from
state_feedback_research/ccsv_fusion.py. Strictly causal:
- ~200 Hz Base/Platform IMU events propagate relative SE(3) pose & twist.
- ~50 Hz 6-axis encoder arrivals verify ONLY past prediction intervals and
  update channel credibility for subsequent propagation intervals.
- Zero ROS, zero serial, zero motor commands (hardware_write_count = 0).
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import time
import numpy as np
from scipy.spatial.transform import Rotation

import bootstrap_online
from ccsv_fusion import CcsvConfig, ChannelCredibility, ClosedChainSubspaceVerifier, se3_synthesize_pose
from estimation import GeometryStream
from initialization import endpoint_from_mechanical
from model import State, mechanical, nominal_step, pose
from reuse_c import extrinsics


def _rot_upd(R: np.ndarray, wb: np.ndarray, wp: np.ndarray, dt: float) -> np.ndarray:
    return Rotation.from_rotvec(-wb * dt).as_matrix() @ R @ Rotation.from_rotvec(wp * dt).as_matrix()


@dataclass
class _AnchorSnap:
    anchor_ns: int
    p0: np.ndarray
    R0: np.ndarray
    v0: np.ndarray
    nu0: np.ndarray
    q_hold: np.ndarray
    cred_at_anchor: ChannelCredibility


class CcsvOnlineEstimator:
    """Strictly causal 200 Hz IMU + 50 Hz closed-chain verified relative estimator."""

    def __init__(
        self,
        calibration: dict,
        geometry_cfg: dict,
        cfg: CcsvConfig | None = None,
        history_s: float = 0.10,
        imu_max_age_ms: float = 25.0,
        max_verify_gap_ms: float = 120.0,
        emit_min_dt_ms: float = 2.5,
        verify_stride: int = 1,
    ) -> None:
        self.calib = calibration
        self.cal = extrinsics(calibration)
        self.geo = GeometryStream(geometry_cfg, window=history_s)
        self.kin = self.geo.baseline.kin
        self.actuator = geometry_cfg["actuator"]
        self.cfg = cfg or CcsvConfig()
        self.verifier = ClosedChainSubspaceVerifier(self.cfg)
        self.imu_max_age_ns = int(round(imu_max_age_ms * 1e6))
        self.max_verify_gap_ns = int(round(max_verify_gap_ms * 1e6))
        self.emit_min_dt_ns = int(round(emit_min_dt_ms * 1e6))
        self.verify_stride = max(1, int(verify_stride))

        # Bounded causal ring buffers (strictly O(1) memory)
        self._imu_latest: dict[str, tuple[int, np.ndarray, np.ndarray] | None] = {"B": None, "P": None}
        self._imu_ring: deque[tuple[int, dict, int, int]] = deque(maxlen=512)
        self._anchor_ring: deque[_AnchorSnap] = deque(maxlen=48)
        self._origin_ns: int | None = None
        self._anchor: _AnchorSnap | None = None
        self._live_cur_ns: int = 0
        self._live_rot_d: np.ndarray | None = None
        self._live_state: State | None = None
        self._live_raw: dict | None = None
        self._cred = ChannelCredibility(0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, "encoder_hold")
        self._last_res_um = np.zeros(6)
        self._last_res_rms_um = 0.0
        self._last_emit_ns: int = 0
        self._last_verified_anchor_ns: int = -1
        self._joint_seq: int = 0
        self.output_seq: int = 0
        self.stats = dict(
            imu_b_in=0, imu_p_in=0, joint_in=0, imu_rejected=0, joint_rejected=0,
            verified_batches=0, verified_axes=0, imu_stale_ticks=0, outputs_emitted=0,
            hardware_write_count=0,
        )

    def _fresh_pair(self, now_ns: int) -> tuple[dict | None, float]:
        b, p = self._imu_latest["B"], self._imu_latest["P"]
        if b is None or p is None:
            return None, float("inf")
        age_b, age_p = now_ns - b[0], now_ns - p[0]
        max_age = max(age_b, age_p)
        if age_b < 0 or age_p < 0 or max_age > self.imu_max_age_ns:
            return None, max_age * 1e-6
        return dict(gB=b[1], aB=b[2], gP=p[1], aP=p[2]), max_age * 1e-6

    def _reset_live_from_anchor(self, snap: _AnchorSnap) -> None:
        raw, _ = self._fresh_pair(snap.anchor_ns)
        self._live_cur_ns = snap.anchor_ns
        self._live_rot_d = snap.R0.copy()
        self._live_raw = raw
        self._live_state = (
            endpoint_from_mechanical(snap.p0, snap.R0, snap.v0, raw, self.calib) if raw is not None else None
        )

    def _step_live(self, stop_ns: int, new_raw: dict | None) -> None:
        if self._anchor is None or stop_ns <= self._live_cur_ns:
            self._live_raw = new_raw
            return
        if self._live_raw is not None and self._live_state is not None and self._live_rot_d is not None:
            dt = (stop_ns - self._live_cur_ns) * 1e-9
            if 0.0 < dt <= 0.025:
                wb = self.cal.C_B_IB @ (self._live_raw["gB"] - self._live_state.bgB)
                wp = self.cal.C_P_IP @ (self._live_raw["gP"] - self._live_state.bgP)
                self._live_rot_d = _rot_upd(self._live_rot_d, wb, wp, dt)
                nominal_step(self._live_state, self.cal, self._live_raw, dt)
        self._live_cur_ns = stop_ns
        self._live_raw = new_raw
        if self._live_state is None and new_raw is not None:
            self._reset_live_from_anchor(self._anchor)

    def _emit_state(self, now_ns: int, imu_age_ms: float) -> dict:
        t_start = time.perf_counter_ns()
        an = self._anchor
        el = max(0.0, (now_ns - an.anchor_ns) * 1e-9)
        p_cv = an.p0 + el * an.v0
        R_cv = Rotation.from_rotvec(el * an.nu0).as_matrix() @ an.R0
        q_cv = np.asarray(self.kin.inverse_kinematics(np.r_[p_cv, Rotation.from_matrix(R_cv).as_euler("xyz")]), dtype=float)
        d_cv_rms = float(np.sqrt(np.mean((q_cv - an.q_hold) ** 2)))
        var_q = self.cfg.quant_std_m ** 2
        w_cv = (d_cv_rms * d_cv_rms) / (d_cv_rms * d_cv_rms + (self.cfg.cv_snr_k ** 2) * var_q)

        stale = self._live_raw is None or self._live_state is None or self._live_rot_d is None
        if stale:
            self.stats["imu_stale_ticks"] += 1
            cred = ChannelCredibility(w_cv, 0.0, 0.0, self._cred.f_cv, 0.0, 0.0, self._cred.separability, self._cred.eff_samples, "encoder_cv" if w_cv >= 0.1 else "encoder_hold")
            p_acc, R_gyro, v_acc, nu_gyro = p_cv, R_cv, an.v0, an.nu0
        else:
            c = self._cred
            cred = ChannelCredibility(w_cv, c.w_rot, c.w_trans, c.f_cv, c.f_rot, c.f_trans_orth, c.separability, c.eff_samples, c.mode)
            p_acc, _ = pose(self._live_state, self.cal)
            _, _, v_acc, nu_gyro, _ = mechanical(self._live_state, self.cal, self._live_raw)
            R_gyro = self._live_rot_d

        p_ver, R_ver = se3_synthesize_pose(an.p0, an.R0, p_cv, R_cv, R_gyro, p_acc, cred)
        rpy_ver = Rotation.from_matrix(R_ver).as_euler("xyz")
        q_ver = np.asarray(self.kin.inverse_kinematics(np.r_[p_ver, rpy_ver]), dtype=float)
        nu_ver = cred.w_rot * nu_gyro + (1.0 - cred.w_rot) * cred.w_cv * an.nu0
        v_ver = cred.w_cv * an.v0 + cred.w_trans * (v_acc - an.v0)
        self.output_seq += 1
        self.stats["outputs_emitted"] += 1
        comp_ns = time.perf_counter_ns() - t_start
        return dict(
            sequence=self.output_seq, stamp_ns=int(now_ns), anchor_ns=int(an.anchor_ns),
            p_BP_m=p_ver.tolist(), dp_short_m=(p_ver - an.p0).tolist(),
            quat_BP_xyzw=Rotation.from_matrix(R_ver).as_quat().tolist(), rpy_BP_rad=rpy_ver.tolist(),
            v_BP_m_s=v_ver.tolist(), nu_BP_rad_s=nu_ver.tolist(), q_pred_m=q_ver.tolist(),
            w_cv=cred.w_cv, w_rot=cred.w_rot, w_trans=cred.w_trans,
            f_cv=cred.f_cv, f_rot=cred.f_rot, f_trans_orth=cred.f_trans_orth,
            separability=cred.separability, mode=cred.mode,
            last_closed_chain_res_um=self._last_res_um.tolist(), last_closed_chain_rms_um=float(self._last_res_rms_um),
            imu_age_ms=float(imu_age_ms), encoder_age_ms=float(el * 1e3), imu_stale=bool(stale),
            compute_ns=int(comp_ns), hardware_write_count=0,
        )

    def on_imu(self, side: str, stamp_ns: int, gyro, accel) -> dict | None:
        g = np.asarray(gyro, dtype=float)
        a = np.asarray(accel, dtype=float)
        if side not in ("B", "P") or g.shape != (3,) or a.shape != (3,) or not (np.isfinite(g).all() and np.isfinite(a).all()):
            self.stats["imu_rejected"] += 1
            return None
        prev = self._imu_latest[side]
        if prev is not None and stamp_ns < prev[0]:
            self.stats["imu_rejected"] += 1
            return None
        self._imu_latest[side] = (int(stamp_ns), g, a)
        self.stats["imu_b_in" if side == "B" else "imu_p_in"] += 1
        raw, imu_age_ms = self._fresh_pair(stamp_ns)
        if raw is not None:
            b_ns, p_ns = self._imu_latest["B"][0], self._imu_latest["P"][0]
            if self._imu_ring and self._imu_ring[-1][0] == stamp_ns:
                self._imu_ring[-1] = (int(stamp_ns), raw, b_ns, p_ns)
            else:
                self._imu_ring.append((int(stamp_ns), raw, b_ns, p_ns))
        if self._anchor is None:
            return None
        self._step_live(stamp_ns, raw)
        if side == "B" and stamp_ns - self._last_emit_ns >= self.emit_min_dt_ns:
            self._last_emit_ns = int(stamp_ns)
            return self._emit_state(stamp_ns, imu_age_ms)
        return None

    def _imu_at_from_ring(self, ring: list, idx: int, t_ns: int) -> dict | None:
        if idx < 0 or idx >= len(ring):
            return None
        _, raw, b_ns, p_ns = ring[idx]
        if not (0 <= t_ns - b_ns <= self.imu_max_age_ns and 0 <= t_ns - p_ns <= self.imu_max_age_ns):
            return None
        return raw

    def _verify_interval(self, prev: _AnchorSnap, ready_ns: int, rx_ns: np.ndarray, q_meas: np.ndarray) -> dict | None:
        ring = list(self._imu_ring)
        if not ring:
            return None
        stamps = [r[0] for r in ring]
        t0 = prev.anchor_ns
        em = int(np.searchsorted(stamps, t0, side="right") - 1)
        start_raw = self._imu_at_from_ring(ring, em, t0)
        if start_raw is None:
            return None
        state = endpoint_from_mechanical(prev.p0, prev.R0, prev.v0, start_raw, self.calib)
        rot_d, cur = prev.R0.copy(), t0
        targets = [(int(rx_ns[ax]), ax) for ax in range(6) if t0 < int(rx_ns[ax]) <= min(ready_ns, t0 + self.max_verify_gap_ns)]
        if not targets:
            return None
        targets.sort()
        per_axis = []
        for ts, ax in targets:
            while cur < ts:
                nxt = stamps[em + 1] if em + 1 < len(stamps) else ts
                stop = min(ts, nxt)
                raw = self._imu_at_from_ring(ring, em, stop)
                if raw is None:
                    return None
                dt = (stop - cur) * 1e-9
                wb = self.cal.C_B_IB @ (raw["gB"] - state.bgB)
                wp = self.cal.C_P_IP @ (raw["gP"] - state.bgP)
                rot_d = _rot_upd(rot_d, wb, wp, dt)
                nominal_step(state, self.cal, raw, dt)
                cur = stop
                if stop == nxt and em + 1 < len(stamps):
                    em += 1
            el = (ts - t0) * 1e-9
            pcv = prev.p0 + el * prev.v0
            rcv = Rotation.from_rotvec(el * prev.nu0).as_matrix() @ prev.R0
            pacc, _ = pose(state, self.cal)
            qh = prev.q_hold[ax]
            qcv = float(self.kin.inverse_kinematics(np.r_[pcv, Rotation.from_matrix(rcv).as_euler("xyz")])[ax])
            qgy = float(self.kin.inverse_kinematics(np.r_[pcv, Rotation.from_matrix(rot_d).as_euler("xyz")])[ax])
            qin = float(self.kin.inverse_kinematics(np.r_[pacc, Rotation.from_matrix(rot_d).as_euler("xyz")])[ax])
            per_axis.append((ax, ts, float(q_meas[ax]), qh, qcv, qgy, qin, pcv, rcv, rot_d.copy(), pacc.copy()))
        d_cv_rms = float(np.sqrt(np.mean([(x[4] - x[3]) ** 2 for x in per_axis])))
        var_q = self.cfg.quant_std_m ** 2
        w_cv = (d_cv_rms * d_cv_rms) / (d_cv_rms * d_cv_rms + (self.cfg.cv_snr_k ** 2) * var_q)
        c0 = prev.cred_at_anchor
        cred_used = ChannelCredibility(w_cv, c0.w_rot, c0.w_trans, c0.f_cv, c0.f_rot, c0.f_trans_orth, c0.separability, c0.eff_samples, c0.mode)
        res_um = np.zeros(6)
        scored = []
        for ax, ts, qm, qh, qcv, qgy, qin, pcv, rcv, rd, pa in per_axis:
            pv, rv = se3_synthesize_pose(prev.p0, prev.R0, pcv, rcv, rd, pa, cred_used)
            qver = float(self.kin.inverse_kinematics(np.r_[pv, Rotation.from_matrix(rv).as_euler("xyz")])[ax])
            res_um[ax] = (qm - qver) * 1e6
            self.verifier.observe(ready_ns, qm, qh, qcv, qgy, qin)
            scored.append(dict(anchor_ns=t0, target_rx_ns=ts, ready_ns=ready_ns, axis=ax, actual=qm, q_hold=qh, q_cv=qcv, q_gyro=qgy, q_iner=qin, q_ccsv=qver))
        self._last_res_um = res_um
        self._last_res_rms_um = float(np.sqrt(np.mean(res_um ** 2)))
        self.stats["verified_batches"] += 1
        self.stats["verified_axes"] += len(scored)
        return dict(anchor_ns=t0, ready_ns=ready_ns, res_rms_um=self._last_res_rms_um, scored=scored)

    def on_joint_feedback(self, joint_event: dict) -> dict | None:
        self.stats["joint_in"] += 1
        ready_ns = int(joint_event["monotonic_ns"])
        if self._origin_ns is None:
            self._origin_ns = ready_ns
        raw = joint_event["raw"]
        steps = np.asarray(raw.get("raw_steps", []), dtype=float)
        rx = np.asarray(raw.get("per_axis_rx_done_monotonic_ns", []), dtype="int64")
        faults = raw.get("fault_codes", [0] * 6)
        valid_meas = (
            len(rx) == 6 and len(steps) == 6 and np.isfinite(steps).all()
            and not np.any(rx <= 0) and not np.any(rx > ready_ns) and not any(faults)
        )
        verify_info = None
        if valid_meas and self._anchor_ring:
            q_meas = (
                np.asarray(self.actuator["operating_home_stroke_m"], dtype=float)
                + (steps - np.asarray(self.actuator["operating_home_raw_steps"], dtype=float))
                * float(self.actuator["meters_per_step"])
            )
            prev = next(
                (a for a in reversed(self._anchor_ring) if a.anchor_ns < int(np.min(rx)) and a.anchor_ns > self._last_verified_anchor_ns),
                None,
            )
            if prev is not None:
                verify_info = self._verify_interval(prev, ready_ns, rx, q_meas)
                if verify_info is not None:
                    self._last_verified_anchor_ns = prev.anchor_ns
        elif not valid_meas:
            self.stats["joint_rejected"] += 1

        anchor = self.geo.ingest(joint_event, self._origin_ns)
        self._cred = self.verifier.verify_at(ready_ns, cur_d_cv_rms=None)
        if anchor is not None:
            p0, R0 = np.asarray(anchor["p"], dtype=float), np.asarray(anchor["R"], dtype=float)
            v0, nu0 = np.asarray(anchor["v"], dtype=float), np.asarray(anchor["omega"], dtype=float)
            q_hold = np.asarray(self.kin.inverse_kinematics(np.r_[p0, Rotation.from_matrix(R0).as_euler("xyz")]), dtype=float)
            snap = _AnchorSnap(ready_ns, p0, R0, v0, nu0, q_hold, self._cred)
            self._anchor = snap
            if self._joint_seq % self.verify_stride == 0:
                self._anchor_ring.append(snap)
            self._reset_live_from_anchor(snap)
        self._joint_seq += 1
        return verify_info

    def health_snapshot(self) -> dict:
        return dict(
            stats=dict(self.stats),
            ring_sizes=dict(imu_ring=len(self._imu_ring), anchor_ring=len(self._anchor_ring), verifier_buf=len(self.verifier._buf)),
            credibility=self._cred.__dict__,
            last_closed_chain_rms_um=float(self._last_res_rms_um),
            hardware_write_count=0,
        )
