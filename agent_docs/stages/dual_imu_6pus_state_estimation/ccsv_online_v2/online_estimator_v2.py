"""Hardened 200 Hz Asynchronous Event-Driven CCSV-Online-2 Estimator.

Fixes all theoretical audit & runtime resilience gaps over CCSV-Online-1:
- Strict anchor-causal fixed-6-axis CV gating (zero dependence on future axis subset).
- HardenedClosedChainVerifier (sub-step anti-overfitting, exact 2x2 box QP, NaN/OOO guard).
- Explicit single-IMU, dual-IMU, partial-6-axis, and encoder-stale degraded fallback & recovery.
- Timestamp-grouped IK caching in _verify_interval (~3x faster 50 Hz verification).
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
import time
import numpy as np
from scipy.spatial.transform import Rotation

import bootstrap_v2
from ccsv_fusion import se3_synthesize_pose
from ccsv_verifier_v2 import CcsvConfigV2, ChannelCredibilityV2, HardenedClosedChainVerifier
from estimation import GeometryStream
from initialization import endpoint_from_mechanical
from model import State, mechanical, nominal_step, pose
from reuse_c import extrinsics


def _rot_upd(R: np.ndarray, wb: np.ndarray, wp: np.ndarray, dt: float) -> np.ndarray:
    return Rotation.from_rotvec(-wb * dt).as_matrix() @ R @ Rotation.from_rotvec(wp * dt).as_matrix()


@dataclass
class _AnchorSnapV2:
    anchor_ns: int
    p0: np.ndarray
    R0: np.ndarray
    v0: np.ndarray
    nu0: np.ndarray
    q_hold: np.ndarray
    d_cv_rms_nom: float
    cred_at_anchor: ChannelCredibilityV2


class CcsvOnlineEstimatorV2:
    """Strictly causal, fault-resilient 200 Hz IMU + 50 Hz closed-chain estimator (v2)."""

    def __init__(
        self,
        calibration: dict,
        geometry_cfg: dict,
        cfg: CcsvConfigV2 | None = None,
        history_s: float = 0.10,
        imu_max_age_ms: float = 25.0,
        max_verify_gap_ms: float = 120.0,
        max_encoder_hold_ms: float = 150.0,
        nominal_horizon_s: float = 0.0165,
        emit_min_dt_ms: float = 2.5,
        verify_stride: int = 1,
    ) -> None:
        self.calib = calibration
        self.cal = extrinsics(calibration)
        self.geo = GeometryStream(geometry_cfg, window=history_s)
        self.kin = self.geo.baseline.kin
        self.actuator = geometry_cfg["actuator"]
        self.cfg = cfg or CcsvConfigV2()
        self.verifier = HardenedClosedChainVerifier(self.cfg)
        self.imu_max_age_ns = int(round(imu_max_age_ms * 1e6))
        self.max_verify_gap_ns = int(round(max_verify_gap_ms * 1e6))
        self.max_encoder_hold_ns = int(round(max_encoder_hold_ms * 1e6))
        self.nominal_horizon_s = float(nominal_horizon_s)
        self.emit_min_dt_ns = int(round(emit_min_dt_ms * 1e6))
        self.verify_stride = max(1, int(verify_stride))

        self._imu_latest: dict[str, tuple[int, np.ndarray, np.ndarray] | None] = {"B": None, "P": None}
        self._imu_ring: deque[tuple[int, dict, int, int]] = deque(maxlen=512)
        self._anchor_ring: deque[_AnchorSnapV2] = deque(maxlen=48)
        self._origin_ns: int | None = None
        self._anchor: _AnchorSnapV2 | None = None
        self._live_cur_ns, self._last_emit_ns = 0, 0
        self._last_joint_ns, self._last_verified_anchor_ns = -1, -1
        self._live_rot_d: np.ndarray | None = None
        self._live_state: State | None = None
        self._live_raw: dict | None = None
        self._cred = ChannelCredibilityV2(0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, "warmup_hold")
        self._last_res_um, self._last_res_rms_um = np.zeros(6), 0.0
        self._joint_seq, self.output_seq = 0, 0
        self.stats = dict(
            imu_b_in=0, imu_p_in=0, joint_in=0, imu_nonfinite=0, imu_ooo_or_dup=0,
            joint_ooo_or_dup=0, joint_nonfinite=0, partial_axis_faults=0, ik_fallbacks=0,
            verified_batches=0, verified_axes=0, imu_degraded_ticks=0, encoder_stale_ticks=0,
            outputs_emitted=0, hardware_write_count=0,
        )

    def _safe_ik(self, p: np.ndarray, R: np.ndarray, fallback: np.ndarray) -> np.ndarray:
        try:
            q = np.asarray(self.kin.inverse_kinematics(np.r_[p, Rotation.from_matrix(R).as_euler("xyz")]), dtype=float)
            if q.shape == (6,) and np.isfinite(q).all():
                return q
        except Exception:
            pass
        self.stats["ik_fallbacks"] += 1
        return fallback.copy()

    def _sensor_health(self, now_ns: int) -> tuple[dict | None, float, str, bool, bool]:
        b, p = self._imu_latest["B"], self._imu_latest["P"]
        b_ok = b is not None and 0 <= now_ns - b[0] <= self.imu_max_age_ns
        p_ok = p is not None and 0 <= now_ns - p[0] <= self.imu_max_age_ns
        if b_ok and p_ok:
            age_ms = max(now_ns - b[0], now_ns - p[0]) * 1e-6
            return dict(gB=b[1], aB=b[2], gP=p[1], aP=p[2]), age_ms, "dual_imu_ok", True, True
        if b_ok and not p_ok:
            return None, (now_ns - b[0]) * 1e-6, "base_imu_only", True, False
        if p_ok and not b_ok:
            return None, (now_ns - p[0]) * 1e-6, "platform_imu_only", False, True
        return None, float("inf"), "no_imu", False, False

    def _reset_live_from_anchor(self, snap: _AnchorSnapV2) -> None:
        raw, _, _, _, _ = self._sensor_health(snap.anchor_ns)
        self._live_cur_ns = snap.anchor_ns
        self._live_rot_d = snap.R0.copy()
        self._live_raw = raw
        self._live_state = endpoint_from_mechanical(snap.p0, snap.R0, snap.v0, raw, self.calib) if raw is not None else None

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

    def _emit_state(self, now_ns: int, imu_age_ms: float, sensor_health: str) -> dict:
        t0 = time.perf_counter_ns()
        an = self._anchor
        el_ns = max(0, now_ns - an.anchor_ns)
        el = el_ns * 1e-9
        enc_stale = el_ns > self.max_encoder_hold_ns
        imu_bad = sensor_health != "dual_imu_ok" or self._live_raw is None or self._live_state is None or self._live_rot_d is None

        if enc_stale:
            self.stats["encoder_stale_ticks"] += 1
            c = self._cred
            cred = ChannelCredibilityV2(0.0, 0.0, 0.0, c.f_cv, c.f_rot, c.f_trans_orth, c.separability, c.eff_samples, "degraded_encoder_stale", c.gram_cond, c.substep_blocked, c.verified_batches)
            p_ver, R_ver, v_ver, nu_ver = an.p0.copy(), an.R0.copy(), np.zeros(3), np.zeros(3)
            q_ver = an.q_hold.copy()
        else:
            p_cv = an.p0 + el * an.v0
            R_cv = Rotation.from_rotvec(el * an.nu0).as_matrix() @ an.R0
            q_cv = self._safe_ik(p_cv, R_cv, an.q_hold)
            d_cv_rms = float(np.sqrt(np.mean((q_cv - an.q_hold) ** 2)))
            var_q = self.cfg.quant_std_m ** 2
            w_cv = (d_cv_rms * d_cv_rms) / (d_cv_rms * d_cv_rms + (self.cfg.cv_snr_k ** 2) * var_q)
            c = self._cred
            if imu_bad:
                self.stats["imu_degraded_ticks"] += 1
                mode = "degraded_encoder_cv" if w_cv >= 0.1 else "degraded_encoder_hold"
                cred = ChannelCredibilityV2(w_cv, 0.0, 0.0, c.f_cv, 0.0, 0.0, c.separability, c.eff_samples, mode, c.gram_cond, c.substep_blocked, c.verified_batches)
                p_acc, R_gyro, v_acc, nu_gyro = p_cv, R_cv, an.v0, an.nu0
            else:
                mode = c.mode
                if c.verified_batches >= self.cfg.min_batches and w_cv < 0.1 and c.w_trans < 0.1 and c.w_rot >= 0.2:
                    mode = "encoder_hold_gyro_ready"
                elif c.verified_batches < self.cfg.min_batches:
                    mode = "warmup_gyro_prior" if w_cv >= 0.1 else "warmup_hold"
                cred = ChannelCredibilityV2(w_cv, c.w_rot, c.w_trans, c.f_cv, c.f_rot, c.f_trans_orth, c.separability, c.eff_samples, mode, c.gram_cond, c.substep_blocked, c.verified_batches)
                p_acc, _ = pose(self._live_state, self.cal)
                _, _, v_acc, nu_gyro, _ = mechanical(self._live_state, self.cal, self._live_raw)
                R_gyro = self._live_rot_d
            p_ver, R_ver = se3_synthesize_pose(an.p0, an.R0, p_cv, R_cv, R_gyro, p_acc, cred)
            q_ver = self._safe_ik(p_ver, R_ver, q_cv)
            nu_ver = cred.w_rot * nu_gyro + (1.0 - cred.w_rot) * cred.w_cv * an.nu0
            v_ver = cred.w_cv * an.v0 + cred.w_trans * (v_acc - an.v0)
        rpy_ver = Rotation.from_matrix(R_ver).as_euler("xyz")
        self.output_seq += 1
        self.stats["outputs_emitted"] += 1
        return dict(
            sequence=self.output_seq, stamp_ns=int(now_ns), anchor_ns=int(an.anchor_ns),
            p_BP_m=p_ver.tolist(), dp_short_m=(p_ver - an.p0).tolist(),
            quat_BP_xyzw=Rotation.from_matrix(R_ver).as_quat().tolist(), rpy_BP_rad=rpy_ver.tolist(),
            v_BP_m_s=v_ver.tolist(), nu_BP_rad_s=nu_ver.tolist(), q_pred_m=q_ver.tolist(),
            w_cv=cred.w_cv, w_rot=cred.w_rot, w_trans=cred.w_trans,
            f_cv=cred.f_cv, f_rot=cred.f_rot, f_trans_orth=cred.f_trans_orth,
            separability=cred.separability, gram_cond=cred.gram_cond, substep_blocked=cred.substep_blocked,
            verified_batches=cred.verified_batches, mode=cred.mode, sensor_health=sensor_health,
            last_closed_chain_res_um=self._last_res_um.tolist(), last_closed_chain_rms_um=float(self._last_res_rms_um),
            imu_age_ms=float(imu_age_ms) if math.isfinite(imu_age_ms) else -1.0,
            encoder_age_ms=float(el * 1e3), imu_stale=bool(imu_bad), encoder_stale=bool(enc_stale),
            compute_ns=int(time.perf_counter_ns() - t0), hardware_write_count=0,
        )

    def on_imu(self, side: str, stamp_ns: int, gyro, accel) -> dict | None:
        g = np.asarray(gyro, dtype=float)
        a = np.asarray(accel, dtype=float)
        if side not in ("B", "P") or stamp_ns < 0 or g.shape != (3,) or a.shape != (3,) or not (np.isfinite(g).all() and np.isfinite(a).all()):
            self.stats["imu_nonfinite"] += 1
            return None
        prev = self._imu_latest[side]
        if prev is not None and stamp_ns <= prev[0]:
            self.stats["imu_ooo_or_dup"] += 1
            return None
        self._imu_latest[side] = (int(stamp_ns), g, a)
        self.stats["imu_b_in" if side == "B" else "imu_p_in"] += 1
        raw, imu_age_ms, s_health, b_ok, _ = self._sensor_health(stamp_ns)
        if raw is not None:
            b_ns, p_ns = self._imu_latest["B"][0], self._imu_latest["P"][0]
            if self._imu_ring and self._imu_ring[-1][0] == stamp_ns:
                self._imu_ring[-1] = (int(stamp_ns), raw, b_ns, p_ns)
            elif not self._imu_ring or stamp_ns > self._imu_ring[-1][0]:
                self._imu_ring.append((int(stamp_ns), raw, b_ns, p_ns))
        if self._anchor is None:
            return None
        self._step_live(stamp_ns, raw)
        trigger = (side == "B") or (not b_ok)
        if trigger and stamp_ns - self._last_emit_ns >= self.emit_min_dt_ns:
            self._last_emit_ns = int(stamp_ns)
            return self._emit_state(stamp_ns, imu_age_ms, s_health)
        return None

    def on_watchdog_tick(self, now_ns: int) -> dict | None:
        """Emit degraded encoder-constrained state if both IMUs disconnect."""
        if self._anchor is None or now_ns - self._last_emit_ns < self.imu_max_age_ns:
            return None
        _, imu_age_ms, s_health, _, _ = self._sensor_health(now_ns)
        if s_health == "dual_imu_ok":
            return None
        self._last_emit_ns = int(now_ns)
        return self._emit_state(now_ns, imu_age_ms, s_health)

    def _imu_at_from_ring(self, ring: list, idx: int, t_ns: int) -> dict | None:
        if idx < 0 or idx >= len(ring):
            return None
        _, raw, b_ns, p_ns = ring[idx]
        if not (0 <= t_ns - b_ns <= self.imu_max_age_ns and 0 <= t_ns - p_ns <= self.imu_max_age_ns):
            return None
        return raw

    def _verify_interval(self, prev: _AnchorSnapV2, ready_ns: int, rx_ns: np.ndarray, q_meas: np.ndarray) -> dict | None:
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
        # Group target axes by unique timestamp (real hardware sends 2 bursts -> 3x fewer IK calls!)
        by_ts: dict[int, list[int]] = {}
        for ax in range(6):
            ts = int(rx_ns[ax])
            if t0 < ts <= min(ready_ns, t0 + self.max_verify_gap_ns):
                by_ts.setdefault(ts, []).append(ax)
        if not by_ts:
            return None
        var_q = self.cfg.quant_std_m ** 2
        s2 = prev.d_cv_rms_nom ** 2
        w_cv_anchor = s2 / (s2 + (self.cfg.cv_snr_k ** 2) * var_q)
        c0 = prev.cred_at_anchor
        cred_used = ChannelCredibilityV2(w_cv_anchor, c0.w_rot, c0.w_trans, c0.f_cv, c0.f_rot, c0.f_trans_orth, c0.separability, c0.eff_samples, c0.mode)
        res_um, scored = np.zeros(6), []
        for ts in sorted(by_ts):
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
            qcv_all = self._safe_ik(pcv, rcv, prev.q_hold)
            qgy_all = self._safe_ik(pcv, rot_d, qcv_all)
            qin_all = self._safe_ik(pacc, rot_d, qgy_all)
            pv, rv = se3_synthesize_pose(prev.p0, prev.R0, pcv, rcv, rot_d, pacc, cred_used)
            qver_all = self._safe_ik(pv, rv, qgy_all)
            for ax in by_ts[ts]:
                qm, qh, qcv, qgy, qin, qver = float(q_meas[ax]), float(prev.q_hold[ax]), float(qcv_all[ax]), float(qgy_all[ax]), float(qin_all[ax]), float(qver_all[ax])
                res_um[ax] = (qm - qver) * 1e6
                self.verifier.observe(ready_ns, qm, qh, qcv, qgy, qin, axis=ax)
                scored.append(dict(anchor_ns=t0, target_rx_ns=ts, ready_ns=ready_ns, axis=ax, actual=qm, q_hold=qh, q_cv=qcv, q_gyro=qgy, q_iner=qin, q_ccsv=qver))
        self._last_res_um = res_um
        self._last_res_rms_um = float(np.sqrt(np.mean(res_um ** 2)))
        self.stats["verified_batches"] += 1
        self.stats["verified_axes"] += len(scored)
        return dict(anchor_ns=t0, ready_ns=ready_ns, res_rms_um=self._last_res_rms_um, scored=scored)

    def on_joint_feedback(self, joint_event: dict) -> dict | None:
        self.stats["joint_in"] += 1
        ready_ns = int(joint_event.get("monotonic_ns", -1))
        if ready_ns < 0 or ready_ns <= self._last_joint_ns:
            self.stats["joint_ooo_or_dup"] += 1
            return None
        self._last_joint_ns = ready_ns
        if self._origin_ns is None:
            self._origin_ns = ready_ns
        raw = joint_event.get("raw") or {}
        steps = np.asarray(raw.get("raw_steps", []), dtype=float)
        rx = np.asarray(raw.get("per_axis_rx_done_monotonic_ns", []), dtype="int64")
        faults = raw.get("fault_codes", [0] * 6)
        if len(rx) != 6 or len(steps) != 6 or not np.isfinite(steps).all() or np.any(rx <= 0) or np.any(rx > ready_ns):
            self.stats["joint_nonfinite"] += 1
            return None
        if len(faults) != 6 or any(int(f) != 0 for f in faults):
            self.stats["partial_axis_faults"] += 1
            return None

        verify_info = None
        if self._anchor_ring:
            q_meas = (
                np.asarray(self.actuator["operating_home_stroke_m"], dtype=float)
                + (steps - np.asarray(self.actuator["operating_home_raw_steps"], dtype=float)) * float(self.actuator["meters_per_step"])
            )
            prev = next((a for a in reversed(self._anchor_ring) if a.anchor_ns < int(np.min(rx)) and a.anchor_ns > self._last_verified_anchor_ns), None)
            if prev is not None:
                verify_info = self._verify_interval(prev, ready_ns, rx, q_meas)
                if verify_info is not None:
                    self._last_verified_anchor_ns = prev.anchor_ns

        anchor = self.geo.ingest(joint_event, self._origin_ns)
        if anchor is not None:
            p0, R0 = np.asarray(anchor["p"], dtype=float), np.asarray(anchor["R"], dtype=float)
            v0, nu0 = np.asarray(anchor["v"], dtype=float), np.asarray(anchor["omega"], dtype=float)
            if all(np.isfinite(x).all() for x in (p0, R0, v0, nu0)):
                q_hold = self._safe_ik(p0, R0, np.full(6, 0.05))
                p_nom = p0 + self.nominal_horizon_s * v0
                R_nom = Rotation.from_rotvec(self.nominal_horizon_s * nu0).as_matrix() @ R0
                q_nom = self._safe_ik(p_nom, R_nom, q_hold)
                d_cv_rms_nom = float(np.sqrt(np.mean((q_nom - q_hold) ** 2)))
                self._cred = self.verifier.verify_at(ready_ns, cur_d_cv_rms=d_cv_rms_nom)
                snap = _AnchorSnapV2(ready_ns, p0, R0, v0, nu0, q_hold, d_cv_rms_nom, self._cred)
                self._anchor = snap
                if self._joint_seq % self.verify_stride == 0:
                    self._anchor_ring.append(snap)
                self._reset_live_from_anchor(snap)
        self._joint_seq += 1
        return verify_info

    def health_snapshot(self) -> dict:
        return dict(
            stats=dict(self.stats),
            verifier_rejected=dict(self.verifier.rejected),
            ring_sizes=dict(imu_ring=len(self._imu_ring), anchor_ring=len(self._anchor_ring), verifier_buf=len(self.verifier._buf)),
            credibility=self._cred.__dict__,
            last_closed_chain_rms_um=float(self._last_res_rms_um),
            hardware_write_count=0,
        )
