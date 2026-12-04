"""Hardened CCSV-Online-2.1 Closed-Chain Verifier (strictly isolated from v1 and v2).

Targeted acceptance fixes over CCSV-Online-2:
- A03: Per-axis temporal cross-grid quantization guard (spatial offsets across
       distinct sliders can never masquerade as temporal cross-grid motion).
- A04: Explicit provisional warmup prior modes (never labeled verified or plain hold).
- A05: Exact closed-form 2x2 box-constrained QP on [0,1]^2 preserved verbatim.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
import numpy as np

import bootstrap_v2
from ccsv_fusion import ENCODER_QUANT_STD_M, se3_synthesize_pose


@dataclass(frozen=True)
class CcsvConfigV2:
    window_s: float = 2.0
    decay_tau_s: float = 0.6
    min_batches: int = 4
    cv_snr_k: float = 1.5
    rot_prior_sigma_mult: float = 4.0
    f_thresh_trans: float = 3.5
    sep_floor: float = 0.10
    quant_std_m: float = ENCODER_QUANT_STD_M
    trans_min_orth_rms_m: float = 0.20 * ENCODER_QUANT_STD_M
    min_quant_step_activity_m: float = 12.5e-6
    max_gram_cond: float = 1e6
    use_residual_variance: bool = True


@dataclass(frozen=True)
class ChannelCredibilityV2:
    w_cv: float
    w_rot: float
    w_trans: float
    f_cv: float
    f_rot: float
    f_trans_orth: float
    separability: float
    eff_samples: float
    mode: str
    gram_cond: float = 1.0
    substep_blocked: bool = False
    verified_batches: int = 0


def solve_2x2_box_qp(
    a11: float, a12: float, a22: float, rhs1: float, rhs2: float, max_cond: float = 1e6
) -> tuple[float, float, float, bool]:
    """Exact closed-form minimizer of 0.5 w^T A w - rhs^T w over [0, 1]^2 (A05 preserved)."""
    if not all(math.isfinite(x) for x in (a11, a12, a22, rhs1, rhs2)) or a11 <= 1e-24 or a22 <= 1e-24:
        return 0.0, 0.0, float("inf"), False
    det = a11 * a22 - a12 * a12
    tr = a11 + a22
    disc = max(0.0, (a11 - a22) ** 2 + 4.0 * a12 * a12)
    lmin = 0.5 * (tr - math.sqrt(disc))
    lmax = 0.5 * (tr + math.sqrt(disc))
    if det <= 0.0 or lmin <= 1e-24:
        return 0.0, 0.0, float("inf"), False
    cond = lmax / lmin
    if cond > max_cond:
        return 0.0, 0.0, float(cond), False
    cands: list[tuple[float, float]] = [(0.0, 0.0), (1.0, 0.0), (0.0, 1.0), (1.0, 1.0)]
    w1_in = (a22 * rhs1 - a12 * rhs2) / det
    w2_in = (a11 * rhs2 - a12 * rhs1) / det
    if 0.0 <= w1_in <= 1.0 and 0.0 <= w2_in <= 1.0:
        cands.append((w1_in, w2_in))
    for w1_fix in (0.0, 1.0):
        cands.append((w1_fix, float(np.clip((rhs2 - a12 * w1_fix) / a22, 0.0, 1.0))))
    for w2_fix in (0.0, 1.0):
        cands.append((float(np.clip((rhs1 - a12 * w2_fix) / a11, 0.0, 1.0)), w2_fix))
    best_w, best_val = (0.0, 0.0), float("inf")
    for w1, w2 in cands:
        val = 0.5 * (a11 * w1 * w1 + 2.0 * a12 * w1 * w2 + a22 * w2 * w2) - (rhs1 * w1 + rhs2 * w2)
        if val < best_val:
            best_val, best_w = val, (w1, w2)
    return float(best_w[0]), float(best_w[1]), float(cond), True


def _score_postfit_v2(
    g: np.ndarray, g2: np.ndarray, d: np.ndarray, r: np.ndarray, var_q: float, f_thresh: float, use_res_var: bool
) -> tuple[float, float]:
    den = float(np.sum(g * d * d))
    num = float(np.sum(g * d * r))
    if not (math.isfinite(den) and math.isfinite(num)) or den <= 1e-18 or num <= 0.0:
        return 0.0, 0.0
    w_ols = float(np.clip(num / den, 0.0, 1.0))
    if use_res_var:
        res = r - w_ols * d
        sig2 = max(var_q, float(np.sum(g * res * res)) / max(float(np.sum(g)), 1e-18))
    else:
        sig2 = var_q
    var_num = sig2 * float(np.sum(g2 * d * d))
    if not math.isfinite(var_num) or var_num <= 1e-30:
        return 0.0, 0.0
    f_stat = (num * num) / var_num
    if not math.isfinite(f_stat) or f_stat <= f_thresh:
        return 0.0, float(f_stat) if math.isfinite(f_stat) else 0.0
    shrink = max(0.0, 1.0 - f_thresh / f_stat)
    return float(np.clip((num / den) * shrink, 0.0, 1.0)), float(f_stat)


def _per_axis_temporal_activity(axes: np.ndarray, qm: np.ndarray) -> float:
    """Use changes in measured codes on an identified axis across the window."""
    # A residual against the held model can include a fixed calibration or fit
    # offset. Missing observations and anonymous axes cannot establish motion.
    return max((float(np.ptp(qm[axes == ax])) for ax in np.unique(axes) if ax >= 0), default=0.0)


class HardenedClosedChainVerifier:
    """Strictly causal, numerically hardened 6PUS closed-chain verifier (v2.1)."""

    def __init__(self, cfg: CcsvConfigV2 | None = None) -> None:
        self.cfg = cfg or CcsvConfigV2()
        self.window_ns = int(round(self.cfg.window_s * 1e9))
        self.tau_ns = max(1.0, self.cfg.decay_tau_s * 1e9)
        self._buf: deque[tuple[int, int, float, float, float, float, float]] = deque(maxlen=1536)
        self._seen_keys: deque[tuple[int, int]] = deque(maxlen=1536)
        self._seen_set: set[tuple[int, int]] = set()
        self._last_ready_ns: int = -1
        self.rejected = dict(nonfinite=0, out_of_order=0, duplicate=0, future_filtered=0)

    def observe(
        self,
        ready_ns: int,
        q_meas: float,
        q_hold: float,
        q_cv: float,
        q_gyro: float,
        q_iner: float,
        axis: int = -1,
    ) -> bool:
        vals = (q_meas, q_hold, q_cv, q_gyro, q_iner)
        if (
            isinstance(ready_ns, bool)
            or not isinstance(ready_ns, (int, float, np.integer, np.floating))
            or not math.isfinite(float(ready_ns))
            or float(ready_ns) < 0.0
            or not all(not isinstance(v, bool) and isinstance(v, (int, float, np.integer, np.floating)) and math.isfinite(float(v)) for v in vals)
        ):
            self.rejected["nonfinite"] += 1
            return False
        r_ns = int(ready_ns)
        if r_ns < self._last_ready_ns:
            self.rejected["out_of_order"] += 1
            return False
        ax_stored = int(axis) if (not isinstance(axis, bool) and int(axis) >= 0) else -1
        dedup_key = (r_ns, ax_stored if ax_stored >= 0 else len(self._buf))
        if ax_stored >= 0 and dedup_key in self._seen_set:
            self.rejected["duplicate"] += 1
            return False
        if len(self._seen_keys) == self._seen_keys.maxlen:
            self._seen_set.discard(self._seen_keys[0])
        self._seen_keys.append(dedup_key)
        self._seen_set.add(dedup_key)
        self._last_ready_ns = r_ns
        self._buf.append((r_ns, ax_stored, float(q_meas), float(q_hold), float(q_cv), float(q_gyro), float(q_iner)))
        return True

    def _prune(self, now_ns: int) -> None:
        cutoff = now_ns - self.window_ns
        while self._buf and self._buf[0][0] < cutoff:
            old = self._buf.popleft()
            if old[1] >= 0:
                self._seen_set.discard((old[0], old[1]))

    def verify_at(self, now_ns: int, cur_d_cv_rms: float | None = None) -> ChannelCredibilityV2:
        self._prune(now_ns)
        var_q = self.cfg.quant_std_m ** 2
        if cur_d_cv_rms is not None and math.isfinite(cur_d_cv_rms):
            s2 = float(cur_d_cv_rms) ** 2
            w_cv_inst = s2 / (s2 + (self.cfg.cv_snr_k ** 2) * var_q)
        else:
            w_cv_inst = 1.0
        causal_rows = [r for r in self._buf if r[0] < now_ns]
        self.rejected["future_filtered"] += len(self._buf) - len(causal_rows)
        n_batches = len({r[0] for r in causal_rows}) if causal_rows else 0
        if n_batches < self.cfg.min_batches or not causal_rows:
            return ChannelCredibilityV2(
                w_cv_inst, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0,
                "warmup_gyro_prior", verified_batches=n_batches,
            )

        arr = np.asarray(causal_rows, dtype=float)
        age_ns = float(now_ns) - arr[:, 0]
        g = np.exp(-age_ns / self.tau_ns)
        g2 = g * g
        g_sum = float(np.sum(g))
        eff_n = (g_sum * g_sum) / max(float(np.sum(g2)), 1e-18)
        axes = arr[:, 1].astype(np.int64)
        qm, qh, qcv, qgy, qin = arr[:, 2], arr[:, 3], arr[:, 4], arr[:, 5], arr[:, 6]
        use_rv = self.cfg.use_residual_variance

        r_hold, d_cv = qm - qh, qcv - qh
        w_cv_hist, f_cv = _score_postfit_v2(g, g2, d_cv, r_hold, var_q, 2.0, use_rv)
        w_cv = float(np.clip(w_cv_inst if cur_d_cv_rms is not None else w_cv_hist, 0.0, 1.0))
        q_base = qh + w_cv * d_cv
        r_base = qm - q_base
        d_rot, d_tr = qgy - qcv, qin - qgy
        g_rr = float(np.sum(g * d_rot * d_rot))
        g_tt = float(np.sum(g * d_tr * d_tr))
        g_rt = float(np.sum(g * d_rot * d_tr))
        sep = float(np.clip(1.0 - (g_rt * g_rt) / max(g_rr * g_tt, 1e-30), 0.0, 1.0)) if (g_rr > 1e-18 and g_tt > 1e-18) else 1.0
        b_r = float(np.sum(g * d_rot * r_base))
        prior_r = (self.cfg.rot_prior_sigma_mult ** 2) * var_q * max(1.0, eff_n / 6.0)
        w_rot = float(np.clip((b_r + prior_r) / (g_rr + prior_r), 0.0, 1.0))
        _, f_rot = _score_postfit_v2(g, g2, d_rot, r_base, var_q, 2.0, use_rv)
        r_post = r_base - w_rot * d_rot
        w_tr, f_tr, gram_cond, substep_blocked = 0.0, 0.0, 1.0, False
        d_tr_orth = d_tr - (g_rt / g_rr) * d_rot if g_rr > 1e-18 else d_tr
        g_tt_orth = float(np.sum(g * d_tr_orth * d_tr_orth))
        d_tr_orth_rms = math.sqrt(max(0.0, g_tt_orth) / max(g_sum, 1e-18))
        step_activity = _per_axis_temporal_activity(axes, qm)
        if d_tr_orth_rms < self.cfg.trans_min_orth_rms_m or step_activity < self.cfg.min_quant_step_activity_m:
            substep_blocked = True
        elif sep >= self.cfg.sep_floor:
            w_tr, f_tr = _score_postfit_v2(g, g2, d_tr_orth, r_post, var_q, self.cfg.f_thresh_trans, use_rv)
            if w_tr > 0.0:
                lam_t = g_tt_orth * self.cfg.f_thresh_trans / max(f_tr - self.cfg.f_thresh_trans, 1e-6)
                b_t = float(np.sum(g * d_tr * r_base))
                wr_q, wt_q, gram_cond, ok = solve_2x2_box_qp(
                    g_rr + prior_r, g_rt, g_tt + lam_t, b_r + prior_r, b_t, max_cond=self.cfg.max_gram_cond
                )
                rss_before = float(np.sum(g * r_post * r_post))
                rss_after = float(np.sum(g * (r_base - wr_q * d_rot - wt_q * d_tr) ** 2))
                if ok and rss_after < rss_before:
                    w_rot, w_tr = wr_q, wt_q
                else:
                    w_tr = 0.0
        if w_rot < 0.2 and w_tr >= 0.1:
            mode = "accel_only_verified"
        elif w_rot < 0.2:
            mode = "fault_gyro_rejected"
        elif w_tr >= 0.1:
            mode = "dual_inertial_verified"
        elif w_cv >= 0.1:
            mode = "dual_gyro_verified"
        else:
            mode = "encoder_hold_gyro_ready"
        return ChannelCredibilityV2(
            w_cv, w_rot, w_tr, f_cv, f_rot, f_tr, sep, float(eff_n), mode, gram_cond, substep_blocked, n_batches
        )
