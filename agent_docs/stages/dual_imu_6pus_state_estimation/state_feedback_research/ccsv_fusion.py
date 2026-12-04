"""Closed-Chain Subspace-Verified Dual-IMU Fusion (CCSV-DIF) in SE(3).

Pure offline/online-capable algorithm (zero ROS, zero serial imports).
Verifies angular (dual-gyro) and translational (dual-accel) relative motion
corrections separately against causal 6PUS closed-chain encoder residuals,
accounting for encoder quantization floor and J_rot / J_trans subspace overlap.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
import numpy as np
from scipy.spatial.transform import Rotation

STEP_M = 2.5e-5
ENCODER_QUANT_STD_M = STEP_M / math.sqrt(12.0)  # ~7.217 um per axis


@dataclass(frozen=True)
class CcsvConfig:
    window_s: float = 2.0
    decay_tau_s: float = 0.6
    min_batches: int = 4
    cv_snr_k: float = 1.5
    rot_prior_sigma_mult: float = 4.0
    f_thresh_trans: float = 3.5
    sep_floor: float = 0.10
    quant_std_m: float = ENCODER_QUANT_STD_M
    use_residual_variance: bool = True


@dataclass(frozen=True)
class ChannelCredibility:
    w_cv: float
    w_rot: float
    w_trans: float
    f_cv: float
    f_rot: float
    f_trans_orth: float
    separability: float
    eff_samples: float
    mode: str


def _so3_log(R: np.ndarray) -> np.ndarray:
    return Rotation.from_matrix(R).as_rotvec()


def _so3_exp(v: np.ndarray) -> np.ndarray:
    return Rotation.from_rotvec(v).as_matrix()


def se3_synthesize_pose(
    p0: np.ndarray,
    R0: np.ndarray,
    p_cv: np.ndarray,
    R_cv: np.ndarray,
    R_gyro: np.ndarray,
    p_acc: np.ndarray,
    cred: ChannelCredibility,
) -> tuple[np.ndarray, np.ndarray]:
    """Synthesize verified relative SE(3) pose (p_BP, R_BP) from channel weights."""
    # 1. Encoder-constrained kinematic base (interpolating hold <-> CV)
    p_base = p0 + cred.w_cv * (p_cv - p0)
    R_base = _so3_exp(cred.w_cv * _so3_log(R_cv @ R0.T)) @ R0

    # 2. Verified dual-gyro angular innovation over CV on SO(3) geodesic
    dtheta_rot = _so3_log(R_gyro @ R_cv.T)
    R_ver = _so3_exp(cred.w_rot * dtheta_rot) @ R_base

    # 3. Verified dual-accel translational correction in R^3
    p_ver = p_base + cred.w_trans * (p_acc - p_cv)
    return p_ver, R_ver


def _eb_shrink(num: float, den: float, sigma_eff_sq: float, f_thresh: float) -> tuple[float, float]:
    """Empirical-Bayes positive-part shrinkage driven by causal closed-chain F-statistic."""
    if den <= 1e-18 or num <= 0.0:
        return 0.0, 0.0
    delta_rss = (num * num) / den
    f_stat = delta_rss / max(sigma_eff_sq, 1e-18)
    if f_stat <= f_thresh:
        return 0.0, float(f_stat)
    shrink = max(0.0, 1.0 - f_thresh / f_stat)
    w = float(np.clip((num / den) * shrink, 0.0, 1.0))
    return w, float(f_stat)


def _eb_shrink_postfit(
    g: np.ndarray, g2: np.ndarray, d: np.ndarray, r: np.ndarray, var_q: float, f_thresh: float
) -> tuple[float, float]:
    """Exact post-fit weighted F-statistic with Positive-Part Empirical-Bayes shrinkage."""
    den = float(np.sum(g * d * d))
    num = float(np.sum(g * d * r))
    if den <= 1e-18 or num <= 0.0:
        return 0.0, 0.0
    w_ols = float(np.clip(num / den, 0.0, 1.0))
    res = r - w_ols * d
    g_sum = float(np.sum(g))
    sig2 = max(var_q, float(np.sum(g * res * res)) / max(g_sum, 1e-18))
    var_num = sig2 * float(np.sum(g2 * d * d))
    if var_num <= 1e-30:
        return 0.0, 0.0
    f_stat = (num * num) / var_num
    if f_stat <= f_thresh:
        return 0.0, float(f_stat)
    shrink = max(0.0, 1.0 - f_thresh / f_stat)
    return float(np.clip((num / den) * shrink, 0.0, 1.0)), float(f_stat)


class ClosedChainSubspaceVerifier:
    """Strictly causal 6PUS closed-chain verifier for (w_cv, w_rot, w_trans)."""

    def __init__(self, cfg: CcsvConfig | None = None) -> None:
        self.cfg = cfg or CcsvConfig()
        self.window_ns = int(round(self.cfg.window_s * 1e9))
        self.tau_ns = max(1.0, self.cfg.decay_tau_s * 1e9)
        self._buf: deque[tuple[int, float, float, float, float, float]] = deque()
        self._ready_batches: deque[int] = deque()

    def observe(
        self,
        ready_ns: int,
        q_meas: float,
        q_hold: float,
        q_cv: float,
        q_gyro: float,
        q_iner: float,
    ) -> None:
        self._buf.append((int(ready_ns), float(q_meas), float(q_hold), float(q_cv), float(q_gyro), float(q_iner)))
        if not self._ready_batches or self._ready_batches[-1] != ready_ns:
            self._ready_batches.append(int(ready_ns))

    def _prune(self, now_ns: int) -> None:
        cutoff = now_ns - self.window_ns
        while self._buf and self._buf[0][0] < cutoff:
            self._buf.popleft()
        while self._ready_batches and self._ready_batches[0] < cutoff:
            self._ready_batches.popleft()

    def verify_at(self, now_ns: int, cur_d_cv_rms: float | None = None) -> ChannelCredibility:
        self._prune(now_ns)
        var_q = self.cfg.quant_std_m ** 2
        if cur_d_cv_rms is not None:
            s2 = float(cur_d_cv_rms) ** 2
            w_cv_inst = s2 / (s2 + (self.cfg.cv_snr_k ** 2) * var_q)
        else:
            w_cv_inst = 1.0
        if len(self._ready_batches) < self.cfg.min_batches or not self._buf:
            mode = "dual_gyro_verified" if w_cv_inst >= 0.1 else "encoder_hold"
            return ChannelCredibility(w_cv_inst, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, mode)
        arr = np.asarray(self._buf, dtype=float)
        age_ns = np.maximum(0.0, float(now_ns) - arr[:, 0])
        g = np.exp(-age_ns / self.tau_ns)
        g2 = g * g
        g_sum = float(np.sum(g))
        eff_n = (g_sum * g_sum) / max(float(np.sum(g2)), 1e-18)

        qm, qh, qcv, qgy, qin = arr[:, 1], arr[:, 2], arr[:, 3], arr[:, 4], arr[:, 5]
        # Stage 1: Instantaneous causal quantization-SNR gate + closed-chain consistency for CV
        r_hold, d_cv = qm - qh, qcv - qh
        w_cv_hist, f_cv = _eb_shrink_postfit(g, g2, d_cv, r_hold, var_q, 2.0)
        w_cv = float(np.clip(w_cv_inst if cur_d_cv_rms is not None else w_cv_hist, 0.0, 1.0))
        # Stage 2: Angular (dual-gyro) Bayesian posterior (prior=1.0; refuted if closed-chain rejects gyro)
        q_base = qh + w_cv * d_cv
        r_base = qm - q_base
        d_rot = qgy - qcv
        d_tr = qin - qgy
        g_rr = float(np.sum(g * d_rot * d_rot))
        g_tt = float(np.sum(g * d_tr * d_tr))
        g_rt = float(np.sum(g * d_rot * d_tr))
        sep = float(np.clip(1.0 - (g_rt * g_rt) / max(g_rr * g_tt, 1e-30), 0.0, 1.0)) if (g_rr > 1e-18 and g_tt > 1e-18) else 1.0
        b_r = float(np.sum(g * d_rot * r_base))
        prior_r = (self.cfg.rot_prior_sigma_mult ** 2) * var_q * max(1.0, eff_n / 6.0)
        w_rot = float(np.clip((b_r + prior_r) / (g_rr + prior_r), 0.0, 1.0))
        _, f_rot = _eb_shrink_postfit(g, g2, d_rot, r_base, var_q, 2.0)
        # Stage 3: Orthogonalized Translational (dual-accel) Schur-complement admission (prior=0.0)
        r_post = r_base - w_rot * d_rot
        if sep < self.cfg.sep_floor:
            w_tr, f_tr = 0.0, 0.0
        else:
            d_tr_orth = d_tr - (g_rt / g_rr) * d_rot if g_rr > 1e-18 else d_tr
            w_tr, f_tr = _eb_shrink_postfit(g, g2, d_tr_orth, r_post, var_q, self.cfg.f_thresh_trans)
            if w_tr > 0.0:
                g_tt_orth = float(np.sum(g * d_tr_orth * d_tr_orth))
                lam_t = g_tt_orth * self.cfg.f_thresh_trans / max(f_tr - self.cfg.f_thresh_trans, 1e-6)
                b_t = float(np.sum(g * d_tr * r_base))
                det = (g_rr + prior_r) * (g_tt + lam_t) - g_rt * g_rt
                if det > 1e-24:
                    wr_j = ((g_tt + lam_t) * (b_r + prior_r) - g_rt * b_t) / det
                    wt_j = ((g_rr + prior_r) * b_t - g_rt * (b_r + prior_r)) / det
                    wr_c, wt_c = float(np.clip(wr_j, 0.0, 1.0)), float(np.clip(wt_j, 0.0, 1.0))
                    if float(np.sum(g * (r_base - wr_c * d_rot - wt_c * d_tr) ** 2)) < float(np.sum(g * r_post * r_post)):
                        w_rot, w_tr = wr_c, wt_c
                    else:
                        w_tr = 0.0
                elif float(np.sum(g * (r_post - w_tr * d_tr) ** 2)) >= float(np.sum(g * r_post * r_post)):
                    w_tr = 0.0
        mode = (
            "dual_inertial_verified" if (w_rot >= 0.1 and w_tr >= 0.1) else
            "dual_gyro_verified" if (w_rot >= 0.1 and w_cv >= 0.1) else
            "accel_only_verified" if w_tr >= 0.1 else
            "encoder_cv" if w_cv >= 0.1 else "encoder_hold"
        )
        return ChannelCredibility(w_cv, w_rot, w_tr, f_cv, f_rot, f_tr, sep, float(eff_n), mode)
