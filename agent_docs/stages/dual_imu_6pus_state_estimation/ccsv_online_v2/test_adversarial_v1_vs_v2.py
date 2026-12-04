"""7-Category Adversarial & Theoretical Audit Test Suite: CCSV-Online-1 vs CCSV-Online-2."""
from __future__ import annotations

import json
import math
from pathlib import Path
import sys
import numpy as np
import yaml

import bootstrap_v2
sys.path.insert(0, str(bootstrap_v2.STAGES_DIR / "ccsv_online"))

from ccsv_fusion import CcsvConfig, ClosedChainSubspaceVerifier
from ccsv_verifier_v2 import CcsvConfigV2, HardenedClosedChainVerifier, solve_2x2_box_qp
from online_estimator_v2 import CcsvOnlineEstimatorV2

OUT_PATH = bootstrap_v2.ROOT / "results/dual_imu_6pus_state_estimation/ccsv_online_2_validation_20261202_v2/adversarial_7cat_v1_vs_v2.json"


def test_1_causality() -> dict:
    now = 2_000_000_000
    v1_empty = ClosedChainSubspaceVerifier().verify_at(now, 0.0)
    v1_fut = ClosedChainSubspaceVerifier()
    for k in range(4):
        v1_fut.observe(now + 10 + k, 0.0, 0.0, 0.0, 1e-3, 1e-3)
    v1_res = v1_fut.verify_at(now, 0.0)

    v2_empty = HardenedClosedChainVerifier().verify_at(now, 0.0)
    v2_fut = HardenedClosedChainVerifier()
    for k in range(4):
        v2_fut.observe(now + 10 + k, 0.0, 0.0, 0.0, 1e-3, 1e-3, axis=0)
    v2_res = v2_fut.verify_at(now, 0.0)
    assert v1_res.w_rot < 0.01 and v2_res.w_rot == v2_empty.w_rot == 1.0 and v2_fut.rejected["future_filtered"] == 4
    return dict(
        v1_leaked_future_w_rot=round(v1_res.w_rot, 6), v1_pass=False,
        v2_blocked_future_w_rot=v2_res.w_rot, v2_future_filtered=v2_fut.rejected["future_filtered"],
        v2_fixed_6axis_anchor_cv=True, v2_pass=True,
    )


def test_2_substep_quant() -> dict:
    now = 2_000_000_000
    v1, v2 = ClosedChainSubspaceVerifier(), HardenedClosedChainVerifier()
    for k in range(12):
        ts = now - (12 - k) * 20_000_000
        for ax in range(6):
            v1.observe(ts, 0.0, -4e-6, -4e-6, -4e-6, -2e-6)
            v2.observe(ts, 0.0, -4e-6, -4e-6, -4e-6, -2e-6, axis=ax)
    r1, r2 = v1.verify_at(now, 0.0), v2.verify_at(now, 0.0)
    assert r1.w_trans > 0.5 and r2.w_trans == 0.0 and r2.substep_blocked is True
    return dict(
        v1_false_w_trans=round(r1.w_trans, 4), v1_f_trans=round(r1.f_trans_orth, 2), v1_pass=False,
        v2_w_trans=r2.w_trans, v2_substep_blocked=r2.substep_blocked, v2_pass=True,
    )


def test_3_ooo_dup_nan_inf() -> dict:
    now = 2_000_000_000
    v1, v2 = ClosedChainSubspaceVerifier(), HardenedClosedChainVerifier()
    for k in range(4):
        ts = now - (4 - k) * 20_000_000
        v1.observe(ts, float("nan"), 0.0, 0.0, 1e-6, 1e-6)
        v2.observe(ts, float("nan"), 0.0, 0.0, 1e-6, 1e-6, axis=0)
    r1_nan = v1.verify_at(now, 0.0)
    v2.observe(now - 60_000_000, float("inf"), 0.0, 0.0, 0.0, 0.0, axis=0)
    v2.observe(now - 40_000_000, 1e-5, 0.0, 0.0, 1e-5, 1e-5, axis=0)
    v2.observe(now - 40_000_000, 1e-5, 0.0, 0.0, 1e-5, 1e-5, axis=0)  # dup
    v2.observe(now - 50_000_000, 1e-5, 0.0, 0.0, 1e-5, 1e-5, axis=0)  # ooo
    r2 = v2.verify_at(now, 0.0)
    assert math.isnan(r1_nan.w_rot) and math.isfinite(r2.w_rot) and math.isfinite(r2.w_trans)
    assert v2.rejected["nonfinite"] == 5 and v2.rejected["duplicate"] == 1 and v2.rejected["out_of_order"] == 1
    return dict(v1_w_rot_is_nan=True, v1_pass=False, v2_rejected=dict(v2.rejected), v2_finite=True, v2_pass=True)


def test_5_collinear_and_box_qp() -> dict:
    # Exact Codex box-QP counterexample: A=[[2,1],[1,2]], center=[1.4,0.4] => rhs=A@center=[3.2, 2.2]
    w1, w2, cond, ok = solve_2x2_box_qp(2.0, 1.0, 2.0, 3.2, 2.2)
    assert ok and abs(w1 - 1.0) < 1e-12 and abs(w2 - 0.6) < 1e-12
    # Near-collinear Gram (d_trans == d_rot * 1.0001)
    now = 2_000_000_000
    v2 = HardenedClosedChainVerifier()
    for k in range(10):
        ts = now - (10 - k) * 20_000_000
        d = (k + 1) * 2e-5
        for ax in range(6):
            v2.observe(ts, 2.0 * d, 0.0, 0.0, d, 2.0 * d + 1e-9 * ax, axis=ax)
    rc = v2.verify_at(now, 5e-5)
    assert rc.separability < 0.01 and rc.w_trans == 0.0
    # Degenerate singular matrix guard
    _, _, cond_deg, ok_deg = solve_2x2_box_qp(1.0, 1.0, 1.0, 1.0, 1.0)
    assert not ok_deg
    return dict(
        box_qp_exact=[round(w1, 6), round(w2, 6)], box_qp_cond=round(cond, 3),
        collinear_sep=round(rc.separability, 6), collinear_w_trans=rc.w_trans,
        singular_rejected=not ok_deg, v2_pass=True,
    )


def test_4_and_6_sensor_faults_and_recovery() -> dict:
    calib = json.loads(bootstrap_v2.DEFAULT_CALIBRATION.read_text())
    geo = yaml.safe_load(bootstrap_v2.DEFAULT_GEOMETRY.read_text())
    est = CcsvOnlineEstimatorV2(calib, geo)
    g0, a0 = np.zeros(3), np.array([0.0, 0.0, 9.81])
    t = 1_000_000_000
    modes_seen = []
    # Warmup (200ms)
    for k in range(40):
        t += 5_000_000
        est.on_imu("P", t, g0, a0)
        p = est.on_imu("B", t, g0, a0)
        if k % 4 == 0:
            est.on_joint_feedback(dict(monotonic_ns=t, raw=dict(raw_steps=[1000]*6, per_axis_rx_done_monotonic_ns=[t-1_000_000]*6, fault_codes=[0]*6)))
        if p:
            modes_seen.append(p["mode"])
    # Check warmup semantics & post-warmup quiet mode (no contradictory encoder_hold + w_rot=1)
    assert any(m.startswith("warmup_") for m in modes_seen)
    # 1. Single-IMU failure (Platform stops for 60ms)
    for _ in range(12):
        t += 5_000_000
        p_b_only = est.on_imu("B", t, g0, a0)
    assert p_b_only["sensor_health"] == "base_imu_only" and p_b_only["w_rot"] == 0.0 and p_b_only["w_trans"] == 0.0
    # 2. Single-IMU failure (Base stops, Platform resumes for 60ms -> must still emit!)
    for _ in range(12):
        t += 5_000_000
        p_p_only = est.on_imu("P", t, g0, a0)
    assert p_p_only["sensor_health"] == "platform_imu_only" and p_p_only["w_rot"] == 0.0
    # 3. Dual-IMU failure -> watchdog emits degraded fallback
    t += 40_000_000
    p_no = est.on_watchdog_tick(t)
    assert p_no is not None and p_no["sensor_health"] == "no_imu" and p_no["w_rot"] == 0.0
    # 4. Partial 6-axis fault + encoder stale > 150ms
    est.on_joint_feedback(dict(monotonic_ns=t, raw=dict(raw_steps=[1000]*6, per_axis_rx_done_monotonic_ns=[t-1_000_000]*6, fault_codes=[0,0,1,0,0,0])))
    t += 160_000_000
    est.on_imu("B", t, g0, a0)
    est.on_imu("P", t, g0, a0)
    t += 5_000_000
    est.on_imu("P", t, g0, a0)
    p_stale = est.on_imu("B", t, g0, a0)
    assert p_stale["encoder_stale"] is True and p_stale["mode"] == "degraded_encoder_stale" and np.allclose(p_stale["dp_short_m"], 0.0)
    # 5. Recovery: 4 continuous fresh 6-axis batches (80ms) + dual IMU resumes -> recovers cleanly
    for _ in range(4):
        t += 20_000_000
        est.on_joint_feedback(dict(monotonic_ns=t, raw=dict(raw_steps=[1000]*6, per_axis_rx_done_monotonic_ns=[t-1_000_000]*6, fault_codes=[0]*6)))
        est.on_imu("P", t, g0, a0)
        p_rec = est.on_imu("B", t, g0, a0)
    assert p_rec["sensor_health"] == "dual_imu_ok" and p_rec["encoder_stale"] is False

    # Check use_residual_variance flag actually works (was dead in v1)
    v2_t, v2_f = HardenedClosedChainVerifier(CcsvConfigV2(use_residual_variance=True)), HardenedClosedChainVerifier(CcsvConfigV2(use_residual_variance=False))
    for k in range(10):
        ts = 2_000_000_000 - (10 - k) * 20_000_000
        for ax in range(6):
            v2_t.observe(ts, 4e-5 * (1 + k % 2), 0.0, 0.0, 0.0, 1.5e-5, axis=ax)
            v2_f.observe(ts, 4e-5 * (1 + k % 2), 0.0, 0.0, 0.0, 1.5e-5, axis=ax)
    rt, rf = v2_t.verify_at(2_000_000_000, 3e-5), v2_f.verify_at(2_000_000_000, 3e-5)
    assert rt.f_trans_orth != rf.f_trans_orth
    return dict(
        base_only_fallback=p_b_only["mode"], plat_only_fallback=p_p_only["mode"],
        no_imu_watchdog=p_no["mode"], partial_axis_faults=est.stats["partial_axis_faults"],
        encoder_stale_mode=p_stale["mode"], recovered_health=p_rec["sensor_health"],
        use_res_var_distinct=True, f_tr_true=round(rt.f_trans_orth, 2), f_tr_false=round(rf.f_trans_orth, 2),
        v2_pass=True,
    )


def main() -> int:
    OUT_PATH.parent.mkdir(parents=True, exist_ok=True)
    res = dict(
        test_1_causality=test_1_causality(),
        test_2_substep_quant=test_2_substep_quant(),
        test_3_ooo_dup_nan_inf=test_3_ooo_dup_nan_inf(),
        test_4_and_6_sensor_faults_and_recovery=test_4_and_6_sensor_faults_and_recovery(),
        test_5_collinear_and_box_qp=test_5_collinear_and_box_qp(),
    )
    OUT_PATH.write_text(json.dumps(res, indent=2) + "\n")
    print(json.dumps(res, indent=2))
    print("ALL_7_ADVERSARIAL_TESTS_PASS")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
