"""A03/A04 quantization and warmup cases using the Online-2.1 entry points."""
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from test_phase1 import CASES, Candidate, packet_contract, ts
from core_acceptance import A, RULE

QUANTIZATION = RULE["quantization"]
STEP_M = QUANTIZATION["encoder_step_um"] * 1e-6


@pytest.mark.parametrize("case", [name for name in CASES if name.startswith(("A03_", "A04_"))])
def test_frozen_phase2_contract(case):
    CASES[case](Candidate())


def quantized_history(profile):
    """Build actual axis readings at staggered RX times, then admit one batch at a time."""
    est = Candidate().new()
    offsets = np.array([0, 2, 4, 6, 8, 10])
    phase_um = np.array([-8, 5, 3, -5, 7, -2])
    if profile == "subgrid":
        phase_um = np.array([-4, 2, -1, 1, 3, -3])
    elif profile == "cross_grid":
        phase_um = np.array([7, 8, 9, 7, 8, 9])
    elif profile == "partly_cross_grid":
        phase_um = np.array([7, 8, -1, 1, 3, -3])
    observed = [[] for _ in offsets]
    positions = [[] for _ in offsets]
    max_quant_error = 0.0
    for batch in range(QUANTIZATION["batches"]):
        for axis, offset in enumerate(offsets):
            # Axis 5 is missing. On the other axes, drops follow different phases.
            if axis == 5 or (batch + 2 * axis) % 5 == 0:
                continue
            rx_ms = batch * QUANTIZATION["batch_period_ms"] + 1 + 1.5 * axis
            # Even the final axial sample must be available before batch admission.
            ready_ms = batch * QUANTIZATION["batch_period_ms"] + 10
            nominal = offset * STEP_M
            ramp = 7e-6 * np.clip((rx_ms - 30) / 120, 0, 1)
            motion = 0.0 if profile == "static_bias" else ramp
            truth = nominal + phase_um[axis] * 1e-6 + motion
            noisy = truth + (-1.0)**(batch + axis) * 0.8e-6
            code = int(np.rint(noisy / STEP_M))
            measured = code * STEP_M
            # A fixed model-to-encoder offset is not encoder motion.
            hold = nominal - (16.0 + axis) * (-1.0)**axis * 1e-6 if profile == "static_bias" else nominal
            inertial = truth if profile == "static_bias" else nominal + motion
            assert rx_ms < ready_ms
            assert est.verifier.observe(ts(ready_ms), measured, hold, hold, hold, inertial, axis=axis)
            max_quant_error = max(max_quant_error, abs(measured - noisy))
            observed[axis].append(code)
            positions[axis].append(truth)
    cred = est.verifier.verify_at(ts(250), cur_d_cv_rms=0.0)
    return dict(
        cred=cred,
        rows=sum(map(len, observed)),
        code_span=max(np.ptp(values) for values in observed if values),
        crossing_axes=sum(np.ptp(values) > 0 for values in observed if values),
        motion_um=1e6 * max(np.ptp(values) for values in positions if values),
        quant_error_um=1e6 * max_quant_error,
    )


@pytest.mark.parametrize("profile", ["static_bias", "subgrid", "cross_grid", "partly_cross_grid"])
def test_async_quantized_readings_with_missing_axes(profile):
    data = quantized_history(profile)
    cred = data["cred"]
    assert data["rows"] < QUANTIZATION["batches"] * 6
    assert data["quant_error_um"] <= QUANTIZATION["encoder_step_um"] / 2
    assert np.isfinite([cred.w_cv, cred.w_rot, cred.w_trans]).all()
    if profile in ("cross_grid", "partly_cross_grid"):
        assert data["code_span"] == 1
        assert data["crossing_axes"] == (5 if profile == "cross_grid" else 2)
        assert 0 < data["motion_um"] < QUANTIZATION["encoder_step_um"]
        assert cred.w_trans >= QUANTIZATION["minimum_cross_grid_weight"]
    else:
        assert data["code_span"] == 0
        assert (data["motion_um"] > 0) == (profile == "subgrid")
        assert cred.w_trans <= QUANTIZATION["maximum_rejected_weight"]
        assert cred.w_rot == 1.0


def test_missing_axis_history_cannot_turn_a_model_residual_into_motion():
    verifier = Candidate().new().verifier
    for batch in range(QUANTIZATION["batches"]):
        ready_ns = ts(20 * batch)
        # Fixed reading on axis 0. Axis 1 is seen once after the other batches.
        rows = [(0, 0.0)] if batch < QUANTIZATION["batches"] - 1 else [(0, 0.0), (1, STEP_M)]
        for axis, measured in rows:
            hold = measured - STEP_M
            assert verifier.observe(ready_ns, measured, hold, hold, hold, measured, axis=axis)
    cred = verifier.verify_at(ts(250), cur_d_cv_rms=0.0)
    assert cred.verified_batches == QUANTIZATION["batches"]
    assert cred.substep_blocked and cred.w_trans == 0.0


def _warmup_packet(rate):
    target = Candidate()
    est = target.build(end=40)
    target.gyro(est, "P", 45, change=rate)
    packet = target.gyro(est, "B", 50)
    return est, packet


@pytest.mark.parametrize("rate", [0.0, 0.1, -0.1])
def test_warmup_preserves_gyro_and_reconstructs_published_state(rate):
    est, packet = _warmup_packet(rate)
    packet_contract(packet)
    anchor = est._anchor
    assert packet["state_valid"] and packet["ik_valid"]
    assert packet["verified_batches"] < est.cfg.min_batches
    assert packet["mode"] == "warmup_gyro_prior"
    assert packet["w_rot"] == 1.0 and packet["w_trans"] == 0.0
    rotation = Rotation.from_quat(packet["quat_BP_xyzw"]).as_matrix()
    expected_r = Rotation.from_rotvec([rate * 0.005, 0.0, 0.0]).as_matrix() @ anchor.R0
    elapsed = (packet["stamp_ns"] - anchor.anchor_ns) * 1e-9
    expected_p = anchor.p0 + packet["w_cv"] * elapsed * anchor.v0
    np.testing.assert_allclose(rotation, expected_r, rtol=0, atol=1e-8)
    np.testing.assert_allclose(packet["p_BP_m"], expected_p, rtol=0, atol=A["numeric_atol_m"])
    expected_q = est.kin.inverse_kinematics(np.r_[expected_p, Rotation.from_matrix(expected_r).as_euler("xyz")])
    np.testing.assert_allclose(packet["q_pred_m"], expected_q, rtol=0, atol=A["numeric_atol_m"])


def test_only_valid_causal_batches_complete_warmup():
    est = Candidate().new()
    verifier = est.verifier
    now = ts(2500)
    for cycle, ms in enumerate((10, 2440, 2460, 2480, 2500, 2520)):
        for axis in range(6 if cycle % 2 else 3):
            measured = cycle * STEP_M
            assert verifier.observe(ts(ms), measured, 0.0, 0.0, 0.0, measured, axis=axis)
        assert not verifier.observe(ts(ms), float("nan"), 0.0, 0.0, 0.0, 0.0, axis=5)
        assert not verifier.observe(ts(ms), measured, 0.0, 0.0, 0.0, measured, axis=0)
    warm = verifier.verify_at(now, cur_d_cv_rms=0.0)
    assert warm.verified_batches == est.cfg.min_batches - 1
    assert warm.mode == "warmup_gyro_prior" and warm.w_rot == 1.0 and warm.w_trans == 0.0
    ready = verifier.verify_at(now + 1, cur_d_cv_rms=0.0)
    assert ready.verified_batches == est.cfg.min_batches
    assert ready.w_trans >= QUANTIZATION["minimum_cross_grid_weight"]
