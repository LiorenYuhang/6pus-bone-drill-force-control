#!/usr/bin/env python3
"""Comprehensive Unit Tests for Dual IMU + 6PUS Offline Kinematics Baseline.

Validates:
1. SO(3) group operations, quaternion normalization, Log and Exp maps, relative attitude.
2. SixAxisAsynchronousAligner on synthetic staggered data, interpolation accuracy, timeout/extrapolation detection.
3. 25 mm offset decoupling contract (q = s + 0.025 m).
4. Analytical geometric Jacobian vs finite-difference numerical perturbation (< 1e-4 relative error).
5. Error propagation from encoder resolution to Cartesian position/rotation.
6. Sensor noise estimator (discrete variance vs continuous PSD).
"""

from __future__ import annotations

import math
from pathlib import Path
import sys
import unittest

import numpy as np

# Ensure module path
SCRIPT_DIR = Path(__file__).resolve().parent
REPO_ROOT = SCRIPT_DIR.parents[3]
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from offline_kinematics import (
    AlignedJointState,
    Analytical6PusKinematicsBaseline,
    DualImuAttitudeProcessor,
    KinematicsBaselineResult,
    SensorNoiseEstimator,
    quat_normalize,
    quat_to_rot_matrix,
    rot_matrix_to_euler_zyx,
    so3_exp,
    so3_hat,
    so3_log,
    so3_vee,
    SixAxisAsynchronousAligner,
)


class TestSo3AndAttitude(unittest.TestCase):
    """Test SO(3) Lie group mathematics and relative attitude calculation."""

    def test_quat_normalize(self):
        # Identity
        q_id = [0.0, 0.0, 0.0, 1.0]
        qn, err = quat_normalize(q_id)
        np.testing.assert_allclose(qn, [0.0, 0.0, 0.0, 1.0])
        self.assertAlmostEqual(err, 0.0)

        # Scaled
        q_scaled = [0.0, 0.0, 3.0, 4.0]
        qn, err = quat_normalize(q_scaled)
        np.testing.assert_allclose(qn, [0.0, 0.0, 0.6, 0.8])
        self.assertAlmostEqual(err, 4.0)

        # Degenerate zero norm
        q_zero = [0.0, 0.0, 0.0, 0.0]
        with self.assertRaises(ValueError):
            quat_normalize(q_zero)

    def test_so3_log_exp_roundtrip(self):
        """Test Log(Exp(omega)) = omega for various angles and axes."""
        test_omegas = [
            np.array([0.0, 0.0, 0.0]),
            np.array([1e-8, 0.0, 0.0]),
            np.array([0.0, 0.0, math.pi / 4.0]),
            np.array([0.1, -0.2, 0.3]),
            np.array([math.pi * 0.95, 0.0, 0.0]),
            np.array([0.0, math.pi * 0.999, 0.0]),
        ]

        for w_true in test_omegas:
            R = so3_exp(w_true)
            # Verify orthogonality
            np.testing.assert_allclose(R @ R.T, np.eye(3), atol=1e-12)
            self.assertAlmostEqual(np.linalg.det(R), 1.0, places=10)

            # Compute Log
            theta, w_est, axis = so3_log(R)
            expected_theta = np.linalg.norm(w_true)
            self.assertAlmostEqual(theta, expected_theta, delta=1e-7)
            np.testing.assert_allclose(w_est, w_true, atol=1e-7)

    def test_dual_imu_relative_attitude(self):
        """Test R_BP = R_B^T * R_P on known rotations."""
        # Base rotated 30 deg about Z, Platform rotated 45 deg about Z
        w_b = np.array([0.0, 0.0, math.radians(30.0)])
        w_p = np.array([0.0, 0.0, math.radians(45.0)])
        R_B = so3_exp(w_b)
        R_P = so3_exp(w_p)

        # Create quaternions
        from scipy.spatial.transform import Rotation
        q_b = Rotation.from_matrix(R_B).as_quat() # [x, y, z, w]
        q_p = Rotation.from_matrix(R_P).as_quat()

        res = DualImuAttitudeProcessor.process_pair(q_b, q_p)
        self.assertAlmostEqual(res["relative_angle_deg"], 15.0, places=5)
        np.testing.assert_allclose(res["rotation_axis"], [0.0, 0.0, 1.0], atol=1e-6)
        roll, pitch, yaw = res["relative_euler_zyx_deg"]
        self.assertAlmostEqual(roll, 0.0, places=5)
        self.assertAlmostEqual(pitch, 0.0, places=5)
        self.assertAlmostEqual(yaw, 15.0, places=5)


class TestSixAxisAsynchronousAligner(unittest.TestCase):
    """Test asynchronous interpolation, boundary checks, and offset decoupling."""

    def setUp(self):
        # Create synthetic joint records with 15 ms serial polling skew
        # Frame rate 10 Hz (100 ms period)
        self.records = []
        num_frames = 10
        t_base_ns = 1_000_000_000 # 1.0 s

        for f in range(num_frames):
            frame_start_ns = t_base_ns + f * 100_000_000 # 100 ms interval
            # Axis i finishes at frame_start + i * 3 ms
            per_axis_rx = [frame_start_ns + i * 3_000_000 for i in range(6)]
            # Synthetic linear displacement: 1000 + f * 10 steps
            raw_steps = [1000 + f * 10 for _ in range(6)]
            # Derived q: 0.025 + steps * 25e-6
            q_geom = [0.025 + s * 25e-6 for s in raw_steps]

            rec = {
                "schema_version": 1,
                "sequence": f,
                "monotonic_ns": frame_start_ns + 18_000_000,
                "raw": {
                    "per_axis_rx_done_monotonic_ns": per_axis_rx,
                    "raw_steps": raw_steps,
                    "positions_meters": [s * 25e-6 for s in raw_steps],
                },
                "derived": {
                    "q_geometry_m": q_geom,
                }
            }
            self.records.append(rec)

        self.aligner = SixAxisAsynchronousAligner(self.records)

    def test_offset_decoupling(self):
        """Verify q = s + 0.025 m = 0.025 + raw_steps * 25e-6."""
        # Frame 0: raw_steps = 1000 -> s = 25 mm, q = 50 mm = 0.050 m
        for axis in range(6):
            self.assertAlmostEqual(self.aligner.q_geom_m[axis][0], 0.050, places=9)
            self.assertAlmostEqual(self.aligner.raw_steps[axis][0], 1000.0, places=9)

    def test_interpolation_accuracy(self):
        """Query exactly halfway between frame 0 and frame 1 for axis 0."""
        t0 = self.aligner.timestamps_ns[0][0]
        t1 = self.aligner.timestamps_ns[0][1]
        t_mid = (t0 + t1) // 2

        aligned = self.aligner.align(t_mid)
        self.assertTrue(aligned.is_valid)

        # Expected q for axis 0: halfway between 1000 and 1010 steps = 1005 steps = 0.050125 m
        expected_q0 = 0.025 + 1005 * 25e-6
        self.assertAlmostEqual(aligned.q_meters[0], expected_q0, places=8)
        self.assertAlmostEqual(aligned.raw_steps_interp[0], 1005.0, places=5)
        self.assertAlmostEqual(aligned.interval_spans_ms[0], 100.0, places=3)
        self.assertAlmostEqual(aligned.data_ages_ms[0], 50.0, places=3)

    def test_boundary_extrapolation(self):
        """Query before start and after end should trigger extrapolation flag."""
        t_early = self.aligner.min_t_ns - 1_000_000_000
        res_early = self.aligner.align(t_early)
        self.assertFalse(res_early.is_valid)
        self.assertTrue(bool(np.all(res_early.is_extrapolated)))

        t_late = self.aligner.max_t_ns + 1_000_000_000
        res_late = self.aligner.align(t_late)
        self.assertFalse(res_late.is_valid)
        self.assertTrue(bool(np.all(res_late.is_extrapolated)))

    def test_timeout_staleness(self):
        """If interval or age exceeds max_age_ns, mark stale."""
        t0 = self.aligner.timestamps_ns[0][0]
        t1 = self.aligner.timestamps_ns[0][1]
        t_mid = (t0 + t1) // 2

        # Normal query with 250 ms max age -> valid
        res_ok = self.aligner.align(t_mid, max_age_ns=250_000_000)
        self.assertFalse(bool(np.any(res_ok.is_stale)))

        # Strict query with 20 ms max age (< 50 ms age) -> stale
        res_stale = self.aligner.align(t_mid, max_age_ns=20_000_000)
        self.assertFalse(res_stale.is_valid)
        self.assertTrue(bool(np.any(res_stale.is_stale)))


class TestAnalyticalKinematicsBaseline(unittest.TestCase):
    """Test 6PUS Forward Kinematics, Jacobian, and Error Sensitivity."""

    def setUp(self):
        self.baseline = Analytical6PusKinematicsBaseline()

    def test_home_forward_kinematics(self):
        """At HOME (q = 50 mm = 0.050 m for all 6 axes), pose should be [0, 0, z_nom, 0, 0, 0]."""
        q_home = [0.050] * 6
        res = self.baseline.solve_and_analyze(q_home)

        self.assertTrue(res.converged)
        self.assertLess(res.residual_norm_m, 1e-10)
        self.assertAlmostEqual(res.position_m[0], 0.0, delta=1e-5)
        self.assertAlmostEqual(res.position_m[1], 0.0, delta=1e-5)
        self.assertAlmostEqual(res.position_m[2], 0.132612, delta=1e-4) # Nominal height ~ 132.6 mm
        self.assertAlmostEqual(res.pose[3], 0.0, delta=1e-5) # Roll
        self.assertAlmostEqual(res.pose[4], 0.0, delta=1e-5) # Pitch
        self.assertAlmostEqual(res.pose[5], 0.0, delta=1e-5) # Yaw

    def test_analytical_jacobian_vs_finite_difference(self):
        """Compare analytical constraint Jacobian with central-difference numerical perturbation."""
        q_test = [0.050, 0.0505, 0.0495, 0.0502, 0.0498, 0.0501]
        res = self.baseline.solve_and_analyze(q_test)
        J_analytical = res.jacobian # (6, 6)

        pose = res.pose
        R = res.rotation_matrix
        eps = 1e-6

        # Central difference numerical perturbation of twist xi = [dx, dy, dz, droll, dpitch, dyaw]
        J_num = np.zeros((6, 6), dtype=np.float64)

        # Perturb translation (central difference)
        for k in range(3):
            p_plus = np.array(pose[:3], dtype=np.float64)
            p_minus = np.array(pose[:3], dtype=np.float64)
            p_plus[k] += eps
            p_minus[k] -= eps

            pose_plus = [p_plus[0], p_plus[1], p_plus[2], pose[3], pose[4], pose[5]]
            pose_minus = [p_minus[0], p_minus[1], p_minus[2], pose[3], pose[4], pose[5]]

            q_plus = self.baseline.kin.inverse_kinematics(pose_plus)
            q_minus = self.baseline.kin.inverse_kinematics(pose_minus)
            J_num[:, k] = (np.array(q_plus) - np.array(q_minus)) / (2.0 * eps)

        # Perturb rotation (around spatial axes in base frame via central difference)
        for k in range(3):
            w_plus = np.zeros(3, dtype=np.float64)
            w_minus = np.zeros(3, dtype=np.float64)
            w_plus[k] = eps
            w_minus[k] = -eps

            R_plus = so3_exp(w_plus) @ R
            R_minus = so3_exp(w_minus) @ R

            roll_p, pitch_p, yaw_p = rot_matrix_to_euler_zyx(R_plus)
            roll_m, pitch_m, yaw_m = rot_matrix_to_euler_zyx(R_minus)

            pose_plus = [pose[0], pose[1], pose[2], roll_p, pitch_p, yaw_p]
            pose_minus = [pose[0], pose[1], pose[2], roll_m, pitch_m, yaw_m]

            q_plus = self.baseline.kin.inverse_kinematics(pose_plus)
            q_minus = self.baseline.kin.inverse_kinematics(pose_minus)
            J_num[:, 3 + k] = (np.array(q_plus) - np.array(q_minus)) / (2.0 * eps)

        # Check relative and absolute agreement
        np.testing.assert_allclose(J_analytical, J_num, rtol=1e-4, atol=1e-5)

    def test_jacobian_condition_number_and_sensitivity(self):
        """Verify non-dimensional condition number kappa >= 1.0 and sensitivity matrix S = J^-1."""
        q_home = [0.050] * 6
        res = self.baseline.solve_and_analyze(q_home)

        self.assertGreaterEqual(res.condition_number, 1.0)
        self.assertLess(res.condition_number, 100.0) # Well-conditioned around HOME
        self.assertGreater(res.manipulability, 1e-7)  # Dimensional mixed SI (m^3)
        self.assertGreater(res.manipulability_nondim, 0.05) # Dimensionless

        # Verify S * J = I
        np.testing.assert_allclose(res.sensitivity_matrix @ res.jacobian, np.eye(6), atol=1e-9)

        # Verify 25 um encoder error sensitivity bounds
        # Displacement worst case: Z is ~25 um, horizontal X/Y are ~230-270 um due to steep strut geometry
        for k in range(3):
            self.assertGreater(res.encoder_worst_case_disp_um[k], 10.0)
            self.assertLess(res.encoder_worst_case_disp_um[k], 350.0)


class TestSensorNoiseEstimator(unittest.TestCase):
    """Test discrete variance and continuous spectral density calculation."""

    def test_noise_estimation(self):
        np.random.seed(42)
        true_std = 0.05 # e.g. 0.05 rad/s
        sample_rate = 200.0 # 200 Hz
        N = 10000

        samples = np.random.normal(0.0, true_std, size=(N, 3))
        stats = SensorNoiseEstimator.estimate_noise_statistics(samples, sample_rate, assume_independent_white=True)

        np.testing.assert_allclose(stats["std_discrete"], [true_std, true_std, true_std], rtol=0.05)
        expected_Qc = (true_std ** 2) / sample_rate # 0.0025 / 200 = 1.25e-5
        np.testing.assert_allclose(stats["psd_continuous_Qc"], [expected_Qc, expected_Qc, expected_Qc], rtol=0.05)


if __name__ == "__main__":
    unittest.main()
