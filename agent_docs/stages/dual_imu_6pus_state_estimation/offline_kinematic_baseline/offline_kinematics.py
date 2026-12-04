#!/usr/bin/env python3
"""Dual IMU + 6PUS Offline Kinematics Baseline Core Library.

This module provides offline kinematic state processing for the 6PUS parallel robot:
1. Dual IMU relative attitude computation (quaternion normalization, SO(3) logarithm, Euler angles).
2. Six-axis asynchronous feedback time-alignment (per-axis monotonic timestamps, linear interpolation,
   data age tracking, timeout and boundary detection).
3. 6PUS forward kinematics with 25 mm offset decoupling, constraint residual tracking, analytical
   geometric Jacobian computation, non-dimensional condition number, and encoder error sensitivity.
4. Discrete vs continuous sensor noise estimation (sigma^2 vs Q_c).
5. Standardized KinematicStateFrame data container for downstream filter integration.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import json
import math
from pathlib import Path
import sys
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np

# Ensure pus6_kinematics is in sys.path
SCRIPT_DIR = Path(__file__).resolve().parent
REPO_ROOT = SCRIPT_DIR.parents[3]
KINEMATICS_SRC = REPO_ROOT / "bone_ws/src/pus6_kinematics"
if str(KINEMATICS_SRC) not in sys.path:
    sys.path.insert(0, str(KINEMATICS_SRC))

try:
    from pus6_kinematics.analytical_6pus import Analytical6PusKinematics
    from pus6_kinematics.geometry_config import GeometryConfig, load_geometry_config
except ImportError:
    Analytical6PusKinematics = None
    GeometryConfig = None
    load_geometry_config = None


# =============================================================================
# 1. SO(3) Lie Group and Relative Attitude Processor
# =============================================================================

def quat_normalize(q: Sequence[float]) -> Tuple[np.ndarray, float]:
    """Normalize quaternion [x, y, z, w].
    
    Returns:
        (q_normalized, norm_error) where norm_error = abs(norm - 1.0)
    """
    values = np.asarray(q, dtype=float)
    if values.shape != (4,) or not np.isfinite(values).all():
        raise ValueError("quaternion requires four finite xyzw values")
    x, y, z, w = values
    norm = float(np.linalg.norm(values))
    if not math.isfinite(norm) or norm < 1e-12:
        raise ValueError("zero quaternion is invalid, not identity")
    norm_err = abs(norm - 1.0)
    return np.array([x / norm, y / norm, z / norm, w / norm], dtype=np.float64), norm_err


def quat_to_rot_matrix(q: Sequence[float]) -> np.ndarray:
    """Convert quaternion [x, y, z, w] to 3x3 rotation matrix R in SO(3).
    
    Transforms vector from local body frame to reference frame: v_ref = R * v_body.
    """
    qn, _ = quat_normalize(q)
    x, y, z, w = qn
    return np.array([
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
        [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
        [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
    ], dtype=np.float64)


def rot_matrix_to_euler_zyx(R: np.ndarray) -> Tuple[float, float, float]:
    """Extract intrinsic ZYX (Yaw-Pitch-Roll) Euler angles in radians: (roll, pitch, yaw).
    
    R = Rz(yaw) * Ry(pitch) * Rx(roll).
    """
    sy = math.sqrt(R[0, 0] ** 2 + R[1, 0] ** 2)
    singular = sy < 1e-6
    if not singular:
        roll = math.atan2(R[2, 1], R[2, 2])
        pitch = math.atan2(-R[2, 0], sy)
        yaw = math.atan2(R[1, 0], R[0, 0])
    else:
        roll = math.atan2(-R[1, 2], R[1, 1])
        pitch = math.atan2(-R[2, 0], sy)
        yaw = 0.0
    return roll, pitch, yaw


def so3_hat(omega: Sequence[float]) -> np.ndarray:
    """Skew-symmetric matrix [omega]_x."""
    wx, wy, wz = float(omega[0]), float(omega[1]), float(omega[2])
    return np.array([
        [0.0, -wz, wy],
        [wz, 0.0, -wx],
        [-wy, wx, 0.0],
    ], dtype=np.float64)


def so3_vee(omega_hat: np.ndarray) -> np.ndarray:
    """Extract vector from skew-symmetric matrix."""
    return np.array([omega_hat[2, 1], omega_hat[0, 2], omega_hat[1, 0]], dtype=np.float64)


def so3_log(R: np.ndarray) -> Tuple[float, np.ndarray, np.ndarray]:
    """Logarithmic map on SO(3).
    
    Given R in SO(3), finds theta in [0, pi] and unit rotation axis u such that
    R = Exp([theta * u]_x).
    
    Returns:
        (theta_rad, rotation_vector_rad, rotation_axis_unit)
        where rotation_vector = theta * u = Log(R)^v.
    """
    R = np.asarray(R, dtype=float)
    if R.shape != (3, 3) or not np.isfinite(R).all() or not np.allclose(R.T @ R, np.eye(3), atol=1e-7) or not np.isclose(np.linalg.det(R), 1, atol=1e-7):
        raise ValueError("SO(3) matrix required")
    tr = float(np.trace(R))
    # Clamp to [-1, 3] mathematically: cos(theta) = (tr - 1) / 2
    cos_theta = (tr - 1.0) / 2.0
    cos_theta = max(-1.0, min(1.0, cos_theta))
    theta = math.acos(cos_theta)

    if theta < 1e-7:
        # First-order Taylor approximation
        omega_vee = 0.5 * np.array([
            R[2, 1] - R[1, 2],
            R[0, 2] - R[2, 0],
            R[1, 0] - R[0, 1]
        ], dtype=np.float64)
        axis = np.array([0.0, 0.0, 1.0], dtype=np.float64)
        return float(np.linalg.norm(omega_vee)), omega_vee, axis

    if theta < math.pi - 1e-4:
        factor = theta / (2.0 * math.sin(theta))
        omega_vee = factor * np.array([
            R[2, 1] - R[1, 2],
            R[0, 2] - R[2, 0],
            R[1, 0] - R[0, 1]
        ], dtype=np.float64)
        axis = omega_vee / theta
        return theta, omega_vee, axis

    # Near pi: use symmetric part (R + I) / 2 = u * u^T
    sym = 0.5 * (R + np.eye(3, dtype=np.float64))
    diag = np.diagonal(sym)
    max_idx = int(np.argmax(diag))
    u = np.zeros(3, dtype=np.float64)
    u[max_idx] = math.sqrt(max(0.0, diag[max_idx]))
    for j in range(3):
        if j != max_idx:
            u[j] = sym[max_idx, j] / max(1e-12, u[max_idx])
    norm_u = float(np.linalg.norm(u))
    if norm_u > 1e-12:
        u = u / norm_u
    else:
        u = np.array([1.0, 0.0, 0.0], dtype=np.float64)
    skew_part = so3_vee(R - R.T)
    if np.dot(u, skew_part) < 0:
        u = -u
    omega_vee = theta * u
    return theta, omega_vee, u


def so3_exp(omega: Sequence[float]) -> np.ndarray:
    """Exponential map from so(3) Lie algebra to SO(3) Lie group (Rodrigues formula)."""
    omega = np.asarray(omega, dtype=np.float64)
    theta = float(np.linalg.norm(omega))
    if theta < 1e-7:
        return np.eye(3, dtype=np.float64) + so3_hat(omega)
    u = omega / theta
    K = so3_hat(u)
    return np.eye(3, dtype=np.float64) + math.sin(theta) * K + (1.0 - math.cos(theta)) * (K @ K)


class DualImuAttitudeProcessor:
    """Processes Base and Platform IMU streams to evaluate relative attitude."""

    @staticmethod
    def process_pair(
        q_base: Sequence[float],
        q_plat: Sequence[float],
        gyro_base: Optional[Sequence[float]] = None,
        gyro_plat: Optional[Sequence[float]] = None,
        acc_base: Optional[Sequence[float]] = None,
        acc_plat: Optional[Sequence[float]] = None,
    ) -> Dict[str, Any]:
        """Compute relative rotation matrix R_BP = R_B^T * R_P and SO(3) metrics.
        
        Note:
            R_B: Base IMU body to World frame
            R_P: Platform IMU body to World frame
            R_BP: Platform IMU body to Base IMU body (v_B = R_BP * v_P)
        """
        q_b_norm, err_b = quat_normalize(q_base)
        q_p_norm, err_p = quat_normalize(q_plat)

        R_B = quat_to_rot_matrix(q_b_norm)
        R_P = quat_to_rot_matrix(q_p_norm)

        # R_BP transforms Platform coordinates into Base coordinates:
        # R_P = R_B * R_BP  =>  R_BP = R_B^T * R_P
        R_BP = R_B.T @ R_P

        theta_rad, omega_log, axis = so3_log(R_BP)
        roll, pitch, yaw = rot_matrix_to_euler_zyx(R_BP)

        res: Dict[str, Any] = {
            "R_B": R_B,
            "R_P": R_P,
            "R_BP": R_BP,
            "q_base_normalized": q_b_norm,
            "q_plat_normalized": q_p_norm,
            "q_base_norm_err": err_b,
            "q_plat_norm_err": err_p,
            "relative_angle_rad": theta_rad,
            "relative_angle_deg": math.degrees(theta_rad),
            "so3_log_vector": omega_log,
            "rotation_axis": axis,
            "relative_euler_zyx_rad": (roll, pitch, yaw),
            "relative_euler_zyx_deg": (math.degrees(roll), math.degrees(pitch), math.degrees(yaw)),
        }

        # Preserve raw inertial measurements
        if gyro_base is not None:
            res["gyro_base_rad_s"] = np.asarray(gyro_base, dtype=np.float64)
        if gyro_plat is not None:
            res["gyro_plat_rad_s"] = np.asarray(gyro_plat, dtype=np.float64)
        if acc_base is not None:
            res["acc_base_m_s2"] = np.asarray(acc_base, dtype=np.float64)
        if acc_plat is not None:
            res["acc_plat_m_s2"] = np.asarray(acc_plat, dtype=np.float64)

        return res


# =============================================================================
# 2. Six-Axis Asynchronous Time Aligner
# =============================================================================

# The aligner is independent of ROS and keeps reception and availability distinct.
from alignment import AlignedJointState, SixAxisAsynchronousAligner


# =============================================================================
# 3. 6PUS Analytical Kinematics, Jacobian, and Error Sensitivity Baseline
# =============================================================================

@dataclass
class KinematicsBaselineResult:
    """Result of forward kinematics solve and local differential analysis."""
    pose: List[float]                     # [x, y, z, roll, pitch, yaw] in SI (m, rad)
    position_m: np.ndarray                # [x, y, z] in meters
    rotation_matrix: np.ndarray           # 3x3 rotation matrix R_FK in SO(3)
    converged: bool                       # True if LM solver converged
    iterations: int                       # Iteration count
    residual_norm_m: float                # L2 norm of strut length constraints (m)
    jacobian: np.ndarray                  # 6x6 spatial constraint Jacobian J (m / rad mixed)
    jacobian_nondim: np.ndarray           # 6x6 non-dimensionalized Jacobian J_bar
    condition_number: float               # kappa(J_bar) = sigma_max / sigma_min
    manipulability: float                 # sqrt(det(J * J^T)) in mixed SI (m^3)
    manipulability_nondim: float          # sqrt(det(J_bar * J_bar^T)) dimensionless
    singular_values: np.ndarray           # 6 singular values of J_bar
    raw_condition_number: float
    raw_singular_values: np.ndarray
    sensitivity_matrix: np.ndarray        # S = J^-1 mapping delta_q to delta_x
    encoder_worst_case_disp_um: np.ndarray# Worst-case Cartesian position error (um) for 25 um step
    encoder_worst_case_rot_urad: np.ndarray# Worst-case Cartesian rotation error (urad) for 25 um step
    encoder_rms_disp_um: np.ndarray       # 1-sigma Cartesian position error (um) under uniform step
    encoder_rms_rot_urad: np.ndarray      # 1-sigma Cartesian rotation error (urad) under uniform step


class Analytical6PusKinematicsBaseline:
    """Forward kinematics solver and differential Jacobian analysis for 6PUS mechanism."""

    CHARACTERISTIC_LENGTH_M = 0.0275  # Platform radius d = 27.5 mm used for non-dimensionalization

    def __init__(self, config_path: Optional[str | Path] = None) -> None:
        if Analytical6PusKinematics is None:
            raise RuntimeError("pus6_kinematics module could not be imported.")
        self.kin = Analytical6PusKinematics(config_path=config_path)
        self.base_anchors = np.asarray(self.kin.base_anchors, dtype=np.float64)
        self.platform_anchors = np.asarray(self.kin.platform_anchors_body, dtype=np.float64)
        self.strut_length = float(self.kin.strut_length)
        self.l_c = self.kin.geometry_config.platform_radius_m

    def compute_constraint_jacobian(
        self,
        q_joints: Sequence[float],
        pose: Sequence[float],
    ) -> Tuple[np.ndarray, np.ndarray]:
        """Compute the 6x6 analytical constraint Jacobian J mapping platform twist xi to joint velocity dot{q}.
        
        xi = [dot{r}^T, Omega^T]^T (twist in base frame B, where Omega is spatial angular velocity).
        dot{q} = J * xi.
        
        From Eq. (21) in Core Math Formulas:
            J_i = [ g_i^T, (s_i x g_i)^T ]
        where:
            s_i = R * b_i (platform anchor vector in base frame)
            l_i = r + s_i - a_i(q_i) (strut vector from slider to platform anchor)
            h_i = l_i^T e_z = l_{iz} (vertical component)
            g_i = l_i / h_i = [ l_{ix}/l_{iz}, l_{iy}/l_{iz}, 1 ]^T
            
        Returns:
            (J, J_bar) where J has mixed units, and J_bar = J * diag(I_3, l_c^-1 * I_3) is dimensionless.
        """
        x, y, z, roll, pitch, yaw = pose
        p = np.array([x, y, z], dtype=np.float64)
        # Compute rotation matrix from ZYX Euler angles
        R = np.asarray(self.kin._rotation_matrix_zyx(roll, pitch, yaw), dtype=np.float64)

        J = np.zeros((6, 6), dtype=np.float64)

        for i in range(6):
            b_i = self.platform_anchors[i]
            s_i = R @ b_i
            a_i = np.array([self.base_anchors[i, 0], self.base_anchors[i, 1], q_joints[i]], dtype=np.float64)
            ell_i = p + s_i - a_i

            h_i = ell_i[2] # vertical component
            if abs(h_i) < 1e-6:
                raise ValueError(f"Limb {i+1} near horizontal singularity: h_i={h_i}")

            # g_i = ell_i / h_i
            g_i = ell_i / h_i
            # Translational block: g_i^T (dimensionless)
            J[i, 0:3] = g_i
            # Rotational block: (s_i x g_i)^T (units: meters)
            J[i, 3:6] = np.cross(s_i, g_i)

        # Non-dimensionalize rotational columns using characteristic length l_c:
        # xi_bar = [dot{r}^T, (l_c * Omega)^T]^T
        # J_bar = J * diag(I_3, l_c^-1 * I_3)
        scale_diag = np.array([1.0, 1.0, 1.0, 1.0 / self.l_c, 1.0 / self.l_c, 1.0 / self.l_c], dtype=np.float64)
        J_bar = J * scale_diag[np.newaxis, :]

        return J, J_bar

    def solve_and_analyze(
        self,
        q_joints: Sequence[float],
        initial_guess: Optional[Sequence[float]] = None,
        max_iter: int = 30,
        tol: float = 1e-10,
    ) -> KinematicsBaselineResult:
        """Solve forward kinematics for slider vector q and compute singularity & error metrics.
        
        Args:
            q_joints: 6-element slider position in meters (decoupled coordinate q = s + 0.025 m).
        """
        fk_res = self.kin.forward_kinematics_with_metrics(
            joint_positions=q_joints,
            initial_guess=initial_guess,
            max_iter=max_iter,
            tol=tol,
        )

        pose = fk_res.pose
        R_FK = np.asarray(fk_res.rotation_matrix, dtype=np.float64)
        pos_m = np.asarray(fk_res.position_m, dtype=np.float64)

        # Compute Jacobian
        J, J_bar = self.compute_constraint_jacobian(q_joints, pose)

        # Singular Value Decomposition of non-dimensional Jacobian
        U, s_vals, Vt = np.linalg.svd(J_bar)
        cond_num = float(s_vals[0] / max(1e-12, s_vals[-1]))
        manip = float(math.sqrt(max(0.0, float(np.linalg.det(J @ J.T)))))
        manip_nondim = float(math.sqrt(max(0.0, float(np.linalg.det(J_bar @ J_bar.T)))))

        # Sensitivity matrix S = J^-1 mapping delta_q to delta_xi
        try:
            S = np.linalg.inv(J)
        except np.linalg.LinAlgError:
            S = np.linalg.pinv(J)

        # Quantization step: 25 um
        delta_q_step_m = self.kin.geometry_config.meters_per_step

        # 1. Worst-case error along each Cartesian coordinate:
        # |delta_x_j|_max = sum_i |S_{ji}| * delta_q
        worst_case_x = np.sum(np.abs(S), axis=1) * delta_q_step_m
        worst_case_disp_um = worst_case_x[0:3] * 1e6
        worst_case_rot_urad = worst_case_x[3:6] * 1e6

        # 2. RMS / 1-sigma error under uniform independent quantization:
        # sigma_q = 25 um / sqrt(12)
        sigma_q = delta_q_step_m / math.sqrt(12.0)
        rms_x = sigma_q * np.sqrt(np.diag(S @ S.T))
        rms_disp_um = rms_x[0:3] * 1e6
        rms_rot_urad = rms_x[3:6] * 1e6

        return KinematicsBaselineResult(
            pose=pose,
            position_m=pos_m,
            rotation_matrix=R_FK,
            converged=fk_res.converged,
            iterations=fk_res.iterations,
            residual_norm_m=fk_res.residual_norm,
            jacobian=J,
            jacobian_nondim=J_bar,
            condition_number=cond_num,
            manipulability=manip,
            manipulability_nondim=manip_nondim,
            singular_values=s_vals,
            raw_condition_number=float(np.linalg.cond(J)),
            raw_singular_values=np.linalg.svd(J, compute_uv=False),
            sensitivity_matrix=S,
            encoder_worst_case_disp_um=worst_case_disp_um,
            encoder_worst_case_rot_urad=worst_case_rot_urad,
            encoder_rms_disp_um=rms_disp_um,
            encoder_rms_rot_urad=rms_rot_urad,
        )


# =============================================================================
# 4. Sensor Noise and Power Spectral Density Estimator
# =============================================================================

class SensorNoiseEstimator:
    """Finite-sample statistics; continuous noise density is conditional only."""

    @staticmethod
    def estimate_noise_statistics(samples, sample_rate_hz, *, assume_independent_white=False):
        x = np.asarray(samples, dtype=float)
        if x.ndim == 1:
            x = x[:, None]
        if x.ndim != 2 or len(x) < 2 or not np.isfinite(x).all():
            raise ValueError("at least two finite vector samples required")
        if not math.isfinite(sample_rate_hz) or sample_rate_hz <= 0:
            raise ValueError("positive sample rate required")
        cov = np.atleast_2d(np.cov(x, rowvar=False, ddof=1))
        var = np.diag(cov)
        centered = x - x.mean(axis=0)
        rho = np.divide(np.sum(centered[:-1]*centered[1:], axis=0),
                        np.sum(centered**2, axis=0), out=np.zeros(x.shape[1]),
                        where=np.sum(centered**2, axis=0) > 0)
        return dict(num_samples=len(x), sample_rate_hz=sample_rate_hz,
                    dt_seconds=1/sample_rate_hz, mean=x.mean(axis=0),
                    variance_discrete=var, std_discrete=np.sqrt(var),
                    covariance_discrete=cov, lag1_autocorrelation=rho,
                    psd_continuous_Qc=var/sample_rate_hz if assume_independent_white else None,
                    conditional_white_Qc=var/sample_rate_hz,
                    density_status="conditional independent sample averages; not identified continuous density")


# =============================================================================
# 5. Standardized Kinematic State Frame Container
# =============================================================================

# Canonical filter interface is shared by all future observers/ESKF/UKF.
# This legacy name is an alias, not a second incompatible state schema.
from interfaces import UnifiedState as KinematicStateFrame
