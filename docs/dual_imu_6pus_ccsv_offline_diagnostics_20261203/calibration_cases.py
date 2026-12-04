"""Conditional uncertainty from the two actual calibration fits."""
from copy import deepcopy
import json

import numpy as np
from scipy.optimize._numdiff import approx_derivative
from scipy.spatial.transform import Rotation


AXES = "xyz"
GROUPS = ("rot_B", "lever_B", "rot_P", "lever_P", "gyro_bias_B", "gyro_bias_P",
          "accel_bias_B", "accel_bias_P")
LABELS = tuple(f"{group}_{axis}" for group in GROUPS for axis in AXES) + ("host_B", "host_P")
UNITS = ("rad", "m", "rad", "m", "rad/s", "rad/s", "m/s^2", "m/s^2")
GUARD_NS = 4_000_000


def load(path):
    return json.loads(path.read_text())


def matrix(rotvec):
    return Rotation.from_rotvec(rotvec).as_matrix()


def vector(rotation):
    return Rotation.from_matrix(rotation).as_rotvec()


def calibration_model(path):
    nominal = load(path)
    a = load(path.parent / "A_rx_batch_fit_20261127_223600/result.json")
    b = load(path.parent / "B_rigid_fit_20261128_02/result.json")
    ca = np.array(a["information"]["covariance"])
    cb = np.array(b["covariance_including_A_bias_prior"])
    cross = np.array(b["cross_covariance_A_B"])
    joint = np.block([[ca, cross], [cross.T, cb]])
    mean = np.r_[a["parameters"], b["parameters"]]
    fixed = np.array(b["T_B_P_measured"])

    def to_mechanical(x):
        cp, lp = matrix(x[:3]), x[3:6]
        c_relative, l_relative = matrix(x[16:19]), x[19:22]
        cbase = fixed[:3, :3] @ cp @ c_relative.T
        lbase = fixed[:3, 3] + fixed[:3, :3] @ lp - cbase @ l_relative
        db = vector(cbase @ np.array(nominal["C_B_IB"]).T)
        dp = vector(cp @ np.array(nominal["C_P_IP"]).T)
        return np.r_[db, lbase, dp, lp, x[22:25], x[6:9], x[25:28], x[9:12], x[15]-x[28], x[15]]

    center = np.r_[np.zeros(3), nominal["l_B_m"], np.zeros(3), nominal["l_P_m"],
                   *[nominal["biases"][k] for k in GROUPS[4:]],
                   *[nominal["time_offsets_s"][k] for k in ("base_to_fk", "platform_to_fk")]]
    np.testing.assert_allclose(to_mechanical(mean), center, atol=2e-12, rtol=0)
    jac = approx_derivative(to_mechanical, mean, method="3-point")
    cov = jac @ joint @ jac.T
    base_indices = [0, 1, 2, 3, 4, 5, 24]
    np.testing.assert_allclose(cov[np.ix_(base_indices, base_indices)],
                               nominal["base_uncertainty"]["covariance"], atol=1e-10, rtol=1e-6)
    sigma = np.sqrt(np.diag(cov))
    eig = np.linalg.eigvalsh(joint / np.sqrt(np.outer(np.diag(joint), np.diag(joint))))
    if eig.min() < -1e-10 or not np.isfinite(sigma).all():
        raise ValueError("saved joint covariance is not positive semidefinite")
    brief = dict(center=dict(zip(LABELS, center.tolist())), sigma=dict(zip(LABELS, sigma.tolist())),
                 units=dict(zip(LABELS, (*np.repeat(UNITS, 3), "s", "s"))), covariance=cov.tolist(),
                 joint_correlation_min_eigenvalue=float(eig.min()),
                 rotation_error_definition="mechanical-frame left SO(3) error",
                 composition="T_B_P * T_P_IP * inv(T_IB_IP); fixed measured T_B_P",
                 stage_A=dict(rank=a["information"]["rank"], condition=a["information"]["condition_number"],
                              status=a["status"], metrics=a["metrics"], scope=a["information"]["covariance_scope"]),
                 stage_B=dict(rank=b["information"]["rank"], condition=b["information"]["condition_number"],
                              status=b["status"], metrics=b["metrics"], scope=b["base_composition"]["uncertainty_scope"]),
                 no_supported_covariance=["device sampling clock", "FK geometry and fixed-pose metrology",
                                           "between-session bias drift", "installation accuracy independent of fit"])
    return nominal, center, sigma, mean, joint, to_mechanical, brief


def perturb(nominal, delta):
    cal = deepcopy(nominal)
    for offset, side, key in ((0, "B", "C_B_IB"), (6, "P", "C_P_IP")):
        cal[key] = (matrix(delta[offset:offset+3]) @ np.array(cal[key])).tolist()
        cal[f"l_{side}_m"] = (np.array(cal[f"l_{side}_m"]) + delta[offset+3:offset+6]).tolist()
    for i, key in enumerate(GROUPS[4:]):
        cal["biases"][key] = (np.array(cal["biases"][key]) + delta[12+3*i:15+3*i]).tolist()
    return cal


def cases(path, draws, seed):
    nominal, center, sigma, mean, joint, transform, evidence = calibration_model(path)
    zero = np.zeros(len(LABELS))
    runs = [("nominal", "nominal", zero, False), ("timing_reference", "timing_reference", zero, True)]
    for index, label in enumerate(LABELS):
        for sign in (-1, 1):
            delta = np.zeros_like(zero)
            delta[index] = sign * sigma[index]
            runs.append((f"{label}_{sign:+d}sigma", "OAT", delta, index >= 24))
    rng = np.random.default_rng(seed)
    for i, fit in enumerate(rng.multivariate_normal(mean, joint, size=draws, method="eigh")):
        delta = transform(fit) - center
        runs.append((f"mc_{i:03d}", "MC", delta, True))
    result = []
    for name, kind, delta, shifted in runs:
        # The documented host offset is a fitted time-coordinate shift. This
        # separate diagnostic implements its signed inverse as a release delay
        # around a common buffer, never granting earlier-than-recorded access.
        wait = GUARD_NS - np.rint(1e9 * delta[24:]).astype(np.int64) if shifted else np.zeros(2, dtype=np.int64)
        if np.any(wait < 0):
            raise ValueError("draw exceeded common causal timing support")
        result.append(dict(name=name, kind=kind, reference="timing_reference" if shifted else "nominal",
                           delay_ns=tuple(map(int, wait)), delta=delta.tolist(), cal=perturb(nominal, delta)))
    return result, evidence
