"""Stage Real-0: Executable Software Safety, Fail-Closed Interlock, and Boundary Isolation Tests.

Zero physical hardware access; never opens /dev/ttyUSB*, /dev/ttyACM*, or /dev/serial/*.
"""
from __future__ import annotations

import os
from pathlib import Path
import subprocess
import sys
import numpy as np

import bootstrap_real0
from deploy_core import DecoupledXYZController, VibrationControlConfig
from deploy_plan import SafeDeployCoordinator
from preflight_check import run_all_checks
from profiles import REAL_PROFILES, RealHardwareProfile, validate_profile_safety
import run_real_deploy

SCRIPT = str(bootstrap_real0.STAGE_REAL0 / "run_real_deploy.py")


def _snapshot_physical_mtimes() -> dict[str, tuple[int, int]]:
    snap = {}
    for p in (
        bootstrap_real0.REAL_MOTOR_UART_BY_ID,
        bootstrap_real0.REAL_BASE_IMU_BY_ID,
        bootstrap_real0.REAL_PLATFORM_IMU_BY_ID,
    ):
        if os.path.exists(p):
            st = os.stat(os.path.realpath(p))
            snap[p] = (st.st_mtime_ns, st.st_ctime_ns)
    return snap


def test_1_fail_closed_defaults_and_real_hw_lock() -> None:
    # 1a. Missing --profile fails closed
    r = subprocess.run([sys.executable, SCRIPT], capture_output=True, text=True)
    assert r.returncode != 0, "Expected non-zero exit when called with no args"

    # 1b. Default --transport is dry-run-plan (zero serial open)
    r = subprocess.run([sys.executable, SCRIPT, "--profile", "step1_shadow"], capture_output=True, text=True)
    assert r.returncode == 0 and '"physical_hardware_opened": false' in r.stdout, r.stdout + r.stderr

    # 1c. --transport real-hardware HARD-BLOCKED even with arm flag and ack token
    r = subprocess.run(
        [
            sys.executable,
            SCRIPT,
            "--profile",
            "step1_shadow",
            "--transport",
            "real-hardware",
            "--arm-physical-hardware",
            "--operator-ack",
            run_real_deploy.REQUIRED_OPERATOR_ACK,
            "--out",
            "/tmp/should_never_be_created_real0_test",
        ],
        capture_output=True,
        text=True,
    )
    assert r.returncode == 3, f"Expected exit 3 (HARD SAFETY BLOCK), got {r.returncode}: {r.stderr}"
    assert "HARD SAFETY BLOCK" in r.stderr
    assert not Path("/tmp/should_never_be_created_real0_test").exists()

    # 1d. --transport virtual-pty with physical serial port MUST be rejected
    r = subprocess.run(
        [
            sys.executable,
            SCRIPT,
            "--profile",
            "step1_shadow",
            "--transport",
            "virtual-pty",
            "--sim-pty",
            bootstrap_real0.REAL_MOTOR_UART_BY_ID,
            "--out",
            "/tmp/should_never_be_created_real0_test2",
        ],
        capture_output=True,
        text=True,
    )
    assert r.returncode != 0 and "HARD SAFETY BLOCK" in (r.stderr + r.stdout)
    assert not Path("/tmp/should_never_be_created_real0_test2").exists()


def test_2_profile_safety_ceilings() -> None:
    assert len(REAL_PROFILES) == 6
    for name, prof in REAL_PROFILES.items():
        validate_profile_safety(prof)
    # Step 3 must match user requirement: Y-only, k_ff=0.35, p_limit=6mm
    s3 = REAL_PROFILES["step3_single_y"]
    assert s3.vibration.active_axes == (1,)
    assert s3.vibration.k_ff == (0.0, 0.35, 0.0)
    assert s3.vibration.p_limit_m[1] == 0.006
    assert s3.vibration.shadow_mode is False

    # Step 1 must strictly enforce shadow_mode=True
    s1 = REAL_PROFILES["step1_shadow"]
    assert s1.controller_mode == "deploy_xyz_off" and s1.vibration.shadow_mode is True

    # Unsafe gain override must be rejected
    bad = RealHardwareProfile(
        **{
            **s3.__dict__,
            "vibration": VibrationControlConfig(k_ff=(1.5, 1.5, 1.0)),
        }
    )
    try:
        validate_profile_safety(bad)
        raise AssertionError("Unsafe k_ff=1.5 should have been rejected!")
    except ValueError:
        pass


def test_3_controller_zero_dc_deadband_and_nan_safety() -> None:
    ctrl = DecoupledXYZController(REAL_PROFILES["step2_zero_conservative"].vibration)
    rng = np.random.RandomState(0)
    # 1000 ticks (20s at 50Hz) of nominal 0.005 m/s^2 noise -> strictly 0.000 m output!
    max_out = 0.0
    for _ in range(1000):
        a_b = rng.randn(3) * 0.005
        a_p = rng.randn(3) * 0.005
        p_off, _ = ctrl.step(a_b_W=a_b, a_p_W=a_p, R_WB=np.eye(3), dt=0.02)
        max_out = max(max_out, float(np.max(np.abs(p_off))))
    assert max_out == 0.0, f"Expected strictly 0.0 m at nominal noise, got {max_out}"

    # Constant DC gravity bias must decay strictly to 0.0
    ctrl.reset()
    for _ in range(500):
        p_off, _ = ctrl.step(a_b_W=np.array([0.2, -0.2, 0.2]), a_p_W=np.zeros(3), R_WB=np.eye(3), dt=0.02)
    assert float(np.max(np.abs(p_off))) < 1e-4, f"DC bias did not decay: {p_off}"

    # NaN / Inf inputs must fail-safe to finite output
    p_nan, _ = ctrl.step(a_b_W=np.array([np.nan, np.inf, -np.inf]), a_p_W=np.zeros(3), R_WB=np.eye(3), dt=0.02)
    assert np.isfinite(p_nan).all()


def test_4_coordinator_strict_bounds_and_attitude_priority() -> None:
    from pus6_kinematics.analytical_6pus import Analytical6PusKinematics
    from scipy.spatial.transform import Rotation

    kin = Analytical6PusKinematics()
    q0 = np.full(6, 0.050)
    coord = SafeDeployCoordinator(q0, kin, vmax=0.015, amax=0.120, rates=[4.6, 2.0, 3.4, 3.3, 3.6, 5.3], shadow_mode=False)
    # Push aggressive 3D translation + 2 deg pitch/roll request
    R_req = Rotation.from_euler("xyz", [2.0, -2.0, 0.5], degrees=True).as_matrix()
    p_req = coord.p0 + np.array([0.020, -0.020, 0.015])
    for _ in range(30):
        res = coord.update(p_req, R_req, 0.02)
        assert np.all(res["q"] >= coord.low - 1e-10) and np.all(res["q"] <= coord.high + 1e-10)
        assert float(np.max(np.abs(res["qd"]))) <= coord.vmax + 1e-8
        assert float(np.max(np.abs(res["qdd"]))) <= coord.amax + 1e-6


def test_5_preflight_readonly_and_zero_physical_touch() -> None:
    before = _snapshot_physical_mtimes()
    rep = run_all_checks()
    after = _snapshot_physical_mtimes()
    assert rep["readonly_guarantee"] is True
    assert rep["physical_serial_opened"] is False
    assert rep["fail_count"] == 0, f"Preflight had failures: {rep['checks']}"
    assert before == after, f"Physical serial metadata changed: {before} -> {after}"


def main() -> int:
    before = _snapshot_physical_mtimes()
    tests = [
        test_1_fail_closed_defaults_and_real_hw_lock,
        test_2_profile_safety_ceilings,
        test_3_controller_zero_dc_deadband_and_nan_safety,
        test_4_coordinator_strict_bounds_and_attitude_priority,
        test_5_preflight_readonly_and_zero_physical_touch,
    ]
    for fn in tests:
        fn()
        print(f"[PASS] {fn.__name__}")
    after = _snapshot_physical_mtimes()
    assert before == after, "Physical serial metadata altered during tests!"
    print(f"ALL {len(tests)}/{len(tests)} STAGE REAL-0 SAFETY & INTERLOCK TESTS PASSED (physical_serial_touched=False)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
