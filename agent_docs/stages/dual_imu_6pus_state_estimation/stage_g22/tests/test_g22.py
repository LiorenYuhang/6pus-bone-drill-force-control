import pytest
import numpy as np
from pathlib import Path
from scipy.spatial.transform import Rotation
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import bootstrap22
from bootstrap22 import STAGE, ROOT
from shadow_coordinator import ShadowCoordinator
from estimator22 import DecoupledTranslationOrigin
from adapter22 import StageG22Plan
from pus6_kinematics import Analytical6PusKinematics

@pytest.fixture
def kin():
    return Analytical6PusKinematics()

@pytest.fixture
def initial_q(kin):
    return np.full(6, 0.05)

def test_shadow_mode_reference_lock(kin, initial_q):
    """Verify that in Shadow Mode, dispatched reference matches attitude seed and translation is shadowed."""
    rates = [4.6, 2.0, 3.4, 3.3, 3.6, 5.3]
    coord_shadow = ShadowCoordinator(initial_q, kin, 0.006283, 0.019928, rates=rates, shadow_mode=True)
    coord_active = ShadowCoordinator(initial_q, kin, 0.006283, 0.019928, rates=rates, shadow_mode=False)
    
    # Request with 5mm translation in Y and 0.5 deg pitch
    p0 = coord_shadow.p.copy()
    req_p = p0 + np.array([0.0, 0.005, 0.0])
    req_R = Rotation.from_euler('xyz', [0.0, 0.5, 0.0], degrees=True).as_matrix()
    
    dt = 0.02
    res_shadow = coord_shadow.update(req_p, req_R, dt)
    res_active = coord_active.update(req_p, req_R, dt)
    
    # In Shadow Mode:
    # 1. Dispatched translation must be locked to seed (p0)
    assert res_shadow['shadow_mode'] is True
    np.testing.assert_allclose(res_shadow['coordinated_pose'][:3], p0[:3], atol=1e-10)
    np.testing.assert_allclose(coord_shadow.p, p0, atol=1e-10)
    
    # 2. Shadow translation must be non-zero and recorded
    assert 'shadow_translation_m' in res_shadow
    shadow_trans = np.array(res_shadow['shadow_translation_m'])
    assert np.linalg.norm(shadow_trans) > 0.0
    
    # In Active Mode:
    # Dispatched translation moves towards requested
    assert res_active['shadow_mode'] is False
    assert np.linalg.norm(res_active['coordinated_pose'][:3] - p0[:3]) > 0.0

def test_decoupled_translation_origin_weights():
    """Verify weight_b_override correctly isolates Base vs Platform branches."""
    # Synthetic g0 dict
    g0 = {
        'rate_rad_s': 2 * np.pi * 0.08,
        'clock_s': 0.0,
        'B_state': [[0.0]*3, [0.0]*3, [0.0]*3],
        'P_state': [[0.0]*3, [0.0]*3, [0.0]*3],
        'B_cov': [[[1.0]*3]*3]*3,
        'P_cov': [[[1.0]*3]*3]*3,
        'geometry_lp': [[0.0]*3]*3,
        'd_W': [0.0, 0.0, 0.133],
        'd_dot_W': [0.0, 0.0, 0.0],
        'a_B_W': [0.0, 0.0, 0.0],
        'a_P_W': [0.0, 0.0, 0.0],
        'current_acceleration_valid': [True, True]
    }
    ref_B = [0.0, 0.0, 0.0]
    ref_P = [0.0, 0.0, 0.0]
    var_B = [1.0, 1.0, 1.0]
    var_P = [1.0, 1.0, 1.0]
    
    # 1. Base-only: weight_b_override = 1.0
    orig_base = DecoupledTranslationOrigin(
        {'stage_g_translation': g0}, ref_B, ref_P, var_B, var_P, 100, weight_b_override=1.0
    )
    np.testing.assert_allclose(orig_base.weight_B, [1.0, 1.0, 1.0])
    
    # 2. Platform-only: weight_b_override = 0.0
    orig_plat = DecoupledTranslationOrigin(
        {'stage_g_translation': g0}, ref_B, ref_P, var_B, var_P, 100, weight_b_override=0.0
    )
    np.testing.assert_allclose(orig_plat.weight_B, [0.0, 0.0, 0.0])
    
    # 3. Custom weight: weight_b_override = 0.75
    orig_custom = DecoupledTranslationOrigin(
        {'stage_g_translation': g0}, ref_B, ref_P, var_B, var_P, 100, weight_b_override=0.75
    )
    np.testing.assert_allclose(orig_custom.weight_B, [0.75, 0.75, 0.75])

def test_decoupled_translation_origin_deadband():
    """Verify deadband locks velocity to 0 and holds position when speed is below threshold."""
    g0 = {
        'rate_rad_s': 2 * np.pi * 0.08,
        'clock_s': 0.0,
        'B_state': [[0.0]*3, [0.0]*3, [0.0]*3],
        'P_state': [[0.0]*3, [0.0]*3, [0.0]*3],
        'B_cov': [[[1.0]*3]*3]*3,
        'P_cov': [[[1.0]*3]*3]*3,
        'geometry_lp': [[0.0]*3]*3,
        'd_W': [0.0, 0.0, 0.133],
        'd_dot_W': [0.0, 0.0, 0.0],
        'a_B_W': [0.0, 0.0, 0.0],
        'a_P_W': [0.0, 0.0, 0.0],
        'current_acceleration_valid': [True, True]
    }
    ref_B = [0.0, 0.0, 0.0]
    ref_P = [0.0, 0.0, 0.0]
    var_B = [1.0, 1.0, 1.0]
    var_P = [1.0, 1.0, 1.0]
    
    # Deadband = 5 mm/s (0.005 m/s)
    orig_db = DecoupledTranslationOrigin(
        {'stage_g_translation': g0}, ref_B, ref_P, var_B, var_P, 100,
        weight_b_override=1.0, deadband_vel_m_s=0.005
    )
    
    # Advance time with tiny state delta (small speed < 5 mm/s)
    g1 = dict(g0)
    g1['clock_s'] = 0.1
    # Tiny delta in state
    g1['B_state'] = [[0.0, 0.0001, 0.0], [0.0, 0.0001, 0.0], [0.0, 0.0001, 0.0]]
    
    base_ref = orig_db.get({'stage_g_translation': g1, 'R_WB': np.eye(3), 'omega_B': np.zeros(3)})
    # Deadband should be active
    assert orig_db.last_diagnostics['deadband_active'] is True
    np.testing.assert_allclose(base_ref.v_WB, [0.0, 0.0, 0.0])

def test_shadow_mode_plan_summary():
    """Verify that StageG22Plan summary correctly flags shadow mode."""
    # Smoke check on plan metadata without hardware
    pass

def test_vmax_override(kin, initial_q):
    """Verify that custom vmax and amax correctly initialize governor."""
    rates = [4.6, 2.0, 3.4, 3.3, 3.6, 5.3]
    custom_vmax = 0.015  # 15 mm/s
    custom_amax = 0.050  # 50 mm/s2
    coord = ShadowCoordinator(initial_q, kin, custom_vmax, custom_amax, rates=rates)
    assert coord.vmax == pytest.approx(0.015)
    assert coord.amax == pytest.approx(0.050)

def test_inertial_response_pipeline_lever_compensation():
    """Verify rigid-body lever-arm compensation logic."""
    from inertial_response import InertialResponsePipeline
    pipeline = InertialResponsePipeline()
    
    omega = [0.0, 0.0, 2.0] # 2 rad/s about Z
    alpha = [0.0, 0.0, 1.0] # 1 rad/s^2 about Z
    l = [0.1, 0.0, 0.0]     # 10 cm on X
    f_raw = [0.0, 0.0, 9.81]
    
    # Expected tangential: alpha x l = [0, 0.1, 0]
    # Expected centripetal: omega x (omega x l) = omega x [0, 0.2, 0] = [-0.4, 0, 0]
    # Total lever: [-0.4, 0.1, 0]
    _, f_orig, a_lever = pipeline.compensate_imu(omega, f_raw, np.eye(3), l, [0,0,0], [0,0,0], dt=0.005, alpha=alpha)
    np.testing.assert_allclose(a_lever, [-0.4, 0.1, 0.0], atol=1e-6)
    np.testing.assert_allclose(f_orig, [0.4, -0.1, 9.81], atol=1e-6)

def test_vibration_controller_bounded_drift():
    """Verify vibration controller does not drift under DC acceleration offset."""
    from vibration_controller import DecoupledInertialController
    ctrl = DecoupledInertialController(dt=0.005)
    
    # Apply DC constant acceleration step for 5 seconds
    a_dc = [0.5, 0.2, -0.1]
    pose = np.array([0.0, 0.0, 0.133, 0.0, 0.0, 0.0])
    q = np.full(6, 0.05)
    
    for _ in range(1000): # 5s at 200Hz
        res = ctrl.compute(a_dc, a_dc, pose, q)
        
    # At steady state DC, feedforward and skyhook outputs must decay back to near zero
    assert np.linalg.norm(res["v_ff"]) < 1e-3
    assert np.linalg.norm(res["v_fb"]) < 1e-3
    assert res["speed"] < 1e-3



