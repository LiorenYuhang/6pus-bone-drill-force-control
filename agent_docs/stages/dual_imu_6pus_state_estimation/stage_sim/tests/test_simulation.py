"""Unit tests for Stage Sim digital simulation platform."""
import pytest
import numpy as np
from pathlib import Path
import sys

SIM_DIR = Path(__file__).resolve().parents[1]
if str(SIM_DIR) not in sys.path:
    sys.path.insert(0, str(SIM_DIR))

import bootstrap_sim
from sim_dynamics import SixPusDynamics
from sim_sensors import SensorSuite
from sim_controllers import (
    ForceAttitudeController,
    G21ReproductionController,
    DecoupledVibrationController
)

def test_dynamics_step_and_stroke_limits():
    """Verify physical integration and actuator stroke clamping."""
    dyn = SixPusDynamics(dt=0.001)
    dyn.reset()
    
    # Try commanding actuator beyond bounds (e.g. 0.100m)
    res = dyn.step(q_cmd=np.full(6, 0.100))
    
    # Physical actuator stroke must stay within stroke_max
    assert np.all(res["q"] <= dyn.stroke_max)
    assert np.all(res["q"] >= dyn.stroke_min)
    assert res["time"] == pytest.approx(0.001)

def test_dynamics_pusher_reaction_on_base():
    """Verify Newton's 3rd law reaction force pushing the base when platform moves."""
    dyn = SixPusDynamics(dt=0.001, hand_stiffness=0.0, hand_damping=0.0) # Free floating base
    dyn.reset()
    
    # Command rapid step in pushers
    for _ in range(50):
        res = dyn.step(q_cmd=np.full(6, 0.055))
        
    # As pushers push platform upwards (Z > 0), base must experience reaction force
    assert np.linalg.norm(res["F_reaction"]) > 0.0

def test_sensor_suite_sampling_rates_and_quantization():
    """Verify 200Hz IMU and 50Hz quantized encoder behavior."""
    sensors = SensorSuite(dt_sim=0.001, rate_imu_hz=200.0, rate_encoder_hz=50.0)
    
    imu_count = 0
    encoder_count = 0
    
    sim_state = {
        "a_B": np.zeros(3),
        "R_B": np.eye(3),
        "alpha_B": np.zeros(3),
        "omega_B": np.zeros(3),
        "a_P": np.zeros(3),
        "R_P": np.eye(3),
        "omega_P": np.zeros(3),
        "q": np.full(6, 0.050123) # non-quantized position
    }
    
    for k in range(100): # 100 ms of simulation
        t = k * 0.001
        packet = sensors.sample(t, sim_state)
        if packet["has_new_imu"]:
            imu_count += 1
            # Check IMU values finite and non-empty
            assert len(packet["imu"]["base"]["acc"]) == 3
            assert len(packet["imu"]["platform"]["gyro"]) == 3
        if packet["has_new_encoder"]:
            encoder_count += 1
            # Encoders must be integer steps and multiple of 25um
            steps = packet["encoder"]["steps"]
            assert np.all(np.equal(steps, np.round(steps)))
            
    # In 100ms: expected ~20 IMU samples (200Hz), ~4-5 encoder samples (50Hz)
    assert 18 <= imu_count <= 22
    assert 3 <= encoder_count <= 6

def test_force_attitude_controller_baseline():
    """Verify original Force attitude controller operates without translation."""
    ctrl = ForceAttitudeController()
    
    q_b = [0, 0, 0, 1]
    q_p = [0, 0, 0, 1]
    
    # First step captures baseline
    q_out = ctrl.update(q_b, q_p, dt=0.02)
    assert len(q_out) == 6
    np.testing.assert_allclose(q_out, np.full(6, 0.050), atol=1e-4)

def test_decoupled_vibration_controller_single_axis():
    """Verify single-axis active vibration controller confines motion to selected axis."""
    # Active axis = 1 (Y axis only)
    ctrl = DecoupledVibrationController(active_axes=(1,))
    
    q_b = [0, 0, 0, 1]
    q_p = [0, 0, 0, 1]
    a_base = [1.0, 2.0, 0.5] # disturbance on all 3 axes
    a_plat = [0.1, 0.2, 0.05]
    steps = [1000]*6
    
    for _ in range(50):
        q_target, p_off, v_trans = ctrl.update_vibration(q_b, q_p, a_base, a_plat, steps, dt=0.02)
        
    # Offset on X and Z must be strictly 0.0
    assert p_off[0] == pytest.approx(0.0)
    assert p_off[2] == pytest.approx(0.0)
    # Offset on Y must be active
    assert abs(p_off[1]) > 0.0
