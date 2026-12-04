"""Replay the exact A08.3 failed joint reference without opening hardware."""
import json
from pathlib import Path
import sys

import numpy as np
from scipy.spatial.transform import Rotation
import pytest

STAGES = Path(__file__).resolve().parents[1]
ROOT = STAGES.parents[2]
sys.path[:0] = [str(STAGES/"stage_real0"), str(STAGES/"stage_real1")]
import bootstrap_real0
from deploy_plan import SafeDeployCoordinator
from fixed_shadow_plan import FixedShadowPlan
from g2_stop import CommonPathStop
from pus6_force_control.z_position_motion import raw_steps_to_slider_m
from pus6_kinematics import Analytical6PusKinematics
from step1_shadow_plan import Real1Step1ShadowPlan

RUN = ROOT/"results/dual_imu_6pus_state_estimation/ccsv_a083_live_20261203_093258_645600023/force/control"


def test_recorded_nonzero_coast_and_fixed_reference():
    cfg = json.loads((RUN/"motion_parent_configuration.json").read_text())["plan"]
    fault = json.loads((RUN/"parent_fault.json").read_text())["target_request"]
    last = json.loads((RUN/"parent_reference_details.jsonl").read_text().splitlines()[-1])
    previous = last["attitude"]["governor_diagnostics"]
    kin = Analytical6PusKinematics()
    rates = json.loads((STAGES/"stage_g21/execution_model.json").read_text())["rates_per_s"]
    xyz_rpy = np.asarray(fault["requested_pose_m_rad"])
    target_rotation = Rotation.from_euler("xyz", xyz_rpy[3:]).as_matrix()
    dt = (fault["ns"]-last["target_request"]["ns"])*1e-9

    for fixed in (False, True):
        def q(steps):
            return raw_steps_to_slider_m(steps, kin.geometry_config)
        governor = SafeDeployCoordinator(q(cfg["initial_steps"]), kin, .015, .12, rates=rates, shadow_mode=True)
        governor.fixed_shadow_translation = fixed
        governor.low, governor.high = q(cfg["target_min_steps"]), q(cfg["target_max_steps"])
        prior_pose = np.asarray(previous["accepted_pose_m_rad"])
        governor.p = prior_pose[:3].copy()
        governor.R = Rotation.from_euler("xyz", prior_pose[3:]).as_matrix()
        governor.q = np.asarray(previous["accepted_q_m"])
        governor.v = np.asarray(last["attitude"]["reference_velocity_m_s"])
        old_q, old_v = governor.q.copy(), governor.v.copy()
        lo, hi, _ = governor._bounds(dt)
        result = governor.update(xyz_rpy[:3],target_rotation,dt)
        pose = result["coordinated_pose"]
        if fixed:
            np.testing.assert_array_equal(pose[:3],governor.p0)
            np.testing.assert_allclose(result["q"], governor.ik(governor.p0,governor.R),rtol=0,atol=1e-12)
            assert governor._is_strictly_feasible(result["q"],old_q,old_v,dt,lo,hi)[0]
            stopped = CommonPathStop(governor).update(dt)
            np.testing.assert_array_equal(stopped["coordinated_pose"][:3],governor.p0)
        else:
            assert np.max(np.abs(pose[:3]-governor.p0)) == pytest.approx(1.11114112e-7,rel=.01)


def test_real_nonzero_reference_still_trips(monkeypatch):
    plan = FixedShadowPlan.__new__(FixedShadowPlan)
    plan.initial_pose = np.zeros(6)
    plan.target_request = {"ns": 1}
    plan.control_diagnostics = {}
    pose = np.array([1e-7,0,0,0,0,0])
    monkeypatch.setattr(Real1Step1ShadowPlan.__mro__[1], "target", lambda *a: (pose,np.ones(6)))
    for phase in ("initial_hold","stabilize","runout","final_hold"):
        with pytest.raises(RuntimeError, match="HARD SHADOW VIOLATION"):
            plan.target(phase,0.)
