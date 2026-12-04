"""Numerical guards for the offline Force reference seam."""
from types import SimpleNamespace

import numpy as np
from scipy.spatial.transform import Rotation

from metrics import recover
from task_control import Gains, TaskReference, project_to_stroke


def test_zero_augmentation_and_rotating_base_velocity():
    base = Rotation.from_euler('xyz', [.05, -.13, .21])
    platform = Rotation.from_rotvec([.02, .06, .07])
    position, velocity = np.array([.01, -.004, .132]), np.array([.01, .02, .003])
    base_rate, platform_rate = np.array([0., 0., .2]), np.array([.01, .13, .35])
    original = np.r_[position, [.01, -.05, .23]]
    outer = TaskReference(Gains(0., 0., 0.), base.apply(position), platform, .02)
    pose, error, rate = outer.propose(original, base, platform, position, velocity, base_rate, platform_rate)
    np.testing.assert_allclose(pose, original, atol=1e-14)
    np.testing.assert_allclose(error, 0., atol=1e-14)
    np.testing.assert_allclose(rate[:3], base.apply(velocity + np.cross(base_rate, position)))


def test_stroke_projection_uses_common_cartesian_scale():
    identity_ik = SimpleNamespace(inverse_kinematics=lambda pose: np.asarray(pose))
    pose, target, scale = project_to_stroke(identity_ik, np.zeros(6), np.array([2., 0., 0., 0., 0., 0.]),
                                            np.zeros(6), -np.ones(6), np.ones(6))
    assert scale == .5
    np.testing.assert_array_equal(pose, target)
    assert target[0] == 1.


def test_recovery_requires_dwell_in_all_three_channels():
    t = 10. + np.arange(151)*.02
    okay = np.zeros((len(t), 3))
    speed = okay.copy()
    speed[:20, 0] = 4.
    np.testing.assert_allclose(recover(t, okay, okay, speed), .4)
    speed[::20, 0] = 4.
    assert recover(t, okay, okay, speed) is None
