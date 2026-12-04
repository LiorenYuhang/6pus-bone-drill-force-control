"""Regressions for the quantization-boundary scheduling fix."""
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

from motion_weighted import MotionWeightedEndpoint
from refined import QualifiedMotion, resolved_axis


def test_exact_two_counts_do_not_resolve_motion():
    step = 25e-6
    for origin in (.049, .050, .051):
        for offset in range(-14, 15):
            for span in (1, 2, 3):
                values = origin + step * (offset + np.array([0., 1., span, span]))
                axis = SimpleNamespace(samples=list(zip((0., .02, .04, .06), values)),
                                       floor=step/np.sqrt(12.))
                assert resolved_axis(axis) == (span > 2)


def test_only_resolved_anchor_allows_additional_inertial_gain():
    estimator = object.__new__(QualifiedMotion)
    estimator.settings = SimpleNamespace(accel_weight=.35)
    inputs = np.zeros((6, 3))
    with patch.object(MotionWeightedEndpoint, 'inputs', return_value=(inputs, None, .8)):
        estimator.anchor = {'resolved_motion': False}
        assert estimator.inputs(0)[2] == .35
        estimator.anchor = {'resolved_motion': True}
        assert estimator.inputs(0)[2] == .8
