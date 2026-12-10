"""Offline pose-only refinements. Baseline estimators and Force remain separate."""
from dataclasses import dataclass, replace

import numpy as np

from candidate import CandidateSettings, ClosureFusion, EndpointFit
from fast_line import FastCausalLine
from filter51 import DualGyro51, Settings51
from motion_weighted import MotionWeightedEndpoint


class BlendedEndpoint(EndpointFit):
    """Blend correlated fits as alternative local models as motion resolves."""

    def at(self, t):
        quadratic = super().at(t)
        if quadratic is None or len(self.samples) < 4:
            return quadratic
        motion_steps = np.ptp([v for _, v in list(self.samples)[-4:]]) / self.floor / np.sqrt(12)
        weight = np.clip((motion_steps - 2.) / 4., 0., 1.)
        if weight >= 1.:
            return quadratic
        line = FastCausalLine.at(self, t)
        if weight <= 0.:
            return line
        a, b = np.asarray(line[:2]), np.asarray(quadratic[:2])
        mean = a + weight * (b - a)
        cov = ((1. - weight) * line[2] * line[3] + weight * quadratic[2] * quadratic[3]
               + weight * (1. - weight) * np.outer(b - a, b - a))
        span = max(line[5], quadratic[5])
        return mean[0], mean[1], cov, 1., line[4], span


def resolved_axis(axis):
    if len(axis.samples) < 4:
        return False
    values = np.asarray([value for _, value in list(axis.samples)[-4:]])
    threshold = 2. * axis.floor * np.sqrt(12.)
    # Absolute slider coordinates are assembled before subtraction.
    rounding = 4. * np.spacing(np.max(np.abs(values)))
    return bool(np.ptp(values) > threshold + rounding)


class LatticeEndpoint(EndpointFit):
    """Keep a mathematically exact two-count excursion on the linear path."""
    def at(self, t):
        return super().at(t) if resolved_axis(self) else FastCausalLine.at(self, t)


class GeometryView:
    def __init__(self, geometry):
        self.geometry = geometry

    def __getattr__(self, name):
        return getattr(self.geometry, name)


class QualifiedGeometry(GeometryView):
    """Freeze the motion evidence alongside the specific available FK anchor."""

    def ingest(self, row, origin):
        anchor = self.geometry.ingest(row, origin)
        if anchor is None:
            return None
        return dict(anchor, resolved_motion=any(resolved_axis(axis) for axis in self.axes))


class TimingGeometry(GeometryView):
    """Add a joint-space timing-error budget to the pose block after the fit."""

    def ingest(self, row, origin):
        anchor = self.geometry.ingest(row, origin)
        if anchor is None:
            return None
        qd = anchor['qd']
        J, _ = self.baseline.compute_constraint_jacobian(anchor['q'], self.guess)
        D = np.linalg.solve(J, np.eye(6))
        # The common age term models a cycle-wide displacement; the independent
        # term grows with each axis's causal extrapolation distance.
        sigma_axis = np.hypot(.002, .2e-3 * anchor['axis_age_ms'])
        axis = D * (sigma_axis * qd)
        common = .003 * (D @ qd)
        cov = anchor['covariance'].copy()
        cov[:6, :6] += axis @ axis.T + np.outer(common, common)
        return dict(anchor, covariance=cov)


class AgreementMotion(MotionWeightedEndpoint):
    """Reduce additional inertial reliance when held FK and gyro rates disagree."""

    def inputs(self, now):
        u, lever, gain = super().inputs(now)
        base = self.settings.accel_weight
        if not gain > base or self.rotation is None:
            return u, lever, gain
        error = self.anchor['omega'] - (self.rotation @ u[1] - u[0])
        fraction = np.clip((np.rad2deg(np.linalg.norm(error)) - 12.) / 28., 0., 1.)
        agreement = 1. - fraction**2 * (3. - 2.*fraction)
        return u, lever, base + (gain - base) * agreement


class QualifiedMotion(MotionWeightedEndpoint):
    """Use extra acceleration only with resolved encoder travel in the anchor."""

    def inputs(self, now):
        u, lever, gain = super().inputs(now)
        if gain > self.settings.accel_weight and not self.anchor['resolved_motion']:
            gain = self.settings.accel_weight
        return u, lever, gain


@dataclass(frozen=True)
class Option:
    blend: bool = False
    timing: bool = False
    force_high: float = .8
    agreement: bool = False
    lattice: bool = False
    qualified_gain: bool = False


DEVELOP_OPTIONS = {
    'F_blend': Option(blend=True),
    'F_timing': Option(timing=True),
    'F_both': Option(blend=True, timing=True),
}

INERTIAL_OPTIONS = {
    'G_physical': Option(force_high=1.),
    'G_agreement': Option(force_high=1., agreement=True),
}
LATTICE = Option(lattice=True)
QUALIFIED = Option(qualified_gain=True)


def model_for(name, cal, geo, option=None):
    if name == 'A':
        return DualGyro51(cal, geo, Settings51())
    base = CandidateSettings(joint_velocity=False)
    if name == 'B':
        return ClosureFusion(cal, geo, base)
    if name == 'B_linear':
        model = ClosureFusion(cal, geo, base)
        model.geometry.axes = [FastCausalLine(.082) for _ in range(6)]
        return model
    if name == 'B_no_adapt':
        return ClosureFusion(cal, geo, replace(base, adaptive=False))

    base = replace(base, adaptive=False, lever_arms=name != 'E_no_levers',
                   accel_bias=name not in ('E_no_bias', 'E_no_force'))
    if name == 'E_no_force':
        return ClosureFusion(cal, geo, replace(base, accel_weight=0.))
    high = base.accel_weight if name == 'E_fixed_gain' else (option.force_high if option else .8)
    cls = MotionWeightedEndpoint
    if option and option.agreement:
        cls = AgreementMotion
    if option and option.qualified_gain:
        cls = QualifiedMotion
    model = cls(cal, geo, base, high_gain=high)
    if name == 'E_pose_plus_rate':
        model.settings = replace(model.settings, joint_velocity=True)
    if option and option.blend:
        model.geometry.axes = [BlendedEndpoint(.082) for _ in range(6)]
    if option and option.lattice:
        model.geometry.axes = [LatticeEndpoint(.082) for _ in range(6)]
    if option and option.qualified_gain:
        model.geometry = QualifiedGeometry(model.geometry)
    if option and option.timing:
        model.geometry = TimingGeometry(model.geometry)
    return model


BASELINES = ('A', 'B', 'E')
ABLATIONS = ('B_linear', 'B_no_adapt', 'E_fixed_gain', 'E_no_levers',
             'E_no_bias', 'E_no_force', 'E_pose_plus_rate')
