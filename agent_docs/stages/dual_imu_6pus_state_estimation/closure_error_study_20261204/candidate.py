"""Causal encoder endpoint alignment and joint pose/twist fusion, offline only."""
from dataclasses import dataclass

import numpy as np
from scipy.spatial.transform import Rotation

from feedback import DualGyro
from fast_line import FastCausalLine
from filter51 import BA, I, POS, ROT, VEL, DualGyro51, Settings51, jl, residual


class EndpointFit(FastCausalLine):
    """Use a short, regularized quadratic on moving axes with dense recent data."""

    def at(self, t):
        line = super().at(t)
        if line is None or len(self.samples) < 4:
            return line
        stamps, values = np.asarray(self.samples).T[:, -4:]
        dt = stamps-t
        if dt[-1] < -.025 or np.max(np.diff(stamps)) > .045:
            return line
        if np.ptp(values) <= 2*self.floor*np.sqrt(12):
            return line
        unit = .04
        x = dt/unit
        X = np.column_stack((np.ones(x.size), x, x*x/2))
        # Shrink weakly excited curvature. Coefficients are in metres.
        precision = np.diag([0., 0., (self.floor/.00012)**2])
        normal = X.T@X + precision
        inv = np.linalg.solve(normal, np.eye(3))
        fit = inv@X.T@values
        err = values-X@fit
        variance = max(self.floor**2, np.mean(err**2)*2)
        adjust = np.diag([1., 1/unit])
        C = adjust@inv[:2,:2]@adjust
        # Include extrapolation/model disagreement without treating the same
        # asynchronous scan time as a second independent noise term.
        C[0,0] += (.20*(fit[0]-line[0]))**2/variance
        return fit[0], fit[1]/unit, C, variance, stamps[-1], stamps[-1]-stamps[0]


@dataclass(frozen=True)
class CandidateSettings(Settings51):
    endpoint: bool = True
    joint_velocity: bool = True
    adaptive: bool = True


class ClosureFusion(DualGyro51):
    """Keep fixed FK uncertainty, with covariance for shared position/rate noise."""

    def __init__(self, calibration, geometry, settings=CandidateSettings()):
        super().__init__(calibration, geometry, settings)
        if settings.endpoint:
            self.geometry.axes = [EndpointFit(.082) for _ in range(6)]

    def joint(self, now, cycle, steps, rx, faults):
        self._propagate(now)
        predicted = self.rotation
        DualGyro.joint(self, now, cycle, steps, rx, faults)
        if self.rotation is None:
            self.anchor_info = None
            return
        anchor = self.anchor
        J, _ = self.geometry.baseline.compute_constraint_jacobian(anchor['q'], self.geometry.guess)
        D = np.linalg.solve(J, np.eye(6))
        fixed = self.settings.fixed_fk_steps
        if predicted is None:
            self.initialize_error_state()
            self.p, self.v = anchor['p'].copy(), anchor['v'].copy()
            if fixed:
                indices = [0, 1, 2, 6, 7, 8]
                C = self.P[12:,12:].copy()
                self.P[np.ix_(indices, indices)] += D@C@D.T
                self.P[indices,12:] = -D@C
                self.P[12:,indices] = self.P[indices,12:].T
            self.anchor_info = dict(jump=None)
            return

        angle, T = residual(predicted, self.rotation)
        d = np.r_[anchor['p']-self.p, angle]
        state_indices = [0, 1, 2, 6, 7, 8]
        anchor_indices = list(range(6))
        if self.settings.joint_velocity:
            d = np.r_[d, anchor['v']-self.v]
            state_indices += [3, 4, 5]
            anchor_indices += [6, 7, 8]

        H = np.eye(len(self.P))[state_indices]
        H[3:6,ROT] = T
        L = np.eye(len(d))
        L[3:6,3:6] = np.linalg.solve(jl(angle), I)
        if fixed:
            H[:6,12:] = L[:6,:6]@D
        floor = np.r_[np.full(3,.00017), np.deg2rad([.12,.12,.60]), np.full(3,.004)]
        V = anchor['covariance'][np.ix_(anchor_indices, anchor_indices)].copy()
        V += np.diag(floor[:len(d)]**2)
        if self.settings.adaptive:
            b, p = (self.gyros[s][1] for s in ('B','P'))
            rate_error = anchor['omega'] - (predicted@p-b)
            # A rate mismatch alone cannot assign fault to FK or IMU. Use it
            # to reduce the influence of a rapidly changing encoder endpoint.
            rate_threshold = np.deg2rad(18.)
            scale = np.clip(np.linalg.norm(rate_error)/rate_threshold, 1., 3.)
            V *= scale**2
        else:
            scale = 1.
        V = L@V@L.T
        PH = self.P@H.T
        K = np.linalg.solve(H@PH+V, PH.T).T
        if fixed:
            K[12:] = 0.
        if not self.settings.accel_bias:
            K[BA] = 0.
        dx = K@d
        A = np.eye(len(self.P))-K@H
        self.P = A@self.P@A.T+K@V@K.T
        self.p += dx[POS]
        self.v += dx[VEL]
        self.rotation = Rotation.from_rotvec(dx[ROT]).as_matrix()@predicted
        self.ba += dx[BA]
        reset = np.eye(len(self.P))
        reset[ROT,ROT] = jl(dx[ROT])
        self.P = reset@self.P@reset.T
        self.P = (self.P+self.P.T)/2
        self.anchor_info = dict(jump=dx[ROT], innovation=d, noise_scale=scale)
