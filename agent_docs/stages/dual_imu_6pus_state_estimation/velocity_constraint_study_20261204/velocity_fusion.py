"""Endpoint pose fusion with conditional information from encoder rate."""
from dataclasses import dataclass, replace

import numpy as np
from scipy.spatial.transform import Rotation

from candidate import ClosureFusion
from feedback import DualGyro
from filter51 import BA, I, POS, ROT, VEL, jl, residual


@dataclass(frozen=True)
class RatePolicy:
    # Algebraic observation-noise controls, with no added stochastic state.
    use_rate: bool = True
    attenuate_reuse: bool = True
    direction_uncertainty: bool = True
    fixed_rate_cross: bool = True
    motion_noise_pose: bool = False


def possible_play_rate(axis, nominal_step):
    """Approximate excess slope uncertainty from a sticking/reversal branch."""
    stamps, positions = np.asarray(axis.samples).T[:, -4:]
    dt = np.diff(stamps)
    span = stamps[-1] - stamps[0]
    diff = np.diff(positions) / nominal_step
    moved = abs(diff) >= .75
    reversed_motion = np.any(diff[moved] > 0.) and np.any(diff[moved] < 0.)
    # Constant encoder readings can hide motion through free play. Distinguish
    # sticking and a true direction change in the uncertainty budget.
    amount = 3. if reversed_motion else 1.5 if moved.sum() < 2 else .5
    return amount * nominal_step / max(span, dt[-1], .010)


class EndpointPoseFusion(ClosureFusion):
    """Selected endpoint pose observer. Velocity stays in the inertial state."""

    def __init__(self, calibration, geometry, settings, adaptive_pose=False):
        super().__init__(calibration, geometry, replace(settings,joint_velocity=False,adaptive=adaptive_pose))


class VelocityFusion(ClosureFusion):
    """Joint pose and rate update with extra uncertainty confined to rate."""

    def __init__(self, calibration, geometry, settings, policy):
        super().__init__(calibration, geometry, settings)
        self.policy = policy
        self.previous_inverse = None
        self.inverse_rate = np.zeros((6, 6))

    def joint(self, now, cycle, steps, rx, faults):
        self._propagate(now)
        predicted = self.rotation
        DualGyro.joint(self, now, cycle, steps, rx, faults)
        if self.rotation is None:
            self.previous_inverse = None
            self.inverse_rate.fill(0.)
            self.anchor_info = None
            return

        anchor = self.anchor
        J, _ = self.geometry.baseline.compute_constraint_jacobian(anchor['q'], self.geometry.guess)
        D = np.linalg.solve(J, np.eye(6))
        fixed = self.settings.fixed_fk_steps
        pose_indices = [0, 1, 2, 6, 7, 8]
        previous = self.previous_inverse
        self.previous_inverse = now, D
        dt = (now-previous[0])*1e-9 if previous is not None else 0.
        if 0. < dt < .15:
            raw_rate = (D-previous[1])/dt
            self.inverse_rate += -np.expm1(-dt/.060)*(raw_rate-self.inverse_rate)
        else:
            self.inverse_rate.fill(0.)

        if predicted is None:
            self.initialize_error_state()
            self.p, self.v = anchor['p'].copy(), anchor['v'].copy()
            if fixed:
                C = self.P[12:,12:].copy()
                self.P[np.ix_(pose_indices, pose_indices)] += D@C@D.T
                self.P[pose_indices,12:] = -D@C
                self.P[12:,pose_indices] = self.P[pose_indices,12:].T
            self.anchor_info = dict(jump=None)
            return

        angle, state_rotation = residual(predicted, self.rotation)
        d = np.r_[anchor['p']-self.p, angle]
        L = np.eye(6)
        L[3:,3:] = np.linalg.solve(jl(angle), I)
        indices = pose_indices
        H = np.eye(len(self.P))[indices]
        H[3:,ROT] = state_rotation
        floor = np.r_[np.full(3,.00017),np.deg2rad([.12,.12,.60])]
        V = anchor['covariance'][:6,:6] + np.diag(floor**2)
        base, platform = (self.gyros[s][1] for s in ('B','P'))
        rate_error = anchor['omega']-(predicted@platform-base)
        mismatch = np.clip(np.linalg.norm(rate_error)/np.deg2rad(18.),1.,3.)
        if self.policy.motion_noise_pose:
            V *= mismatch**2
        V = L@V@L.T
        if fixed:
            H[:,12:] = L@D

        rate_weight = None
        if self.policy.use_rate:
            d = np.r_[d,anchor['v']-self.v]
            hv = np.eye(len(self.P))[3:6]
            if fixed and self.policy.fixed_rate_cross:
                hv[:,12:] = self.inverse_rate[:3,:]
            H = np.vstack((H,hv))
            C = anchor['covariance']
            cvp = L@C[:6,6:9]
            nominal_rate_cov = C[6:9,6:9]+np.eye(3)*.004**2
            recycle = max(1.,float(np.median(anchor['fit_span_s']))/max(dt,.005))
            if not self.policy.attenuate_reuse:
                recycle = 1.
            rate_cov = nominal_rate_cov*recycle*mismatch**2
            if self.policy.direction_uncertainty:
                axis_rate = np.array([possible_play_rate(axis,self.geometry.a['meters_per_step'])
                                      for axis in self.geometry.axes])
                mass = D[:3,:]*axis_rate
                rate_cov += mass@mass.T
            V = np.block([[V,cvp],[cvp.T,rate_cov]])
            rate_weight = 1/(recycle*mismatch**2)

        PH = self.P@H.T
        K = np.linalg.solve(H@PH+V,PH.T).T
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
        self.anchor_info = dict(jump=dx[ROT],innovation=d,rate_weight=rate_weight,
                               angular_disagreement_rad_s=rate_error)
