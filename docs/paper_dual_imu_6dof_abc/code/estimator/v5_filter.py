"""Causal relative 6-DoF error-state observer. Pure offline Python."""
from dataclasses import dataclass

import numpy as np
from scipy.spatial.transform import Rotation

from feedback import DualGyro, IMU_AGE_NS


@dataclass(frozen=True)
class Settings:
    yaw_std_deg: float = .60
    tilt_std_deg: float = .12
    accel_weight: float = 0.35
    direction_steps: float = 0.
    adaptive: bool = True
    joint_bias: bool = True


def cross_matrix(x):
    a, b, c = x
    return np.array([[0., -c, b], [c, 0., -a], [-b, a, 0.]])


IDENTITY = np.eye(15)
OBSERVED = [0, 1, 2, 6, 7, 8]


class DualGyroV5(DualGyro):
    """Estimate p, v, R_BP, differential gyro bias and acceleration bias in B."""

    def __init__(self, calibration, geometry, settings=Settings()):
        super().__init__(calibration, geometry)
        self.settings = settings
        self.accel = {}
        self.accel_bias = {s: np.asarray(calibration['biases']['accel_bias_'+s]) for s in ('B', 'P')}
        self.levers = {s: np.asarray(calibration['l_'+s+'_m']) for s in ('B', 'P')}
        self.alpha = {s: np.zeros(3) for s in ('B', 'P')}
        self.last_steps = None
        self.direction = np.zeros(6)
        self.anchor_info = None
        self.initialize_error_state()

    def initialize_error_state(self):
        self.p = self.v = None
        self.bg, self.ba = np.zeros(3), np.zeros(3)
        std = np.repeat([.0004, .008, np.deg2rad(.15), np.deg2rad(.035), .055], 3)
        self.P = np.diag(std**2)

    def set_quiet_gyro_bias(self, measured):
        for side in ('B', 'P'):
            old = self.bias[side]
            new = np.asarray(measured[side])
            if side in self.gyros:
                stamp, rate = self.gyros[side]
                self.gyros[side] = stamp, rate + self.mount[side] @ (old-new)
            self.bias[side] = new
        self.bg[:] = 0.

    def observe_accel(self, side, source, value):
        if np.isfinite(value).all():
            self.accel[side] = source, self.mount[side] @ (np.asarray(value)-self.accel_bias[side])

    def imu(self, side, now, header, source, gyro=None, quaternion=None):
        previous = self.gyros.get(side)
        super().imu(side, now, header, source, gyro, quaternion)
        future = self.gyros.get(side)
        if previous is not None and future is not None and future[0] > previous[0]:
            dt = (future[0]-previous[0])*1e-9
            self.alpha[side] += -np.expm1(-dt/.025) * ((future[1]-previous[1])/dt-self.alpha[side])

    def acceleration(self, now, b, p):
        if not self.settings.accel_weight or len(self.accel) != 2:
            return np.zeros(3), np.zeros((3, 3)), False
        if any(not 0 <= now-ts <= IMU_AGE_NS for ts, _ in self.accel.values()):
            return np.zeros(3), np.zeros((3, 3)), False
        ab, ap = self.alpha['B'], self.alpha['P']
        B, P = cross_matrix(b), cross_matrix(p)
        base_terms = cross_matrix(ab) + B @ B
        plat_terms = cross_matrix(ap) + P @ P
        body_force = self.accel['P'][1] - plat_terms @ self.levers['P']
        acceleration = (self.rotation @ body_force - self.accel['B'][1]
                        + base_terms @ (self.levers['B']-self.p) - 2*B @ self.v)
        return self.settings.accel_weight * acceleration, base_terms, True

    def _propagate(self, now):
        if self.rotation is None:
            return
        if not self._gyro_ready(now):
            self.invalidate('gyro_stale_or_missing')
            return
        dt = (now-self.state_ns)*1e-9
        if dt <= 0:
            return
        b, p = (self.gyros[s][1] for s in ('B', 'P'))
        a, rotating_frame, aided = self.acceleration(now, b, p)
        a -= self.ba if aided else 0.
        F = IDENTITY.copy()
        F[:3, 3:6] = np.eye(3)*dt
        F[3:6, :3] = -rotating_frame * self.settings.accel_weight*dt
        if aided:
            F[3:6, 3:6] -= 2*cross_matrix(b)*self.settings.accel_weight*dt
            F[3:6, 12:] = -np.eye(3)*dt
        F[6:9, 6:9] -= cross_matrix(b)*dt
        if self.settings.joint_bias:
            F[6:9, 9:12] = -np.eye(3)*dt
        process = np.repeat([.00005, .026, np.deg2rad(.20), np.deg2rad(.014), .014], 3)
        self.P = F @ self.P @ F.T + np.diag(process**2*dt)
        self.p += (self.v + .5*a*dt)*dt
        self.v += a*dt
        self.rotation = (Rotation.from_rotvec((-b-self.bg)*dt).as_matrix() @ self.rotation
                         @ Rotation.from_rotvec(p*dt).as_matrix())
        self.state_ns = now

    def joint(self, now, cycle, steps, rx, faults):
        self._propagate(now)
        predicted = self.rotation
        super().joint(now, cycle, steps, rx, faults)
        if self.rotation is None:
            self.anchor_info = None
            return
        raw = self.rotation
        anchor = self.anchor
        step_size = self.geometry.a['meters_per_step']
        steps = np.asarray(steps)
        if self.last_steps is not None:
            delta = steps-self.last_steps
            moved = abs(delta) >= 1
            self.direction[moved] = np.sign(delta[moved])
        self.last_steps = steps
        if predicted is None:
            self.initialize_error_state()
            self.p, self.v = anchor['p'].copy(), anchor['v'].copy()
            self.anchor_info = dict(jump=None, innovation=None)
            return
        self.rotation = predicted
        correction = np.zeros(6)
        if self.settings.direction_steps:
            J, _ = self.geometry.baseline.compute_constraint_jacobian(anchor['q'], self.geometry.guess)
            correction = np.linalg.solve(J, step_size*self.settings.direction_steps*self.direction)
        z_rot = Rotation.from_rotvec(correction[3:]).as_matrix() @ raw
        error = np.r_[anchor['p'] + correction[:3]-self.p,
                      Rotation.from_matrix(z_rot @ predicted.T).as_rotvec()]
        floor = np.r_[np.full(3, .00017), np.deg2rad([self.settings.tilt_std_deg]*2+[self.settings.yaw_std_deg])]
        V = anchor['covariance'][:6, :6].copy() + np.diag(floor**2)
        if self.settings.adaptive:
            # Extra uncertainty from differentiated joint time and suspect axis residuals.
            motion = np.r_[anchor['v'], anchor['omega']] * (anchor['scan_span_ms']*.001)
            V += np.diag(motion**2)
            scale = np.maximum(1., abs(error)/(3*np.sqrt(np.diag(V)+np.diag(self.P)[OBSERVED])))
            V *= scale[:, None]*scale[None, :]
        rows = self.P[:, OBSERVED]
        K = np.linalg.solve(rows[OBSERVED] + V, rows.T).T
        d = K @ error
        H = IDENTITY[OBSERVED]
        left = IDENTITY - K @ H
        self.P = left @ self.P @ left.T + K @ V @ K.T
        self.p += d[:3]
        self.v += d[3:6]
        self.rotation = Rotation.from_rotvec(d[6:9]).as_matrix() @ predicted
        self.bg += d[9:12]
        self.ba += d[12:]
        reset = IDENTITY.copy()
        reset[6:9, 6:9] += .5*cross_matrix(d[6:9])
        self.P = reset @ self.P @ reset.T
        self.anchor_info = dict(jump=d[6:9], innovation=error, corrected_rotation=z_rot,
                                condition=anchor['condition'])

    def estimate(self, now, base_reference_q):
        out = super().estimate(now, base_reference_q)
        if not out['valid']:
            return out
        dt = (now-self.state_ns)*1e-9
        rb = np.asarray(out['r_wb'])
        b, p = (self.gyros[s][1] for s in ('B', 'P'))
        rel = (Rotation.from_rotvec((-b-self.bg)*dt).as_matrix() @ self.rotation
               @ Rotation.from_rotvec(p*dt).as_matrix())
        a, _, aided = self.acceleration(now, b, p)
        a -= self.ba if aided else 0.
        out.update(r_bp=rel, r_wp=rb @ rel, omega_world_rad_s=rb @ rel @ p,
                   p_bp_m=self.p+(self.v+.5*a*dt)*dt, v_bp_m_s=self.v+a*dt,
                   differential_gyro_bias_rad_s=self.bg.copy(), accel_bias_b_m_s2=self.ba.copy())
        return out
