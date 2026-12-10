"""Candidate attitude-only feedback. The underlying Classical PID is unchanged."""

from pathlib import Path
import sys

import numpy as np
from scipy.spatial.transform import Rotation

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]
sys.path[:0] = [str(HERE.with_name("ccsv_online_v2_1_a072"))]
import bootstrap_v2
from estimation import GeometryStream
from fast_line import FastCausalLine
from pus6_force_control.active_stabilization import ActiveStabilizer, valid_quaternion
from pus6_force_control.position_attitude_math import (
    apply_z90_transform, quat_to_rot_matrix, relative_quat,
)

IMU_AGE_NS = 25_000_000
ENCODER_AGE_NS = 150_000_000
NOMINAL_Z90 = Rotation.from_euler("z", 90, degrees=True).as_matrix()


def stamp_from_ros(header_ns, ros_now_ns, receipt_ns):
    age = ros_now_ns - header_ns
    if header_ns <= 0 or not 0 <= age <= IMU_AGE_NS:
        raise ValueError("IMU header time outside causal window")
    return receipt_ns - age


class DualGyro:
    """Use a causal encoder FK anchor and integrate the two body gyros on SO(3)."""

    def __init__(self, calibration, geometry):
        self.mount = {s: np.asarray(calibration[key], float)
                      for s, key in (("B", "C_B_IB"), ("P", "C_P_IP"))}
        self.bias = {s: np.asarray(calibration["biases"][f"gyro_bias_{s}"], float) for s in ("B", "P")}
        for s, mount in self.mount.items():
            if (mount.shape != (3, 3) or not np.allclose(mount.T @ mount, np.eye(3), atol=1e-6)
                    or not np.isclose(np.linalg.det(mount), 1.0) or self.bias[s].shape != (3,)
                    or not np.isfinite(self.bias[s]).all()):
                raise ValueError(f"Invalid fixed gyro calibration {s}")
        self.geometry = GeometryStream(geometry, window=0.10)
        self.geometry.axes = [FastCausalLine(.10) for _ in range(6)]
        self.gyros = {}
        self.headers = {}
        self.base_q = None
        self.base_q_header = 0
        self.anchor = None
        self.rotation = None
        self.origin = None
        self.state_ns = None
        self.event_ns = -1
        self.seq = -1
        self.last_rx = None
        self.reason = "initializing"

    def invalidate(self, reason):
        self.rotation = None
        self.anchor = None
        self.reason = reason

    def invalidate_imu(self, side, reason):
        # A new encoder snapshot cannot revive a rejected IMU channel.
        self.gyros.pop(side, None)
        if side == "B":
            self.base_q = None
        self.invalidate(reason)

    def _gyro_ready(self, now):
        return len(self.gyros) == 2 and all(0 <= now - t <= IMU_AGE_NS for t, _ in self.gyros.values())

    def _propagate(self, now):
        if self.rotation is None:
            return
        if not self._gyro_ready(now):
            self.invalidate("gyro_stale_or_missing")
            return
        dt = (now - self.state_ns) * 1e-9
        b, p = (self.gyros[s][1] for s in ("B", "P"))
        self.rotation = Rotation.from_rotvec(-dt*b).as_matrix() @ self.rotation @ Rotation.from_rotvec(dt*p).as_matrix()
        self.state_ns = now

    def imu(self, side, now, header, source, gyro=None, quaternion=None):
        if gyro is None and (side != "B" or quaternion is None):
            return
        if now < self.event_ns or not 0 <= now - source <= IMU_AGE_NS:
            self.invalidate_imu(side, "imu_time_invalid")
            return
        if gyro is not None and header <= self.headers.get(side, 0):
            self.invalidate_imu(side, "imu_header_nonincreasing")
            return
        if side == "B" and quaternion is not None:
            if header <= self.base_q_header:
                self.invalidate_imu(side, "base_orientation_time_invalid")
                return
            self.base_q = (source, valid_quaternion(quaternion))
            self.base_q_header = header
        if gyro is None:
            self.event_ns = now
            return
        value = np.asarray(gyro, float)
        if value.shape != (3,) or not np.isfinite(value).all():
            self.invalidate_imu(side, "gyro_nonfinite")
            return
        self._propagate(now)
        self.event_ns = now
        self.gyros[side] = (source, self.mount[side] @ (value - self.bias[side]))
        self.headers[side] = header

    def joint(self, now, cycle, steps, rx, faults):
        rx = np.asarray(rx, dtype=np.int64)
        q = np.asarray(steps, dtype=float)
        faults = np.asarray(faults)
        if (now < self.event_ns or cycle <= self.seq or rx.shape != (6,) or q.shape != (6,)
                or not np.isfinite(q).all() or faults.shape != (6,) or np.any(faults)
                or np.any(rx <= 0) or np.max(rx) > now or now - np.min(rx) > ENCODER_AGE_NS
                or (self.last_rx is not None and np.any(rx <= self.last_rx))):
            self.invalidate("encoder_time_or_status_invalid")
            return
        self.event_ns, self.seq, self.last_rx = now, cycle, rx
        if self.origin is None:
            self.origin = now
        event = dict(monotonic_ns=now, raw=dict(raw_steps=q, per_axis_rx_done_monotonic_ns=rx, fault_codes=faults))
        try:
            anchor = self.geometry.ingest(event, self.origin)
        except (ValueError, ArithmeticError, np.linalg.LinAlgError):
            anchor = None
        if anchor is None:
            self.invalidate("encoder_fk_unavailable")
            return
        if not self._gyro_ready(now):
            self.invalidate(self.reason if self.rotation is None else "gyro_stale_or_missing")
            return
        self.anchor = anchor
        self.rotation = anchor["R"].copy()
        self.state_ns = now
        self.reason = "ready"

    def estimate(self, now, base_reference_q):
        state_ns = self.state_ns if self.rotation is not None else None
        age = None if state_ns is None else now - state_ns
        out = dict(valid=False, reason=self.reason, state_ns=state_ns, consume_ns=now,
                   state_age_ns=age, anchor_cycle=self.seq, gyro_source_ns={s: t for s, (t, _) in self.gyros.items()},
                   r_wp=None, r_bp=None, estimate_ns=None, omega_world_rad_s=None)
        if self.rotation is None:
            return out
        if now < self.event_ns or age < 0 or age > IMU_AGE_NS or not self._gyro_ready(now):
            return dict(out, reason="gyro_or_state_stale_or_future")
        if not 0 <= now - min(self.last_rx) <= ENCODER_AGE_NS:
            return dict(out, reason="encoder_stale")
        if self.base_q is None or not 0 <= now - self.base_q[0] <= IMU_AGE_NS:
            return dict(out, reason="base_orientation_stale")
        if base_reference_q is None:
            return dict(out, reason="pid_reference_unavailable")
        b, p = (self.gyros[s][1] for s in ("B", "P"))
        dt = age * 1e-9
        r_bp = Rotation.from_rotvec(-dt*b).as_matrix() @ self.rotation @ Rotation.from_rotvec(dt*p).as_matrix()
        source, orientation = self.base_q
        mount = self.mount["B"]
        r_wb = mount @ quat_to_rot_matrix(relative_quat(base_reference_q, orientation)) @ mount.T
        r_wb = r_wb @ Rotation.from_rotvec((now-source)*1e-9*b).as_matrix()
        r_wp = r_wb @ r_bp
        return dict(out, valid=True, reason=None, estimate_ns=now, r_wp=r_wp.tolist(), r_bp=r_bp.tolist(),
                    r_wb=r_wb.tolist(), omega_world_rad_s=(r_wp @ p).tolist(),
                    anchor_ns=self.anchor["stamp"], base_orientation_source_ns=source)


class FeedbackPID(ActiveStabilizer):
    """Replace only the platform quaternion at the existing PID input seam."""

    def __init__(self, config, *, clock, estimator, mode):
        super().__init__(config, clock=clock)
        self.estimator = estimator
        self.mode = mode
        self.fallback = None
        self.world_alignment = None
        self.last_world = None
        self.fallback_complete = False

    def capture(self, pose, base_q, platform_q, stamp_ns):
        alignment = None
        if self.mode == "pid_dual_gyro":
            start = self.estimator.estimate(self.clock(), base_q)
            if not start["valid"]:
                raise ValueError(f"Cannot capture Dual Gyro reference: {start['reason']}")
            r0 = Rotation.from_euler("xyz", pose[3:]).as_matrix()
            alignment = r0 @ np.asarray(start["r_wp"]).T
        super().capture(pose, base_q, platform_q, stamp_ns)
        self.world_alignment = alignment
        self.last_world = self.r0_for_feedback(pose)
        self.fallback = None
        self.fallback_complete = False

    @staticmethod
    def r0_for_feedback(pose):
        return Rotation.from_euler("xyz", pose[3:]).as_matrix()

    def _fallback_feedback(self, legacy):
        # Bound only the discontinuity on a genuine source failure. Normal
        # Dual Gyro observations do not pass through this handoff.
        if self.fallback_complete:
            return legacy, "pid"
        step = Rotation.from_matrix(legacy @ self.last_world.T).as_rotvec()
        size = np.linalg.norm(step)
        limit = min(self.config.attitude_residual_limit_rad)
        if size <= limit:
            self.fallback_complete = True
            return legacy, "pid"
        return (Rotation.from_rotvec(step*(limit/size)).as_matrix() @ self.last_world,
                "pid_fallback_transition")

    def target_pose(self, pose, base_q, platform_q, base_gyro, platform_gyro, *, sample_ns):
        p0, qb0, qp0 = self.reference
        r0 = self.r0_for_feedback(p0)
        legacy = r0 @ quat_to_rot_matrix(apply_z90_transform(relative_quat(qp0, platform_q)))
        consume = self.clock()
        result = (self.estimator.estimate(consume, qb0) if self.estimator is not None
                  else dict(valid=False, reason="pid_mode", consume_ns=consume))
        feedback, used, world = platform_q, "pid", legacy
        base_feedforward = base_q
        ff_aligned_now = False
        estimated = None
        if result["valid"]:
            estimated = np.asarray(result["r_wp"])
            if self.world_alignment is not None:
                estimated = self.world_alignment @ estimated
        if self.mode == "pid_dual_gyro":
            if self.fallback is None and estimated is None:
                self.fallback = result["reason"]
            if self.fallback is None:
                world, used = estimated, "dual_gyro"
            else:
                world, used = self._fallback_feedback(legacy)
            if used != "pid":
                virtual_relative = NOMINAL_Z90.T @ r0.T @ world @ NOMINAL_Z90
                feedback = (Rotation.from_quat(qp0) * Rotation.from_matrix(virtual_relative)).as_quat()
                if "r_wb" in result:
                    virtual_base = NOMINAL_Z90.T @ np.asarray(result["r_wb"]) @ NOMINAL_Z90
                    base_feedforward = (Rotation.from_quat(qb0) * Rotation.from_matrix(virtual_base)).as_quat()
                    ff_aligned_now = True
        target, details = super().target_pose(pose, base_feedforward, feedback, base_gyro, platform_gyro, sample_ns=sample_ns)
        self.last_world = world
        disagreement = (None if estimated is None else
                        Rotation.from_matrix(estimated @ legacy.T).as_rotvec().tolist())
        details.update(attitude_feedback=dict(reference_r_wp=r0.tolist(), requested=self.mode, used=used,
            legacy_r_wp=legacy.tolist(), used_r_wp=world.tolist(), estimate=result,
            feedforward_aligned_now=ff_aligned_now,
            capture_world_alignment=None if self.world_alignment is None else self.world_alignment.tolist(),
            fallback=self.fallback, disagreement_rad=disagreement, compute_ns=self.clock()-consume))
        return target, details
