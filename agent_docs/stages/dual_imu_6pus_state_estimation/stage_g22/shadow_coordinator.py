"""G2.2 Shadow Mode and Decoupled Reference Coordinator."""
import bootstrap22
import time
import numpy as np
from scipy.optimize import minimize
from scipy.spatial.transform import Rotation
from coordinator import DynamicCoordinator

class ShadowCoordinator(DynamicCoordinator):
    """Coordinator with explicit Shadow Mode support.
    
    In Shadow Mode:
    - Translation allocation and SLSQP solver run completely and log all variables.
    - Actual dispatched pose and actuator reference q STRICTLY follow the verified attitude seed (p0, R_seed, q_seed).
    - Zero translation commands enter the motor execution chain.
    """
    def __init__(self, *args, shadow_mode=True, **kwargs):
        super().__init__(*args, **kwargs)
        self.shadow_mode = bool(shadow_mode)
        self.p0 = self.p.copy() # Capture initial mechanical position

    def update(self, p, R, dt):
        start = time.perf_counter_ns()
        if not np.isfinite(dt) or not 0 < dt < .1:
            raise ValueError('invalid original reference interval')
        raw = np.asarray(p, float)
        oldp = self.p.copy()
        oldq = self.q.copy()
        oldv = self.v.copy()
        
        J0 = self.jacobian(self.p, self.R, self.q)
        U, sv, Vt = np.linalg.svd(J0)
        damping = max(0., sv[0] / 100 - sv[-1])
        inv = Vt.T @ np.diag(sv / (sv**2 + damping**2 + 1e-24)) @ U.T
        lo, hi, predicted = self._bounds(dt)
        H = max(dt, self.horizon_s)
        conditioned = raw.copy()
        
        budget_horizon = None
        if self.full_budget:
            sensitivity = np.maximum(np.max(abs(J0[:, :3]), axis=0), 1e-5)
            budget_horizon = max(H, 1 / min(self.rates)) if self.rates is not None else H
            radius = np.minimum(self.vmax * budget_horizon / sensitivity, self.amax * budget_horizon**2 / sensitivity)
            conditioned = oldp + radius * np.tanh((raw - oldp) / radius)
            
        # In Shadow Mode, seed target translation is strictly locked to initial position p0
        seed_pos_target = self.p0 if self.shadow_mode else conditioned
        seed = super(DynamicCoordinator, self).update(seed_pos_target, R, dt)
        seedp = self.p.copy()
        seedq = self.q.copy()
        fixedR = self.R.copy()
        scale = self.vmax * dt
        
        J = self.jacobian(oldp, fixedR, oldq)
        Jp = J[:, :3]
        goal = self.ik(raw, R)
        error = raw - oldp
        sensitivity = np.maximum(np.max(abs(Jp), axis=0), 1e-6)
        vguide = np.full(3, self.vmax) / sensitivity
        if self.braking:
            distance = abs(error) * sensitivity
            vguide = np.minimum(self.vmax, 2 * self.amax * distance / (np.sqrt((self.amax * dt)**2 + 2 * self.amax * distance) + self.amax * dt)) / sensitivity
        desired = conditioned - oldp if self.full_budget else error
        guide = oldp + np.sign(desired) * np.minimum(abs(desired), vguide * dt)
        
        matrix = np.eye(3)
        offset = np.zeros(3)
        legweights = np.ones(6)
        if self.dynamic and self.actual is not None:
            a = self.actual
            qa = np.asarray(a['q_m'])
            va = np.asarray(a.get('qd_m_s', [0] * 6))
            aa = np.asarray(a.get('qdd_m_s2', [0] * 6))
            age = np.minimum(np.maximum(a.get('age_s', [0] * 6), 0.), .05)
            qa = qa + va * age + .5 * aa * age**2
            decay = np.exp(-self.rates * H)
            B = H - (1 - decay) / self.rates
            gain = (1 - decay) + B / dt
            gain /= np.mean(gain)
            forecast = inv[:3] @ (gain[:, None] * Jp)
            confidence = .25
            matrix = (1 - confidence) * np.eye(3) + confidence * forecast
            ability = self.vmax * H + abs(va) * H + .5 * abs(aa) * H * H
            backlog = np.maximum(0., np.sign(seed['qd']) * (oldq - qa))
            legweights = 1. + (1 - decay) * backlog / np.maximum(ability, 25e-6)
            
        weights = Jp.T @ (legweights[:, None] * Jp)
        weights /= max(np.trace(weights) / 3, 1e-15)
        qlo = np.maximum(self.low, oldq + lo * dt)
        qhi = np.minimum(self.high, oldq + hi * dt)
        cache = {}
        
        def candidate(u):
            key = tuple(u)
            if key not in cache:
                pc = oldp + scale * u
                qc = self.ik(pc, fixedR)
                D = self.jacobian(pc, fixedR, qc)[:, :3] * scale
                cache[key] = (pc, qc, D)
            return cache[key]
            
        def con(u):
            q = candidate(u)[1]
            return np.r_[(q - qlo) / scale, (qhi - q) / scale]
            
        def jac(u):
            D = candidate(u)[2] / scale
            return np.vstack([D, -D])
            
        target = (guide - oldp) / scale
        objective = lambda u: .5 * (matrix @ u + offset / scale - target) @ weights @ (matrix @ u + offset / scale - target)
        ojac = lambda u: matrix.T @ weights @ (matrix @ u + offset / scale - target)
        u0 = (seedp - oldp) / scale
        
        result = minimize(objective, u0, jac=ojac, constraints={'type': 'ineq', 'fun': con, 'jac': jac},
                          method='SLSQP', options=dict(maxiter=8, ftol=1e-10))
        u = result.x
        pc, qc, _ = candidate(u)
        v = (qc - oldq) / dt
        acc = (v - oldv) / dt
        valid = (np.min(con(u)) >= -1e-10 and np.all(qc >= self.low) and np.all(qc <= self.high)
                 and max(abs(v)) <= self.vmax + 1e-9 and max(abs(acc)) <= self.amax + 1e-7)
        used = bool(valid and objective(u) < objective(u0) - 1e-12)
        
        # Shadow Mode branch
        if self.shadow_mode:
            # DO NOT apply pc, qc, v to dispatched reference!
            # Keep p, q, v strictly at attitude seed (which has zero translation beyond p0)
            self.p = seedp.copy()
            self.q = seedq.copy()
            self.v = seed['qd'].copy()
            
            # Record shadow calculation results
            shadow_pose = np.r_[pc if used else seedp, Rotation.from_matrix(fixedR).as_euler('xyz')]
            shadow_q = qc if used else seedq
            shadow_translation = (pc - seedp) if used else np.zeros(3)
            
            seed.update(
                q=seedq.copy(),
                qd=seed['qd'].copy(),
                qdd=seed['qdd'].copy(),
                coordinated_pose=np.r_[seedp, Rotation.from_matrix(fixedR).as_euler('xyz')],
                policy='G2.2 Translation Shadow Mode (Attitude Priority Locked, XYZ Shadowed)',
                shadow_mode=True,
                shadow_used=used,
                shadow_pose=shadow_pose.tolist(),
                shadow_q=shadow_q.tolist(),
                shadow_translation_m=shadow_translation.tolist(),
                solver_work_ns=time.perf_counter_ns() - start
            )
        else:
            if used:
                self.p = pc
                self.q = qc
                self.v = v
                seed.update(
                    q=qc.copy(),
                    qd=v,
                    qdd=acc,
                    coordinated_pose=np.r_[pc, Rotation.from_matrix(fixedR).as_euler('xyz')],
                    saturated=not np.allclose(qc, goal, atol=1e-10)
                )
            seed.update(
                requested_q=goal,
                policy='G2.2 Complete-origin dynamic allocation (Active)',
                shadow_mode=False,
                solver_work_ns=time.perf_counter_ns() - start
            )
            
        seed['common_xyz_progress'] = float((self.p - oldp) @ (raw - oldp) / max((raw - oldp) @ (raw - oldp), 1e-24))
        self.last_result = seed
        self.diagnostics = dict(
            raw_request_m=raw.tolist(),
            conditioned_request_m=conditioned.tolist(),
            condition_number=float(sv[0] / sv[-1]),
            characteristic_length_m=self.lc,
            horizon_s=H,
            model_weight=.25 if self.dynamic else 0.,
            allocation_used=used,
            full_origin_budget=self.full_budget,
            budget_horizon_s=budget_horizon if self.full_budget else None,
            predictive_goal_braking=self.braking,
            same_tick_attitude_seed_preserved=bool(np.array_equal(self.R, fixedR)),
            shadow_mode=self.shadow_mode,
            shadow_translation_m=(pc - seedp).tolist() if self.shadow_mode else [0, 0, 0],
            accepted_pose_m_rad=seed['coordinated_pose'].tolist(),
            accepted_q_m=self.q.tolist(),
            compute_ns=time.perf_counter_ns() - start
        )
        return seed

