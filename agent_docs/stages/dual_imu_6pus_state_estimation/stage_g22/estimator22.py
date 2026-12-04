import bootstrap22
"""G2.2 Decoupled and Ablated Dual-IMU Translation Estimator."""
import numpy as np
from scipy.special import gammainc
from g_translation import transitions, geometry_transition, TranslationOrigin
from control import BaseReference

class DecoupledTranslationOrigin(TranslationOrigin):
    """TranslationOrigin supporting branch decoupling, weight ablation, and deadband."""
    def __init__(self, base, reference_B, reference_P, variance_B, variance_P, count,
                 weight_b_override=None, deadband_vel_m_s=None, deadband_acc_m_s2=None,
                 allow_missing_propagation=True):
        super().__init__(base, reference_B, reference_P, variance_B, variance_P, count,
                         allow_missing_propagation=allow_missing_propagation)
        self.weight_b_override = weight_b_override
        if weight_b_override is not None:
            if isinstance(weight_b_override, (int, float)):
                self.weight_B = np.full(3, float(weight_b_override))
            else:
                self.weight_B = np.asarray(weight_b_override, float)
        self.deadband_vel = float(deadband_vel_m_s) if deadband_vel_m_s is not None else 0.0
        self.deadband_acc = float(deadband_acc_m_s2) if deadband_acc_m_s2 is not None else 0.0
        self.last_clean_p = np.zeros(3)

    def get(self, base):
        g = base['stage_g_translation']
        t = g['clock_s'] - self.clock0
        if t < 0:
            raise ValueError('translation clock rollback')
        post_origin_gap = g.get('gap_count', 0) > self.g0.get('gap_count', 0)
        if post_origin_gap and not self.allow_missing_propagation:
            raise ValueError('mechanical feedback unavailable: dual inertial input gap after activation')
        
        F, G, _ = transitions(self.rate, t)
        delta = []
        cov = []
        for j, key in enumerate(['B', 'P']):
            x0 = np.array(self.g0[key + '_state'])
            ref = F @ x0 + np.outer(G, self.refs[j])
            delta.append(np.array(g[key + '_state']) - ref)
            P = np.array(g[key + '_cov'])
            P0 = np.array(self.g0[key + '_cov'])
            var = self.variance_B if j == 0 else self.variance_P
            cov.append(np.array([p - F @ p0 @ F.T + (v / max(1, self.n)) * np.outer(G, G) for p, p0, v in zip(P, P0, var)]))
        
        C = np.array([[0, 0, 1], [0, 1, -self.rate]])
        bp = C @ delta[0] # [position; velocity] from Base IMU alone
        pp = C @ delta[1] # [position; velocity] from Platform IMU alone
        
        w = self.rate
        x = w * t
        e = np.exp(-x)
        v0 = np.asarray(self.g0['d_dot_W'])
        pp[0] += (t - .5 * w * t * t) * e * v0
        pp[1] += (1 - 2 * x + .5 * x * x) * e * v0
        
        Fg, Gg, _ = geometry_transition(w, t)
        d0 = np.array(self.g0['d_W'])
        zref = Fg @ np.array(self.g0['geometry_lp']) + np.outer(Gg, d0)
        dz = np.array(g['geometry_lp']) - zref
        dd = np.array(g['d_W']) - d0
        hd = dd - 3 * dz[0] + 3 * dz[1] - dz[2]
        hd_dot = np.array(g['d_dot_W']) - 3 * w * (dd - dz[0]) + 3 * w * (dz[0] - dz[1]) - w * (dz[1] - dz[2])
        
        weight = self.weight_B
        branch_B_p = bp[0]
        branch_B_v = bp[1]
        branch_P_p = pp[0] - hd
        branch_P_v = pp[1] - hd_dot
        
        raw_p = weight * branch_B_p + (1.0 - weight) * branch_P_p
        raw_v = weight * branch_B_v + (1.0 - weight) * branch_P_v
        
        # Deadband logic
        deadband_active = False
        p = raw_p.copy()
        v = raw_v.copy()
        if self.deadband_vel > 0:
            speed = np.linalg.norm(raw_v)
            if speed < self.deadband_vel:
                v = np.zeros(3)
                p = self.last_clean_p.copy()
                deadband_active = True
            else:
                self.last_clean_p = p.copy()
        else:
            self.last_clean_p = p.copy()

        Sigma = np.zeros((6, 6))
        for i in range(3):
            c = C @ (weight[i]**2 * cov[0][i] + (1.0 - weight[i])**2 * cov[1][i]) @ C.T
            Sigma[i, i] = max(c[0, 0], 0)
            Sigma[i + 3, i + 3] = max(c[1, 1], 0)
            Sigma[i, i + 3] = Sigma[i + 3, i] = c[0, 1]

        self.last_diagnostics = dict(
            position_W_m=p.tolist(),
            velocity_W_m_s=v.tolist(),
            raw_position_W_m=raw_p.tolist(),
            raw_velocity_W_m_s=raw_v.tolist(),
            weight_B=weight.tolist(),
            branch_B_position_W_m=branch_B_p.tolist(),
            branch_B_velocity_W_m_s=branch_B_v.tolist(),
            branch_P_position_W_m=branch_P_p.tolist(),
            branch_P_velocity_W_m_s=branch_P_v.tolist(),
            pp_position_W_m=pp[0].tolist(),
            hd_position_W_m=hd.tolist(),
            baseline_samples=self.n,
            activation_elapsed_s=t,
            deadband_active=deadband_active,
            deadband_vel_m_s=self.deadband_vel,
            deadband_acc_m_s2=self.deadband_acc,
            post_origin_missing_propagation=post_origin_gap,
            current_acceleration_valid=g.get('current_acceleration_valid'),
            missing_prediction_counts=g.get('missing_prediction_counts'),
            input_gaps=g.get('input_gaps', []),
            covariance_p_v_conditional=Sigma.tolist(),
            geometry_filtered_increment_W_m=hd.tolist(),
            corner_hz=w / (2 * np.pi),
            unfiltered_B_a_W=g['a_B_W'],
            unfiltered_P_a_W=g['a_P_W']
        )
        return BaseReference(g.get('stamp_ns', 0), np.array(base['R_WB']), p, v, np.array(base['omega_B']), 'band_limited')

