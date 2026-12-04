"""Identifiable, extrinsics-free fallback: CV + SO(3)/angular-rate ESKF.

12D error [p_B, v_B, theta_B, omega_rel_B]. Only gyro norm constraints
are used: no raw IMU vector is silently treated as a mechanical-frame vector.
This is NOT the calibrated 21D inertial endpoint model.
"""
import numpy as np
from reuse import exp,log,hat,left_jacobian
from model import discretize,kalman


class NormConstrainedESKF:
    def __init__(self,p,R,gate=22.4577444848,use_base=True):
        self.p=p.copy();self.v=np.zeros(3);self.R=R.copy();self.omega=np.zeros(3)
        self.P=np.diag(np.r_[np.full(3,.001**2),np.full(3,.02**2),np.full(3,.01**2),np.full(3,.05**2)])
        self.gate=gate;self.use_base=use_base;self.norm_count=0;self.norm_rejected=0
        # Engineering priors, not measured H30 densities or physical precision.
        self.acceleration_model_density=.20
        self.angular_acceleration_model_density=.50
        self.gyro_norm_model_sigma=.01

    def predict(self,dt):
        F=np.zeros((12,12));F[:3,3:6]=np.eye(3);F[6:9,6:9]=hat(self.omega);F[6:9,9:]=np.eye(3)
        L=np.zeros((12,12));L[3:6,3:6]=np.eye(3)*self.acceleration_model_density**2
        L[9:,9:]=np.eye(3)*self.angular_acceleration_model_density**2
        Phi,Q=discretize(F,L,dt);self.P=Phi@self.P@Phi.T+Q;self.P=(self.P+self.P.T)/2
        self.p+=self.v*dt;self.R=exp(self.omega*dt)@self.R

    def correct(self,H,res,Rm,gate):
        dx,P,nis=kalman(self.P,H,res,Rm,gate)
        if dx is not None:
            self.p+=dx[:3];self.v+=dx[3:6];self.R=exp(dx[6:9])@self.R;self.omega+=dx[9:]
            J=np.eye(12);J[6:9,6:9]=left_jacobian(dx[6:9]);self.P=J@P@J.T;self.P=(self.P+self.P.T)/2
        return dict(innovation=res,nis=nis,accepted=dx is not None)

    def update(self,p,R,Rm):
        H=np.zeros((6,12));H[:3,:3]=np.eye(3);H[3:,6:9]=np.eye(3)
        residual=np.r_[p-self.p,log(R@self.R.T)]
        if self.gate is None:return self.correct(H,residual,Rm,None)
        # Uncalibrated norm-only dynamics are a model approximation, not a
        # calibrated Gaussian IMU prior. Binary 6D rejection starves the only
        # directional/position anchor. Student-t IRLS preserves bounded influence
        # while retaining information; nu is fixed, not fitted to each trajectory.
        S=H@self.P@H.T+Rm;nis=float(residual@np.linalg.solve(S,residual))
        nu=5.;weight=min(1.,(nu+6)/(nu+nis))
        result=self.correct(H,residual,Rm/max(weight,1e-12),None)
        result.update(effective_nis=result['nis'],nis=nis,robust_weight=weight,robust_policy='Student_t_nu5_one_step_IRLS')
        return result

    def gyro_interval(self,gP,gB,covP,covB,age_sigma=0.):
        if gP is None or (self.use_base and gB is None):return {'accepted':False,'reason':'missing_gyro'}
        np_=float(np.linalg.norm(gP));nb=float(np.linalg.norm(gB)) if self.use_base else 0.
        if np_<=3*float(np.sqrt(np.trace(covP))):
            return {'accepted':False,'reason':'low_snr_positive_norm_bias_omitted'}
        low=abs(np_-nb);high=np_+nb;pred=float(np.linalg.norm(self.omega))
        # Magnitudes cannot initialize a direction. FK supplies the direction.
        if pred<1e-5:return {'accepted':False,'reason':'direction_unobservable_at_zero'}
        target=float(np.clip(pred,low,high))
        if target==pred:return {'accepted':False,'reason':'within_norm_bounds','bounds':[low,high]}
        variance=float(np.trace(covP)+(np.trace(covB) if self.use_base else 0.))
        variance+=self.gyro_norm_model_sigma**2+age_sigma**2
        H=np.zeros((1,12));H[0,9:]=self.omega/pred
        result=self.correct(H,np.array([target-pred]),np.array([[variance]]),16.)
        self.norm_count+=result['accepted'];self.norm_rejected+=not result['accepted']
        result.update(bounds=[low,high],norm_variance=variance,
            model='approximate Gaussian update to closest triangle-inequality bound; not a directional gyro observation')
        return result

    def output(self):
        # UnifiedState order [p, spatial_theta, coordinate_v, spatial_omega].
        order=[0,1,2,6,7,8,3,4,5,9,10,11]
        return self.p,self.R,self.v,self.omega,self.P[np.ix_(order,order)]
