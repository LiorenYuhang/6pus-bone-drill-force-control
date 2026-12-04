"""Model-only FK tracking and causal finite-difference inertial response."""
import g2_bootstrap
from reuse_c import *
from replay_g2 import csv_save
from scipy.signal import welch
import argparse

def main():
    p=argparse.ArgumentParser();p.add_argument('--root',type=Path,required=True);a=p.parse_args();out=a.root/'analysis';assert out.is_dir();kin=Analytical6PusKinematicsBaseline().kin
    initial=kin.forward_kinematics_with_metrics([.05]*6);p0=np.array(initial.position_m);R0=np.array(initial.rotation_matrix);results=[]
    for file in sorted((a.root/'simulation').glob('*.npz')):
        x=np.load(file)['values'];t=x[:,0];selected=(t>=10)&(t<=31);ref=[];guess=None
        for q in x[:,19:25]:
            f=kin.forward_kinematics_with_metrics(q,initial_guess=guess);assert f.converged;guess=f.pose;ref.append(f.pose)
        ref=np.array(ref);RB=Rotation.from_rotvec(x[:,4:7]).as_matrix();actual_p=np.einsum('nji,nj->ni',RB,x[:,7:10]+p0-x[:,1:4]);actual_R=RB.transpose(0,2,1)@Rotation.from_rotvec(x[:,10:13]).as_matrix()@R0
        ref_R=Rotation.from_euler('xyz',ref[:,3:]).as_matrix();orientation_error=Rotation.from_matrix(actual_R@ref_R.transpose(0,2,1)).as_rotvec()
        dt=np.diff(t);vB=np.diff(x[:,1:4],axis=0)/dt[:,None];vP=np.diff(x[:,7:10]+p0,axis=0)/dt[:,None];adt=.5*(dt[1:]+dt[:-1]);aB=np.diff(vB,axis=0)/adt[:,None];aP=np.diff(vP,axis=0)/adt[:,None];s2=(t[2:]>=10)&(t[2:]<=31)
        bands=[]
        for i in range(3):
            f,b=welch(aB[s2,i],fs=50.,nperseg=400,detrend='constant');_,p=welch(aP[s2,i],fs=50.,nperseg=400,detrend='constant');band=(f>=.2)&(f<2);bands.append(float(np.sqrt(sum(p[band])/sum(b[band]))))
        results.append(dict(method=file.stem,XYZ_reference_to_actual_model_RMSE_mm=1000*rms(ref[selected,:3]-actual_p[selected]),
            attitude_reference_to_actual_model_RMSE_deg=np.rad2deg(rms(orientation_error[selected])),
            six_axis_model_tracking_RMSE_steps=rms((x[selected,19:25]-x[selected,13:19])/25e-6),
            model_acceleration_output_input_band_02_2_ratio=bands,
            qualification='illustrative 120ms actuator + exact geometry simulation; derivative uses only current and prior model samples; NOT hardware or measured IMU response'))
    save(out/'simulation_tracking_metrics.json',results);csv_save(out/'simulation_tracking_metrics.csv',results)
    print(json.dumps(serializable(results),indent=2))
if __name__=='__main__':main()
