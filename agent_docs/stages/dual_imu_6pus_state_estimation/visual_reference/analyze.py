"""Static sample dispersion, not accuracy or independent calibration."""
import argparse,json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation

def analyze(run):
    run=Path(run);rows=[json.loads(s) for s in (run/'frames.jsonl').read_text().splitlines()];n=len(rows)
    if not n:raise ValueError('no frames')
    host=np.array([r['host_monotonic_ns'] for r in rows],float)/1e9;cam=np.array([r['camera_timestamp'] for r in rows]);valid=np.array([r['marker_validity'] for r in rows]);metric=all(r['marker_metric_calibrated'] for r in rows)
    quality=dict(frames=n,host_elapsed_s=float(host[-1]-host[0]),host_received_fps=float((n-1)/(host[-1]-host[0])) if n>1 else None,camera_fps=float((n-1)/(cam[-1]-cam[0])) if n>1 and cam[-1]>cam[0] else None,marker_valid_frames=int(valid.sum()),mechanical_valid_frames=sum(r['validity'] for r in rows),marker_metric_calibrated=metric,dual_detection_failures=int((~valid).sum()),loss_transitions=int(np.sum(valid[:-1]&~valid[1:])),recovery_transitions=int(np.sum(~valid[:-1]&valid[1:])),host_interval_ms_percentiles=np.percentile(np.diff(host)*1000,[0,50,95,100]).tolist() if n>1 else [],timestamp_domains=sorted(set(r['timestamp_domain'] for r in rows)),static_pose_statistics={},notes=['Sample standard deviations use ddof=1. Not accuracy, Allan variance or noise density.','Absent tags or unmeasured board scale prevent metric hardware noise validation.','Counter gaps distinguish camera/SDK skipped frames from bounded writer queue loss.'])
    for name in ('base','platform'):
        values=[r['boards'][name]['reprojection_error'] for r in rows if r['boards'][name]['reprojection_error'] is not None]
        quality[name+'_detected_frames']=sum(bool(r['boards'][name]['tag_ids']) for r in rows)
        quality[name+'_reprojection_rms_px_mean']=None if not values else float(np.mean(values))
    for key in ('T_C_base_marker','T_C_platform_marker','T_base_marker_platform_marker'):
        mats=np.array([r[key] for r in rows if r[key] is not None])
        if len(mats)<2 or not metric:quality['static_pose_statistics'][key]=None;continue
        rotations=Rotation.from_matrix(mats[:,:3,:3]);mean=rotations.mean();err=(mean.inv()*rotations).as_rotvec()
        quality['static_pose_statistics'][key]=dict(samples=len(mats),xyz_mean_m=mats[:,:3,3].mean(0).tolist(),xyz_std_m=mats[:,:3,3].std(0,ddof=1).tolist(),rotation_log_std_rad=err.std(0,ddof=1).tolist(),rotation_log_rms_rad=float(np.sqrt(np.mean(np.sum(err**2,axis=1)))))
    capture=run/'capture_summary.json'
    if capture.exists():
        s=json.loads(capture.read_text());quality['capture']=s;den=s['received_frames']+s['camera_frame_number_gaps'];quality['camera_counter_gap_fraction']=s['camera_frame_number_gaps']/den if den else None
    (run/'quality.json').write_text(json.dumps(quality,indent=2,allow_nan=False))
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,ax=plt.subplots(3,1,figsize=(10,8),sharex=True);t=host-host[0]
    ax[0].plot(t[1:],np.diff(host)*1000,lw=.5);ax[0].set_ylabel('Receive interval ms')
    ax[1].plot(t,valid.astype(int));ax[1].set_ylabel('Dual marker valid')
    for name in ('base','platform'):
        ax[2].plot(t,[np.nan if r['boards'][name]['reprojection_error'] is None else r['boards'][name]['reprojection_error'] for r in rows],label=name)
    ax[2].set_ylabel('Reprojection RMS px');ax[2].set_xlabel('Host elapsed s');ax[2].legend();fig.tight_layout();fig.savefig(run/'quality.png');plt.close(fig)
    if metric and valid.sum()>1:
        mats=np.array([r['T_base_marker_platform_marker'] for r in rows if r['marker_validity']]);rot=Rotation.from_matrix(mats[:,:3,:3]);rot=(rot.mean().inv()*rot).as_rotvec()
        fig,ax=plt.subplots(2,1,figsize=(10,6),sharex=True)
        ax[0].plot(t[valid],(mats[:,:3,3]-mats[:,:3,3].mean(0))*1000);ax[0].set_ylabel('Relative XYZ deviation mm')
        ax[1].plot(t[valid],np.rad2deg(rot));ax[1].set_ylabel('Relative rotation log deg');ax[1].set_xlabel('Host elapsed s');fig.tight_layout();fig.savefig(run/'static_pose.png');plt.close(fig)
    return quality
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('run');a=p.parse_args();print(json.dumps(analyze(a.run),indent=2))
