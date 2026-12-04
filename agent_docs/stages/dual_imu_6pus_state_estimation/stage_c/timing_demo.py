"""Real Stage B host-offset sampling comparison; no sensor/ROS connection."""
import argparse
from reuse_c import *
from time_alignment import CausalEpochBuffer

def run(out,lag_ms=30.):
    out.mkdir(parents=True,exist_ok=False);b=bundle();data=load(ROOT/'results/dual_imu_6pus_state_estimation/extrinsic_calibration/B_rigid_real_20261128_01')
    from data import channel
    buffers={key:CausalEpochBuffer(int(b['time_offsets_s']['base_to_fk' if key.endswith('B') else 'platform_to_fk']*1e9)) for key in ['gB','gP','aB','aP']}
    events=sorted([(r['monotonic_ns'],'B',r) for r in data.base]+[(r['monotonic_ns'],'P',r) for r in data.platform]);history=[];invalid=0
    for stamp,sensor,row in events:
        for name,prefix in [('angular_velocity','g'),('linear_acceleration','a')]:
            value,valid=channel(row,name);buffers[prefix+sensor].push(stamp,stamp,value,valid)
        if sensor!='B':continue
        state=stamp-round(lag_ms*1e6);records=[buf.at(state,stamp) for buf in buffers.values()]
        if any(r is None for r in records):invalid+=1;continue
        history.append([state,stamp,*[r['source_stamp_ns'] for r in records],*[r['mapped_stamp_ns'] for r in records],*[r['data_age_ns'] for r in records],*[r['valid'] for r in records]])
    h=np.array(history,np.int64);np.savez_compressed(out/'timing.npz',data=h)
    save(out/'timing.json',dict(source=data.source,outputs=len(h),initial_unavailable=invalid,state_publish_lag_ms=lag_ms,
        age_mean_ms=np.mean(h[:,10:14],axis=0)/1e6,age_max_ms=np.max(h[:,10:14],axis=0)/1e6,
        invalid_current_counts=(len(h)-h[:,14:18].sum(axis=0)).tolist(),
        future_availability_count=int(np.sum(h[:,2:6]>h[:,1,None])),future_mapped_count=int(np.sum(h[:,6:10]>h[:,0,None])),
        channel_order=list(buffers),offsets=b['time_offsets_s'],hardware_write_count=0,
        scope='optional ZOH sampling demonstration, not estimator improvement or hardware sample clock validation; 30ms state lag explicit'))

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--out',type=Path,required=True);p.add_argument('--lag-ms',type=float,default=30.);a=p.parse_args();run(a.out,a.lag_ms)
