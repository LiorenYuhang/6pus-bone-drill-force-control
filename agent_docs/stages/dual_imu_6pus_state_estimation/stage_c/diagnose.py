"""Specific velocity/time-path evidence, not a new whole-repository audit."""
import argparse
from reuse_c import *
from initialization import endpoint_from_mechanical
from model import mechanical
from visual_bridge import inventory

def run(out):
    out.mkdir(parents=True,exist_ok=False);b=bundle();e=extrinsics(b);results={}
    paths=dict(e0='e0_20261126_140308_600495',m1='M1_regression_20261127_123150',stage_a='extrinsic_calibration/A_rx_batch_real_20261127_223300',stage_b='extrinsic_calibration/B_rigid_real_20261128_01')
    for name,path in paths.items():
        data=load(ROOT/'results/dual_imu_6pus_state_estimation'/path);base=ROOT/'results/dual_imu_6pus_state_estimation/eskf21_calibrated_20261128_02'/name
        z=np.load(base/'eskf21/states.npz');dt=np.diff(z['stamp_ns'])*1e-9;defect=np.diff(z['p'],axis=0)/dt[:,None]-.5*(z['v'][1:]+z['v'][:-1])
        fk=[json.loads(l) for l in (base/'fk_observations.jsonl').read_text().splitlines()];first=fk[0];slots=Slots()
        for key,rows in [('B',data.base),('P',data.platform)]:
            for r in rows:
                if r['monotonic_ns']>first['stamp']:break
                slots.ingest(key,r)
        raw,age,source=slots.sample(first['stamp']);init=None
        if all(raw[k] is not None for k in ['gB','gP']):
            state=endpoint_from_mechanical(first['p'],np.array(first['R']),np.zeros(3),raw,b)
            corrected=mechanical(state,e,raw)[2];state.w[:]=0;incorrect=mechanical(state,e,raw)[2]
            init=dict(first_fk_stamp_ns=first['stamp'],zero_mechanical_velocity_assumption_only_for_this_initialization_diagnostic=True,
                old_w_zero_implied_velocity_m_s=incorrect,physically_initialized_velocity_m_s=corrected)
        results[name]=dict(p_dot_v_defect_rms_mm_s=rms(defect)*1000,
            bias_initial=z['bias'][0],bias_final=z['bias'][-1],old_replay_time_offsets_applied=False,
            maximum_per_axis_scan_span_ms=max((max(r['raw']['per_axis_rx_done_monotonic_ns'])-min(r['raw']['per_axis_rx_done_monotonic_ns']))*1e-6 for r in data.joints),
            velocity_initialization=init)
    results['visual_reference']=inventory()
    results['rotation_acceleration_sensitivity']=dict(tilt_error_deg=.1,gravity_projection_error_m_s2=9.80665*np.sin(np.deg2rad(.1)),one_20ms_prediction_velocity_error_mm_s=9.80665*np.sin(np.deg2rad(.1))*.02*1000,
        scope='sensitivity calculation, not measured root-cause decomposition')
    results['conclusions']=dict(proven=['old full replay initializes transport w=0, which is not mechanical pdot=0 under rotating Base',
        'pose injection changes output p without an equivalent continuous pdot trajectory',
        'stored host offsets are not used by old causal replay',
        'current saved visual dataset contains no mechanical reference'],
        contributors=['attitude error times gravity','host RX delay and serial scan age','causal angular-acceleration/lever-arm noise','conditional IMU process-noise model mismatch'],
        unknown=['individual contribution to residuals without independent motion truth','device sampling epochs and true device latency'])
    save(out/'evidence.json',results);return results

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--out',type=Path,required=True);a=p.parse_args();run(a.out)
