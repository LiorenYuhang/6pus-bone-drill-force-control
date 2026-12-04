"""Actual Stage E vs actual Stage D, with unequal manual-input caveat."""
import argparse
from reference import *
from analyze_run_v2 import analyze as review,read

def main():
    p=argparse.ArgumentParser();p.add_argument('--session',type=Path,required=True);p.add_argument('--out',type=Path,required=True);a=p.parse_args();a.out.mkdir(parents=True,exist_ok=False)
    previous=ROOT/'results/dual_imu_6pus_state_estimation/Stage_D_real_20261128_02'
    native=json.loads((a.session/'experiment_report.json').read_text())
    if not any(r['phase']=='final_hold' for r in read(a.session/'control/tracking.jsonl')):
        from analyze_partial import analyze
        result=analyze(a.session,a.out/'partial_review')
        print(json.dumps(serializable({k:result[k] for k in ['native','windows','intervals','constraints','runout_reached']}),indent=2));return
    try:new=review(a.session,a.out/'real_review',previous)
    except (StopIteration,ValueError) as exc:
        save(a.out/'partial_result.json',dict(native=native,analysis_error=repr(exc),hardware_write_count_this_analysis=0,
            interpretation='aborted/partial hardware run; no completed performance claim'));raise
    old=json.loads((ROOT/'results/dual_imu_6pus_state_estimation/Stage_D_analysis_20261128_02_v2/summary.json').read_text())
    keys=['position_tracking_rms_mm','rotation_tracking_rms_deg','shaper_rotation_deformation_rms_deg','joint_tracking_rms_steps',
        'current_max_ma','platform_quaternion_rms_deg','base_rotation_rms_deg']
    comparison=dict(interpretation='two REAL manual-input runs, not matched excitation; descriptive comparison only',
        stage_d={k:old['windows']['six_dof'][k] for k in keys},stage_e={k:new['windows']['six_dof'][k] for k in keys},
        original_pid_unchanged=native['pid']==old['native'].get('pid',native['pid']),hardware_write_count_this_analysis=0)
    # Compare the original effective PID directly, not an analyzer's reduced dict.
    comparison['original_pid_unchanged']=native['pid']==json.loads((previous/'experiment_report.json').read_text())['pid']
    save(a.out/'comparison.json',comparison)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    f,ax=plt.subplots(1,3,figsize=(13,4));x=np.arange(3)
    for c,key,labels,unit in zip(ax,['position_tracking_rms_mm','rotation_tracking_rms_deg','shaper_rotation_deformation_rms_deg'],['XYZ',['Rx','Ry','Rz'],['Rx','Ry','Rz']],['mm','deg','deg']):
        c.bar(x-.18,comparison['stage_d'][key],.36,label='Stage D run02');c.bar(x+.18,comparison['stage_e'][key],.36,label='Stage E real')
        c.set_xticks(x,labels);c.set_ylabel(unit);c.set_title(key.replace('_',' '),fontsize=9);c.grid(axis='y',alpha=.2)
    ax[0].legend(fontsize=8);f.suptitle('Real runs with different operator inputs: descriptive, not matched benchmark');f.tight_layout();f.savefig(a.out/'real_comparison.png',dpi=140);plt.close(f)
    print(json.dumps(serializable(comparison),indent=2))

if __name__=='__main__':main()
