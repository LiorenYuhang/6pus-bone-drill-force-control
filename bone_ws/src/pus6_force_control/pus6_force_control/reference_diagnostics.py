"""Bounded control IPC view; full reference diagnostics stay in async logs."""
def imu_timing_view(sample):
    return dict(sample_ns=sample['sample_ns'],now_ns=sample.get('now_ns'),
        base_timing=dict(latest_rx_ns=sample.get('base_timing',{}).get('latest_rx_ns',sample['sample_ns'])),
        platform_timing=dict(latest_rx_ns=sample.get('platform_timing',{}).get('latest_rx_ns',sample['sample_ns'])))

def compact_reference_diagnostics(full):
    keys=('status','stage_d_mode','stage_e_mode','stage_d_elapsed_s','translation_handover_complete','reference_velocity_m_s',
        'reference_acceleration_m_s2','reference_governor','reference_saturated','coordinated_pose_m_rad','coordinated_progress',
        'coordinate_solver_iterations','coordinate_solver_work_ns','coordinate_solver_budget_exits','runout_complete')
    result={k:full[k] for k in keys if k in full}
    result['imu']=imu_timing_view(full['imu'])
    if 'latest_imu' in full:result['latest_imu']=imu_timing_view(full['latest_imu'])
    result['full_diagnostics_storage']='parent_reference_details.jsonl, join by command_seq'
    return result
