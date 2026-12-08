"""Dual-IMU Parent; J14 ProcessClient owns the UART Child and Feedback Bridge."""
from dataclasses import asdict
import json
from pathlib import Path
import signal
import time
import numpy as np

from pus6_motor_driver.j14_process_uart import ProcessClient
from .mode3_dual_imu import DualImuPlan, DualImuMotionConfig
from .z_position_motion import pid_config, slider_to_steps
from .mode3_process_policy import PID_OVERRIDES, force_limits, policy_summary


def run(config,settings,*,source,parameters,axes,duration,plan_factory=None):
    out=Path(config['output_dir']);stop=[False];handlers={};client=None;plan=None
    finish_after_stabilize=config.get('finish_after_stabilize',False)
    finish_request=out/'finish_request.json'
    parent_error=None;outcome=None;status=None;phase=None;phase_start=None;stages=[]
    perf=None;parent_recording=None
    if config.get('realtime_diagnostics',False):
        from .realtime_diagnostics import RealtimeDiagnostics
        perf=RealtimeDiagnostics(out,'parent')
    for sig in (signal.SIGINT,signal.SIGTERM):
        handlers[sig]=signal.signal(sig,lambda *_:stop.__setitem__(0,True))
    limits=force_limits()
    config=dict(config,joint_position_pid=True,production=True,feedback_bridge=True,
        enable_coordinated_handshake=True,telemetry_mode='production',telemetry_capacity_cycles=4096,
        max_servo_duration_s=0.,max_rate_g_s=None,max_current_ma=settings.max_current_ma,
        min_force_n=list(limits.min_force_n),max_force_n=list(limits.max_force_n),
        imu_age_limits_s=dict(base=parameters['max_base_imu_age_s'],platform=parameters['max_platform_imu_age_s']),
        motion_settings=asdict(settings))
    try:
        startup_ns=time.monotonic_ns()
        client=ProcessClient(config)
        if perf:perf.emit('startup',dict(event='parent_handshake_complete',start_ns=startup_ns,
            ns=time.monotonic_ns(),child_ready_ns=client.ready.get('t_child_ready_ns'),
            servo_start_ns=(getattr(client,'servo_started',None) or {}).get('servo_start_ns')))
        preparation_ns=time.monotonic_ns()
        plan=(plan_factory or DualImuPlan)(client.ready['positions'],settings,source=source,parameters=parameters,
            axes=axes,duration_s=duration,device_limits=client.ready['device_limits'])
        if perf:perf.emit('startup',dict(event='trajectory_plan_prepared',start_ns=preparation_ns,
            ns=time.monotonic_ns()))
        plan.pid_overrides=dict(plan.pid_overrides,**PID_OVERRIDES)
        summary=plan.summary()
        print(plan.console_plan(),flush=True)
        geometry=asdict(plan.geometry)
        geometry['path']=str(geometry['path'])
        (out/'motion_parent_configuration.json').write_text(json.dumps(dict(config=config,plan=summary,
            geometry=geometry, effective_pid=asdict(pid_config(plan)), output_policy=policy_summary()),indent=2)+'\n')
        last_console=0;last_phase=None;last_status_ns=time.monotonic_ns();first_publish=True
        last_joint_seq=-1
        next_tick=time.monotonic_ns()
        while True:
            begin=time.monotonic_ns()
            cpu_begin=time.process_time_ns() if perf else 0
            thread_begin=time.thread_time_ns() if perf else 0
            if stop[0] or (out/'stop_request.json').exists():
                outcome='operator_stopped';client.stop('operator_stopped');break
            for row in client.receive():
                if row.get('type')=='motion_status':status=row;last_status_ns=begin
            if (status and plan is not None and hasattr(plan,'ingest_joint_feedback')
                    and status.get('uart_cycle_sequence',-1)>last_joint_seq):
                last_joint_seq=status['uart_cycle_sequence']
                plan.ingest_joint_feedback(last_joint_seq,status['actual_positions_steps'],
                    status['per_axis_rx_done_monotonic_ns'],status['fault_codes'])
            received_ns=time.monotonic_ns() if perf else 0
            if client.proc.poll() is not None or client.stopped:
                raise RuntimeError(client.stop_reason or 'UART Child exited')
            if client.bridge_proc.poll() is not None:raise RuntimeError('Feedback Bridge exited')
            # Reuse J14's 1000 ms peer-health boundary; no new motion envelope.
            if begin-last_status_ns>1_000_000_000:raise RuntimeError('Feedback Bridge status timeout')
            # Initial hold starts when Mode 3 AND a fresh post-handover IMU/IK
            # vector are ready, not at the earlier process-start handshake.
            started=status.get('reference_ready_ns') if status else None
            if started and phase is None:
                phase='initial_hold';phase_start=started
                print('MODE3_CONFIRMED: six axes',flush=True)
            elapsed=(begin-phase_start)*1e-9 if phase_start else 0.
            if finish_after_stabilize and phase is not None:
                operator_finish=finish_request.exists()
                if operator_finish or (phase=='stabilize' and elapsed>=duration):
                    stages.append(dict(phase=phase,elapsed_s=elapsed,
                        end_reason='operator_finish' if operator_finish else 'duration_elapsed'))
                    outcome='motion_complete';client.stop('normal_exit');break
            if phase=='initial_hold' and elapsed>=1.:
                stages.append(dict(phase=phase,elapsed_s=elapsed));phase='stabilize';phase_start=begin;elapsed=0.
            elif phase=='stabilize' and elapsed>=duration:
                stages.append(dict(phase=phase,elapsed_s=elapsed))
                # Optional OUTER-reference runout; original plans retain the
                # original transition. No changes to Child/PID/UART protections.
                phase='runout' if getattr(plan,'supports_runout',False) else 'final_hold'
                phase_start=begin;elapsed=0.
            elif phase=='runout':
                if plan.runout_complete:
                    stages.append(dict(phase=phase,elapsed_s=elapsed))
                    if config.get('finish_after_runout',False):
                        outcome='motion_complete';client.stop('normal_exit');break
                    phase='final_hold';phase_start=begin;elapsed=0.
                elif elapsed>getattr(plan,'runout_timeout_s',6.):
                    raise RuntimeError('outer reference runout did not complete')
            elif phase=='final_hold':
                fk=status.get('fk') or {}
                if fk.get('phase')=='final_hold' and fk.get('hold_complete'):
                    stages.append(dict(phase=phase,elapsed_s=elapsed,settled=True))
                    outcome='motion_complete';client.stop('normal_exit');break
                if elapsed>=settings.settle_timeout_s:
                    raise RuntimeError('final_hold did not settle/hold within timeout')
            target_phase=phase or 'initial_hold'
            if target_phase!=last_phase:print('PHASE:',target_phase,flush=True);last_phase=target_phase
            reference_start_ns=time.monotonic_ns() if perf else 0
            pose,q=plan.target(target_phase,elapsed)
            reference_end_ns=time.monotonic_ns() if perf else 0
            diagnostics=plan.control_diagnostics
            if config.get('compact_reference_diagnostics',False):
                if perf is None:raise RuntimeError('full reference async recorder required for compact IPC')
                from .reference_diagnostics import compact_reference_diagnostics
                perf.emit('reference_details',dict(command_seq=client.seq,ns=time.monotonic_ns(),
                    attitude=diagnostics,target_request=plan.target_request,target_pose_m_rad=pose.tolist(),target_m=q.tolist()))
                diagnostics=compact_reference_diagnostics(diagnostics)
            command=dict(publish_ns=time.monotonic_ns(),target_m=q.tolist(),
                target_steps=slider_to_steps(q,plan.geometry).tolist(),target_pose_m_rad=pose.tolist(),
                phase=target_phase,phase_elapsed_s=elapsed,attitude=diagnostics,
                target_request=plan.target_request,pid_config=asdict(pid_config(plan)),
                observed_uart_cycle_sequence=status.get('uart_cycle_sequence') if status else None)
            command_ready_ns=time.monotonic_ns() if perf else 0
            client.update_joint_reference(command);client.send_state()
            if first_publish:
                if perf:perf.emit('startup',dict(event='first_reference_published',
                    ns=command['publish_ns'],send_done_ns=time.monotonic_ns()))
                first_publish=False
            send_done_ns=time.monotonic_ns() if perf else 0
            if status and status.get('target_pose_m_rad') and begin-last_console>=5_000_000_000:
                last_console=begin;fk=status.get('fk') or {};actual=fk.get('actual_pose_m_rad')
                print(f"[{target_phase} {elapsed:.1f}s] targetRPYdeg={np.rad2deg(status['target_pose_m_rad'][3:]).round(3).tolist()}"
                    f" FKdeg={np.rad2deg(actual[3:]).round(3).tolist() if actual else None}"
                    f" max|e|={status['max_error_steps']:.2f}steps Imax={status['max_current_ma']}mA",flush=True)
            work_end_ns=time.monotonic_ns()
            if config.get('fixed_parent_cadence',False):
                next_tick+=20_000_000
                now=time.monotonic_ns()
                if now-next_tick>=20_000_000:next_tick=now # no catch-up burst
                time.sleep(max(0.,(next_tick-now)*1e-9))
            else:time.sleep(max(0.,.02-(time.monotonic_ns()-begin)*1e-9))
            if perf:
                imu=command['attitude'].get('imu',{})
                stamps={name:imu.get(name+'_timing',{}).get('latest_rx_ns',imu.get('sample_ns')) for name in ('base','platform')}
                perf.cycle(dict(cycle_start_ns=begin,cycle_end_ns=time.monotonic_ns(),work_end_ns=work_end_ns,reference_start_ns=reference_start_ns,reference_end_ns=reference_end_ns,reference_publish_ns=command['publish_ns'],command_ready_ns=command_ready_ns,send_done_ns=send_done_ns,receive_done_ns=received_ns,imu_source_stamp=stamps,imu_age_ms={name:None if stamp is None else (command['publish_ns']-stamp)/1e6 for name,stamp in stamps.items()},process_cpu_time_ns=time.process_time_ns(),process_cpu_duration_ns=time.process_time_ns()-cpu_begin,thread_cpu_duration_ns=time.thread_time_ns()-thread_begin,ipc_queue_depth=None,command_seq=client.seq-1))
    except Exception as exc:
        parent_error=f'{type(exc).__name__}: {exc}';outcome='fault'
        if client:client.stop(parent_error)
        (out/'parent_fault.json').write_text(json.dumps(dict(error=parent_error,ns=time.monotonic_ns(),
            target_request=getattr(plan,'target_request',None),last_status=status),indent=2)+'\n')
    finally:
        if client:client.close()
        if perf:
            parent_recording=perf.close()
            (out/'parent_perf_health.json').write_text(json.dumps(parent_recording,indent=2)+'\n')
        for sig,handler in handlers.items():signal.signal(sig,handler)
    child_path=out/'motion_child_report.json'
    report=json.loads(child_path.read_text()) if child_path.exists() else dict(
        outcome='exit_unconfirmed',all_mode0_exit_confirmed=False,serial_closed=False,
        source='REAL_HARDWARE' if config['hardware_mode']=='active' else 'MOCK',
        hardware_write_count=None if config['hardware_mode']=='active' else 0,
        error='UART Child exited without a terminal report; physical stopping unconfirmed')
    child_outcome=report['outcome']
    if (out/'motion_bridge_report.json').exists():
        report['bridge_recording']=json.loads((out/'motion_bridge_report.json').read_text())
    recording_names=['recording','bridge_recording']
    if parent_recording is not None:
        report['parent_recording']=parent_recording
        recording_names.append('parent_recording')
    report['recording_complete']=all(report.get(name,{}).get('closed') is True and
        report.get(name,{}).get('dropped')==0 and report.get(name,{}).get('error') is None
        for name in recording_names)
    if (out/'fault_snapshot.json').exists():
        report['fault_timestamp_ns']=json.loads((out/'fault_snapshot.json').read_text())['fault_timestamp_ns']
    report.update(architecture='j14_three_process_joint_pid',stages=stages,
        plan=plan.summary() if plan else None,workspace_result=plan.workspace_result(outcome) if plan else None,
        parent_error=parent_error,child_returncode=client.proc.returncode if client else None,
        bridge_returncode=client.bridge_proc.returncode if client else None,
        force_policy=dict(normal_max_rate_g_s=None,exceptional_recovery_rate_g_s=[5000.]*6,pid_slew_delay_compensation=False))
    report['output_policy']=policy_summary()
    if parent_error and child_outcome!='fault':report.update(outcome='fault',error=parent_error)
    if not report['all_mode0_exit_confirmed']:report['outcome']='exit_unconfirmed'
    (out/'dual_imu_report.json').write_text(json.dumps(report,indent=2)+'\n')
    return report
