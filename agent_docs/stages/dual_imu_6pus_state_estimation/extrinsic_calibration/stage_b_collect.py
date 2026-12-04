"""Future Stage B entry: existing publishers only, never starts any controller.

Run AFTER operator has fixed the relative configuration and disabled world
stabilization via its existing interface. This script does neither mechanically.
"""
import sys,time
from pathlib import Path
HERE=Path(__file__).resolve().parent;ROOT=HERE.parents[3]
sys.path.insert(0,str(ROOT/'bone_ws/src/pus6_state_estimation'))


def main():
    import rclpy
    from pus6_state_estimation.collector import Collector
    from pus6_state_estimation.recording import save_json
    rclpy.init();node=None;reason='duration_elapsed'
    try:
        node=Collector();time.sleep(.5)
        node.metadata['calibration']=dict(stage='B',source='existing publishers only',
            relative_mechanical_lock='operator responsibility; inspect actual six-axis FK offline',
            world_stabilization='must already be disabled; no control command sent',
            motor_owner_started=False,imu_owner_started=False)
        save_json(node.session/'metadata.json',node.metadata)
        end=time.monotonic()+node.parameters['duration_s']
        while rclpy.ok() and time.monotonic()<end:
            rclpy.spin_once(node,timeout_sec=.03)
            if node.writer.error:reason='writer_error';break
    except KeyboardInterrupt:reason='interrupted'
    finally:
        summary=node.finish(reason) if node else None
        if node:node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
    return 0 if summary and summary['recording_complete'] else 2


if __name__=='__main__':raise SystemExit(main())
