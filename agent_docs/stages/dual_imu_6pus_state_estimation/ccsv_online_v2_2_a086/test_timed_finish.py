"""Exercise the timed exit with the original three-process Mock UART owner."""
from pathlib import Path
import json
import sys

ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(ROOT/"bone_ws/src/pus6_force_control/test"))
from test_mode3_three_process import configuration
from pus6_force_control.mode3_dual_imu import DualImuPlan, DualImuMotionConfig, SyntheticImuSource
from pus6_force_control.dual_imu_attitude import load_attitude_parameters
from pus6_force_control.mode3_process_runtime import run


class MockRunoutPlan(DualImuPlan):
    supports_runout = True
    runout_timeout_s = 1
    runout_complete = False

    def target(self, phase, elapsed_s):
        if phase == "runout":
            self.runout_complete = elapsed_s >= .04
            return super().target("final_hold", elapsed_s)
        return super().target(phase,elapsed_s)


def test_timed_finish_after_runout(tmp_path):
    config = dict(configuration(tmp_path),finish_after_runout=True)
    result = run(config,DualImuMotionConfig(),source=SyntheticImuSource(duration_s=.12,amplitude_deg=0.),
                 parameters=load_attitude_parameters(),axes=("roll","pitch","yaw"),duration=.12,
                 plan_factory=MockRunoutPlan)
    assert result["outcome"] == "motion_complete"
    assert result["hardware_write_count"] == 0
    assert result["serial_closed"] and result["all_mode0_exit_confirmed"]
    assert [r["phase"] for r in result["stages"]] == ["initial_hold","stabilize","runout"]
    assert result["stages"][1]["elapsed_s"] >= .12
    assert result["stages"][2]["elapsed_s"] >= .04
    terminal = json.loads((tmp_path/"force_shutdown.json").read_text())
    assert terminal["reason"] == "normal_exit"
    assert terminal["position_hold_confirmed"] and terminal["source"] == "MOCK"
    assert not terminal["hardware_stop_confirmed"]
