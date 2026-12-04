"""Check delayed anchor application without calling any ROS or hardware code."""
from collections import deque
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "ccsv_online_v2_1_rt"))
import bootstrap_v2
sys.path.insert(0, str(HERE.parent / "ccsv_online_v2_acceptance"))

from core_acceptance import Target, joint, ts
from encoder_worker import EncoderWorker
import numpy as np
from online_estimator_v2 import CcsvOnlineEstimatorV2, _AnchorSnapV2


class Candidate(Target):
    def __init__(self):
        self.version = 2
        self.estimator = CcsvOnlineEstimatorV2
        self.snap = _AnchorSnapV2


def make_commit_only(live):
    # Exercise the exact commit path on a controlled schedule without IPC sleeps.
    worker = EncoderWorker.__new__(EncoderWorker)
    worker.est = live
    worker.journal = deque(maxlen=512)
    worker.apply_count = worker.too_late = 0
    return worker


def test_delayed_commit_matches_synchronous_state_after_catchup():
    fixture = Candidate()
    live, synchronous = fixture.build(), fixture.build()
    bridge = make_commit_only(live)
    prior_anchor = live._anchor.anchor_ns
    event = joint(168, 9, rx=[ts(164)] * 3 + [ts(166)] * 3)
    slots = live._imu_latest.copy()
    synchronous.on_joint_feedback(event)
    anchor = synchronous._anchor
    assert anchor.anchor_ns == ts(168)
    for side, ms, rate in [("P", 169, 0.1), ("B", 170, -0.1), ("P", 174, 0.12), ("B", 175, -0.12)]:
        fixture.gyro(synchronous, side, ms, change=rate)
        packet = fixture.gyro(live, side, ms, change=rate)
        if packet:
            assert packet["anchor_ns"] == prior_anchor
        bridge.remember("imu", live._event_ns)
    bridge._commit(ts(168), slots, anchor, False, synchronous._cred,
                   synchronous._last_res_um, synchronous._last_res_rms_um)
    output = fixture.gyro(live, "B", 180, change=-0.13)
    expected = fixture.gyro(synchronous, "B", 180, change=-0.13)
    assert output["anchor_ns"] == expected["anchor_ns"] == ts(168)
    assert output["state_valid"] and bridge.apply_count == 1
    for f in ("p_BP_m", "quat_BP_xyzw", "q_pred_m", "w_cv", "w_rot", "w_trans"):
        np.testing.assert_allclose(output[f], expected[f], rtol=0, atol=1e-13)


def test_stale_async_result_cannot_refresh_encoder_age():
    fixture = Candidate()
    live, synchronous = fixture.build(), fixture.build()
    bridge = make_commit_only(live)
    old = live._anchor
    slots = live._imu_latest.copy()
    synchronous.on_joint_feedback(joint(168, 9, rx=[ts(164)] * 6))
    live.on_watchdog_tick(ts(330))
    bridge._commit(ts(168), slots, synchronous._anchor, False, synchronous._cred,
                   synchronous._last_res_um, synchronous._last_res_rms_um)
    assert live._anchor is old and bridge.too_late == 1
    fixture.gyro(live, "P", 333)
    pkt = fixture.gyro(live, "B", 336)
    assert pkt["encoder_stale"] and not pkt["state_valid"]
