"""Offline regressions for the Online-2.1 A01/A02 candidate."""
from dataclasses import replace
import json
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from online_estimator_v2 import CcsvOnlineEstimatorV2, _AnchorSnapV2

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "ccsv_online_v2_acceptance"))
from core_acceptance import CASES, Target, history, joint, packet_contract, ts


class Candidate(Target):
    def __init__(self):
        self.version = 2
        self.estimator = CcsvOnlineEstimatorV2
        self.snap = _AnchorSnapV2


@pytest.fixture
def target():
    return Candidate()


@pytest.mark.parametrize("case", [name for name in CASES if name.startswith(("A01_", "A02_"))])
def test_frozen_phase1_contract(target, case):
    CASES[case](target)


def test_rejected_joint_preserves_all_sources_and_accepts_next_valid_batch(target):
    est = target.build()
    before = history(est)
    axis_lengths = [len(axis.samples) for axis in est.geo.axes]
    accepted = est.stats["joint_in"]
    # Isolate sequence identity and per-axis identity: the other fields advance.
    est.on_joint_feedback(joint(170, 8, rx=[ts(168)] * 6))
    est.on_joint_feedback(joint(175, 9, rx=[ts(158)] + [ts(173)] * 5))
    # Rejected future or malformed callback stamps cannot consume seq 9.
    bad_ready = joint(650, 9)
    bad_ready["monotonic_ns"] = float("inf")
    est.on_joint_feedback(bad_ready)
    est.on_joint_feedback(joint(500, 9, rx=[ts(159)] + [ts(499)] * 5))
    assert history(est) == before
    assert [len(axis.samples) for axis in est.geo.axes] == axis_lengths
    assert est.stats["joint_in"] == accepted
    assert est._event_ns == ts(160)
    target.gyro(est, "P", 180)
    target.gyro(est, "B", 180)
    est.on_joint_feedback(joint(180, 9))
    assert est._anchor.anchor_ns == ts(180)
    assert est.stats["joint_in"] == accepted + 1


def test_imu_source_identity_age_and_arrival_are_separate(target):
    est = target.build()
    g = est._imu_latest["P"][1]
    a = est._imu_latest["P"][2]
    # An older publisher identity cannot be made fresh by restamping.
    est.on_imu("P", ts(163), g, a, available_ns=ts(166), source_id_ns=901)
    # The fixture had previously used source timestamps as identity.
    assert est._imu_latest["P"][0] == ts(160)
    identity = ts(163)
    est.on_imu("P", ts(163), g, a, available_ns=ts(166), source_id_ns=identity)
    before = est._live_raw
    for source, ready, packet_id in (
        (167, 170, identity),           # duplicate publisher stamp, retimed
        (168, 171, identity - 1),       # out of order publisher stamp
        (175, 172, ts(175)),            # source lies after arrival
        (170, 196, ts(170)),            # sample arrived past freshness limit
        (164, 165, ts(164)),            # late behind the global event cursor
    ):
        assert est.on_imu("P", ts(source), g, a,
                          available_ns=ts(ready), source_id_ns=packet_id) is None
    assert est._last_imu_source["P"] == identity and est._live_raw is before
    assert est._event_ns == ts(166)
    assert est._imu_ring[-1][0] == ts(166)
    pkt = target.gyro(est, "B", 170)
    assert pkt["state_valid"] and pkt["stamp_ns"] == ts(170)
    assert pkt["imu_age_ms"] == 7.0


def test_score_independent_of_other_axis_query_and_later_imu(target):
    def first_axis(other_ms, later_change):
        est = target.build()
        an = replace(est._anchor, cred_at_anchor=replace(est._cred, w_rot=1.0, w_trans=1.0))
        for ms in range(165, 201, 5):
            change = 0.4 if ms <= 180 else later_change
            target.gyro(est, "B", ms, change=-change)
            target.gyro(est, "P", ms, change=change)
        times = np.array([ts(174)] + [ts(other_ms)] * 5)
        info = est._verify_interval(an, ts(201), times, an.q_hold)
        return next(s for s in info["scored"] if s["axis"] == 0)

    control = first_axis(174, 0.4)
    for other in (171, 173, 179, 200):
        result = first_axis(other, -0.8)
        assert result["q_iner"] == control["q_iner"]
        assert result["q_ccsv"] == control["q_ccsv"]


def test_earlier_score_survives_later_missing_imu(target):
    est = target.build()
    anchor = est._anchor
    for ms in (165, 170):
        target.gyro(est, "B", ms)
        target.gyro(est, "P", ms)
    info = est._verify_interval(anchor, ts(205), np.array([ts(170)] + [ts(201)] * 5), anchor.q_hold)
    assert [s["axis"] for s in info["scored"]] == [0]
    assert est._last_res_um[1:] == [None] * 5


@pytest.mark.parametrize("bad", [float("inf"), float("nan"), 12.5, 1 << 63, True])
def test_bad_timestamps_do_not_advance_input_cursors(target, bad):
    est = target.build()
    ev = joint(180, 9, rx=[bad] + [ts(178)] * 5)
    assert est.on_joint_feedback(ev) is None
    assert est.on_imu("B", bad, np.zeros(3), np.zeros(3)) is None
    assert est._event_ns == est._last_joint_ns == ts(160)
    assert est._last_uart_seq == 8


def test_imu_gap_recovery_restarts_at_current_time(target):
    est = target.build()
    lost = est.on_watchdog_tick(ts(190))
    packet_contract(lost)
    assert not lost["state_valid"] and lost["imu_stale"]
    assert lost["w_rot"] == lost["w_trans"] == 0
    assert est._live_state is None and est._live_cur_ns == ts(190)
    target.gyro(est, "P", 194, change=0.5)
    target.gyro(est, "B", 195)
    assert est._live_cur_ns == ts(195)
    # The recovered gyro was unavailable during the gap.
    np.testing.assert_allclose(est._live_rot_d, est._anchor.R0, atol=1e-12)
    recovered = target.gyro(est, "B", 200)
    assert recovered["state_valid"]


def test_encoder_age_is_measured_from_oldest_source(target):
    est = target.build()
    # A batch still eligible at arrival has almost exhausted its hold window.
    est.on_joint_feedback(joint(300, 9, rx=[ts(161)] * 6))
    assert est._anchor.anchor_ns == ts(300)
    target.gyro(est, "B", 305)
    target.gyro(est, "P", 310)
    pkt = target.gyro(est, "B", 312)
    packet_contract(pkt)
    assert pkt["encoder_age_ms"] == 151
    assert pkt["encoder_stale"] and not pkt["state_valid"]
    assert not pkt["imu_stale"]
    assert pkt["w_cv"] == pkt["w_rot"] == pkt["w_trans"] == 0


def test_dual_imu_and_encoder_recover_after_complete_timeout(target):
    est = target.build()
    stale = est.on_watchdog_tick(ts(350))
    assert stale["encoder_stale"] and stale["imu_stale"] and not stale["state_valid"]
    resumed_ms = 360
    recovered = None
    for ms in range(resumed_ms, resumed_ms + 51, 5):
        target.gyro(est, "P", ms)
        if ms % 20 == 0:
            est.on_joint_feedback(joint(ms, ms // 20))
        packet = target.gyro(est, "B", ms)
        if packet is not None and packet["state_valid"]:
            recovered = packet
            break
    packet_contract(recovered)
    assert recovered["stamp_ns"] - ts(resumed_ms) <= 50_000_000
    assert not recovered["encoder_stale"] and not recovered["imu_stale"]
    assert recovered["ik_valid"]


@pytest.mark.parametrize("nonfinite", [False, True])
def test_persistent_anchor_ik_failure_freezes_consistent_state(target, monkeypatch, nonfinite):
    est = target.build()
    anchor = est._anchor
    before = history(est)
    ik = est.kin.inverse_kinematics

    def fail(*_args, **_kwargs):
        if nonfinite:
            return np.full(6, np.nan)
        raise ValueError("injected IK fault")

    monkeypatch.setattr(est.kin, "inverse_kinematics", fail)
    for ms in (180, 200):
        target.gyro(est, "P", ms, change=0.4)
        est.on_joint_feedback(joint(ms, ms // 20))
        pkt = target.gyro(est, "B", ms)
        packet_contract(pkt)
        assert not pkt["ik_valid"] and not pkt["state_valid"]
        assert pkt["w_cv"] == pkt["w_rot"] == pkt["w_trans"] == 0
        np.testing.assert_array_equal(pkt["p_BP_m"], anchor.p0)
        np.testing.assert_allclose(Rotation.from_quat(pkt["quat_BP_xyzw"]).as_matrix(), anchor.R0)
        np.testing.assert_array_equal(pkt["q_pred_m"], anchor.q_hold)
    assert history(est) == before
    monkeypatch.setattr(est.kin, "inverse_kinematics", ik)
    target.gyro(est, "P", 220)
    est.on_joint_feedback(joint(220, 11))
    assert target.gyro(est, "B", 220)["state_valid"]
    assert est._anchor.anchor_ns == ts(220)


def test_missing_ik_prediction_never_enters_verifier(target, monkeypatch):
    est = target.build()
    anchor = est._anchor
    target.gyro(est, "B", 165)
    target.gyro(est, "P", 165)
    before = history(est)

    def fail(*_args):
        raise ValueError("injected scoring IK fault")

    monkeypatch.setattr(est.kin, "inverse_kinematics", fail)
    assert est._verify_interval(anchor, ts(175), np.full(6, ts(170)), anchor.q_hold) is None
    assert history(est) == before


def test_ros_imu_callback_preserves_stamp_and_publishes_strict_json(target, monkeypatch):
    pytest.importorskip("rclpy")
    pytest.importorskip("pus6_msgs.msg")
    import ccsv_online_ros2_node_v2 as node

    est = target.build()
    emitted, recorded = [], []
    fake = SimpleNamespace(
        args=SimpleNamespace(sim_imu_jitter_ms=0.0, sim_drop_imu=""),
        est=est, _in_fault_window=lambda _: False, _comp_ns=[], _out_stamps=[],
        _over_5ms=0, writer=SimpleNamespace(submit=recorded.append),
        pub=SimpleNamespace(publish=emitted.append))
    fake._emit_pkt = lambda pkt: node.CcsvOnlineBypassNodeV2._emit_pkt(fake, pkt)
    ros_offset = 500_000_000_000
    stamps = iter((ts(165), ts(170), ts(175), ts(180)))
    current = {"ns": 0}

    def monotonic_now():
        current["ns"] = next(stamps)
        return current["ns"]

    fake.get_clock = lambda: SimpleNamespace(
        now=lambda: SimpleNamespace(nanoseconds=current["ns"] + ros_offset))
    monkeypatch.setattr(node.time, "monotonic_ns", monotonic_now)
    message = node.Imu()
    message.header.stamp.sec, message.header.stamp.nanosec = divmod(ts(164) + ros_offset, 10**9)
    for _ in range(2):
        node.CcsvOnlineBypassNodeV2._on_imu(fake, "B", message)
    assert est._imu_latest["B"][0] == ts(164)
    assert est._event_ns == ts(165)
    assert est.stats["imu_ooo_or_dup"] == 1
    assert len(emitted) == len(recorded) == 1
    packet = json.loads(emitted[0].data, parse_constant=lambda c: pytest.fail(c))
    assert packet["hardware_write_count"] == 0
    assert packet["stamp_ns"] == ts(165) and packet["state_valid"]
    message.header.stamp.sec, message.header.stamp.nanosec = divmod(ts(176) + ros_offset, 10**9)
    node.CcsvOnlineBypassNodeV2._on_imu(fake, "P", message)
    assert est._imu_latest["P"][0] == ts(160)
    assert est.stats["imu_source_age_rejected"] == 1
