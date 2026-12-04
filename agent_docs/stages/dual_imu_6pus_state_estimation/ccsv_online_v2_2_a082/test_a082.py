"""Software-only checks with packets from the recorded A08.1 hardware run."""
import json
from pathlib import Path
import sys
import time

import pytest

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE/"overlay")]
from analyze_a082 import choose_phases, verified_cycles
from a082_slot import (AVAILABLE, GENERATION, OFF_AFTER, OFF_BEFORE, PHASE,
                       STARTING, SnapshotSlot, WINDOW_END, WINDOW_START)

HISTORICAL = HERE.parents[3]/("results/dual_imu_6pus_state_estimation/"
                           "ccsv_a081_live_static_readonly_20261202_235908_385458/static")


@pytest.fixture
def snapshot():
    with (HISTORICAL/"observer/snapshots.jsonl").open() as file:
        return next(v for line in file if (v := json.loads(line))["packet"]["shadow_valid"])


def test_slot_and_cutoff(tmp_path, snapshot):
    writer = SnapshotSlot(tmp_path/"slot", create=True)
    reader = SnapshotSlot(tmp_path/"slot")
    try:
        raw = json.dumps(snapshot["packet"]).encode()
        received = time.monotonic_ns()
        writer.publish(raw, received)
        data, arrival, commit, reason = reader.read_at(time.monotonic_ns())
        assert data == raw and arrival == received and commit >= received and reason is None
        assert reader.read_at(commit-1)[-1] == "snapshot_after_cycle_start"
        writer.set(AVAILABLE, 0)
        assert reader.read_at(time.monotonic_ns())[-1] == "snapshot_after_cycle_start"
        writer.set(GENERATION, 3)
        assert reader.read_at(time.monotonic_ns())[-1] == "snapshot_write_in_progress"
    finally:
        reader.close()
        writer.close()


def test_phase_boundaries(tmp_path):
    slot = SnapshotSlot(tmp_path/"slot", create=True)
    try:
        slot.set(PHASE, OFF_BEFORE)
        assert slot.phase_at(98) == "off_before"
        slot.set(PHASE, STARTING)
        slot.set(WINDOW_START, 100)
        slot.set(WINDOW_END, 130)
        assert [slot.phase_at(t) for t in (99,100,129,130)] == [
            "transition", "shadow_on", "shadow_on", "transition"]
        slot.set(PHASE, OFF_AFTER)
        assert slot.phase_at(131) == "off_after"
    finally:
        slot.close()


def test_verified_provenance_and_stale(snapshot):
    from protocol import freshness
    packet = snapshot["packet"]
    received = snapshot["receive_ns"]
    start = received+1000
    key = packet["shadow_sequence"]
    reason = freshness(packet, start)
    row = dict(uart_cycle_sequence=10, cycle_start_ns=start, stock_cycle_start_ns=start+1,
               stock_return_ns=start+3, cycle_end_ns=start+4, source="REAL_HARDWARE",
               snapshot_receive_ns=received, snapshot_available_ns=received+500,
               snapshot=packet, reason=reason, valid=reason is None,
               state_age_ns=start-packet["stamp_ns"])
    native = {10:dict(cycle_start_ns=start+1, cycle_end_ns=start+2)}
    actual, count = verified_cycles([row], {key:snapshot}, native)
    assert actual[0]["snapshot_sequence"] == key
    assert actual[0]["consume_ns"] == start and count == int(reason is not None)
    with pytest.raises(ValueError, match="provenance"):
        verified_cycles([dict(row,snapshot_available_ns=start+1)], {key:snapshot}, native)
    with pytest.raises(ValueError, match="freshness"):
        verified_cycles([dict(row,valid=not row["valid"])], {key:snapshot}, native)
    with pytest.raises(ValueError, match="original Force"):
        verified_cycles([dict(row,stock_cycle_start_ns=start)], {key:snapshot}, native)


def test_force_hook_keeps_result_and_arguments(tmp_path, snapshot, monkeypatch):
    from pus6_force_control import mode3_process_child as module

    slot = SnapshotSlot(tmp_path/"slot", create=True)
    assert issubclass(module.JointPositionServoCore, module.stock.JointPositionServoCore)
    expected = dict(motion=dict(uart_cycle_sequence=3, pid_input_cycle_seq=2,
                                pid_input_rx_ns=[1]*6, source="SOFTWARE_TEST",
                                phase="stabilize", phase_elapsed_s=9))
    calls, records = [], []
    def stock_cycle(self, expect, hold_for_ipc_backlog):
        calls.append((expect, hold_for_ipc_backlog))
        expected["motion"]["target_timestamp_ns"] = time.monotonic_ns()
        return expected

    from types import SimpleNamespace
    monkeypatch.setattr(module.stock.JointPositionServoCore, "cycle", stock_cycle)
    core = module.JointPositionServoCore.__new__(module.JointPositionServoCore)
    core.slot, core.shadow_stable = slot, False
    core.shadow_log = SimpleNamespace(submit=lambda name, row: records.append((name,row)))
    slot.set(PHASE, OFF_BEFORE)
    try:
        assert core.cycle(12345, True) is expected
        assert calls == [(12345,True)] and records[0][1]["experiment_phase"] == "off_before"
        slot.set(PHASE, STARTING)
        now = time.monotonic_ns()
        slot.set(WINDOW_START, now)
        slot.set(WINDOW_END, now+1_000_000_000)
        slot.publish(json.dumps(snapshot["packet"]).encode(), now)
        assert core.cycle(12346, False) is expected
        assert records[-1][1]["snapshot"] == snapshot["packet"]
        assert records[-1][1]["snapshot_read_ns"] >= 0
        assert calls[-1] == (12346,False)
    finally:
        slot.close()


def test_only_matched_stabilize_windows():
    ms = 1_000_000
    rows = [
        dict(experiment_phase="off_before", force_phase="initial_hold", cycle_start_ns=0),
        dict(experiment_phase="off_before", force_phase="stabilize", cycle_start_ns=20*ms),
        dict(experiment_phase="shadow_on", force_phase="stabilize", cycle_start_ns=40*ms),
        dict(experiment_phase="off_after", force_phase="stabilize", cycle_start_ns=60*ms),
        dict(experiment_phase="off_after", force_phase="stabilize", cycle_start_ns=90*ms),
    ]
    groups = choose_phases(rows, .02, 30*ms, 50*ms)
    assert all(len(group)==1 for group in groups.values())
    with pytest.raises(ValueError, match="outside"):
        choose_phases(rows, .02, 45*ms, 50*ms)


def test_child_import_path_survives_original_bootstrap(tmp_path):
    # Reproduce the Parent's bootstrap and its child's separate interpreter.
    import subprocess
    from run_a082 import force_environment

    code = '''
import os, sys, subprocess
from pathlib import Path
sys.path.insert(0, str(Path(sys.argv[1])))
import force_entry
import pus6_motor_driver.j14_process_uart
force_entry.prioritize_child_adapter()
subprocess.run([sys.executable, "-c",
    "import protocol; assert 'pus6_motor_driver' in protocol.__file__; "
    "import pus6_force_control.mode3_process_child as m; "
    "assert m.JointPositionServoCore.__module__ == m.__name__; "
    "assert m.stock.__file__.endswith('/pus6_force_control/mode3_process_child.py'); "
    "assert '/ccsv_online_v2_2_a082/overlay/' in m.__file__"],
    cwd=Path(pus6_motor_driver.j14_process_uart.__file__).parent, check=True)
'''
    subprocess.run([sys.executable, "-c", code, str(HERE)],
                   env=force_environment(tmp_path/"slot"), check=True)
