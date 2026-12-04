"""Instrument the original JointPositionServoCore without editing its cycle body."""
from importlib.util import module_from_spec, spec_from_file_location
import json
import os
from pathlib import Path
from runpy import run_path
import sys
import time

from . import __path__ as force_paths
from .process_recording import AsyncRecords
from a082_slot import ACTIVE_START, SnapshotSlot

here = Path(__file__).resolve()
# The native UART child puts its script directory (including its own
# protocol.py) first. Load the original Shadow contract by exact path.
a08_protocol = here.parents[2].with_name("ccsv_online_v2_2_a08") / "protocol.py"
freshness = run_path(str(a08_protocol))["freshness"]
for directory in force_paths:
    candidate = Path(directory, here.name).resolve()
    if candidate != here and candidate.is_file():
        spec = spec_from_file_location("pus6_force_control._a082_stock_child", candidate)
        stock = module_from_spec(spec)
        sys.modules[spec.name] = stock
        spec.loader.exec_module(stock)
        break
else:
    raise ImportError("A08.2 requires the installed original Force child")


class JointPositionServoCore(stock.JointPositionServoCore):
    def __init__(self, config, bus=None):
        self.slot = SnapshotSlot(os.environ["PUS6_A082_SLOT"])
        try:
            super().__init__(config, bus)
        except BaseException:
            self.slot.close()
            raise
        self.shadow_log = AsyncRecords(self.out)
        self.shadow_stable = False

    def cycle(self, expected_ns, hold_for_ipc_backlog=False):
        start = time.monotonic_ns()
        phase = self.slot.phase_at(start)
        if phase == "shadow_on":
            read_start = time.monotonic_ns()
            payload, received, available, reason = self.slot.read_at(start)
            read_ns = time.monotonic_ns()-read_start
        else:
            payload = received = available = read_ns = reason = None
        result = super().cycle(expected_ns, hold_for_ipc_backlog=hold_for_ipc_backlog)
        core_end = time.monotonic_ns()
        motion = result.get("motion")
        if not motion:
            return result
        if not self.shadow_stable and motion["phase"] == "stabilize":
            self.slot.set(ACTIVE_START, start)
            self.shadow_stable = True
        snapshot = None
        if payload is not None:
            try:
                snapshot = json.loads(payload)
                reason = freshness(snapshot, start)
            except (ValueError, TypeError, KeyError):
                reason = "invalid_snapshot"
                snapshot = None
        # Log the exact copied bytes' values. The observer join is only a
        # provenance check and supplies independent ground-truth feedback.
        row = dict(
            uart_cycle_sequence=motion["uart_cycle_sequence"],
            pid_input_cycle_seq=motion["pid_input_cycle_seq"],
            pid_input_rx_ns=motion["pid_input_rx_ns"], source=motion["source"],
            force_phase=motion["phase"], phase_elapsed_s=motion["phase_elapsed_s"],
            experiment_phase=phase, expected_start_ns=expected_ns, cycle_start_ns=start,
            stock_cycle_start_ns=motion["target_timestamp_ns"], stock_return_ns=core_end,
            snapshot_read_ns=read_ns, snapshot_receive_ns=received,
            snapshot_available_ns=available, snapshot=snapshot,
            state_age_ns=start-snapshot["stamp_ns"] if snapshot is not None else None,
            valid=phase == "shadow_on" and reason is None and snapshot is not None,
            reason=reason)
        row["cycle_end_ns"] = time.monotonic_ns()
        self.shadow_log.submit("a082_force_cycles.jsonl", row)
        return result

    def close(self, reason="shutdown"):
        if self.closed:
            return
        try:
            super().close(reason)
        finally:
            health = self.shadow_log.close()
            self.slot.close()
            (self.out/"a082_force_recording.json").write_text(json.dumps(health)+"\n")
