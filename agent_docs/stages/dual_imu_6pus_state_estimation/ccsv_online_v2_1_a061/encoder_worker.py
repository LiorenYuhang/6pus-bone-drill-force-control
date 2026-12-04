"""Bounded independent encoder evaluation and causal commit to the live estimator."""
from collections import deque
import multiprocessing as mp
import os
from queue import Empty
import time


def record_timing(trace, kind, function):
    def timed(*args, **kwargs):
        start, cpu = time.monotonic_ns(), time.thread_time_ns()
        try:
            return function(*args, **kwargs)
        finally:
            trace.append(dict(kind=kind, start_ns=start, end_ns=time.monotonic_ns(),
                              thread_cpu_ns=time.thread_time_ns() - cpu, tid=os.getpid()))
    return timed


def compute(input_queue, output_queue, calibration, geometry, history, affinity):
    from online_estimator_v2 import CcsvOnlineEstimatorV2

    if affinity is not None:
        os.sched_setaffinity(0, affinity)
    est = CcsvOnlineEstimatorV2(calibration, geometry, history_s=history, emit_min_dt_ms=0)
    trace = []
    est.geo.ingest = record_timing(trace, "geometry", est.geo.ingest)
    est._verify_interval = record_timing(trace, "interval_scoring", est._verify_interval)
    est.verifier.verify_at = record_timing(trace, "credibility", est.verifier.verify_at)
    while (job := input_queue.get()) is not None:
        event, slot, imu_deltas, dispatched_ns = job
        trace.clear()
        start, cpu = time.monotonic_ns(), time.thread_time_ns()
        est._imu_latest = slot
        est._imu_ring.extend(imu_deltas)
        previous_anchor = est._anchor
        verification = est.on_joint_feedback(event)
        finished = time.monotonic_ns()
        cycle = event["raw"]["uart_cycle_sequence"]
        trace.append(dict(kind="encoder_worker", start_ns=start, end_ns=finished, tid=os.getpid(),
                          thread_cpu_ns=time.thread_time_ns() - cpu, dispatched_ns=dispatched_ns, cycle=cycle))
        output_queue.put((event["monotonic_ns"], cycle,
                          None if est._anchor is previous_anchor else est._anchor,
                          est._anchor_ik_failed, est._cred, est._last_res_um, est._last_res_rms_um,
                          verification, list(trace), est.stats.copy(), time.process_time_ns()))


class EncoderWorker:
    def __init__(self, est, geometry, history, trace, pinned):
        self.est = est
        ctx = mp.get_context("spawn")
        self.input = ctx.Queue(maxsize=1)
        self.output = ctx.Queue(maxsize=1)
        affinity = {0} if pinned else None
        self.process = ctx.Process(target=compute, args=(
            self.input, self.output, est.calib, geometry, history, affinity), daemon=True)
        self.process.start()
        self.trace = trace
        self.in_flight = None
        self.pending = None
        self.last_sent_imu = -1
        self.journal = deque(maxlen=est._imu_ring.maxlen)
        self.replaced = self.too_late = self.apply_count = 0
        self.worker_stats = {}
        self.worker_cpu_ns = 0

    def remember(self, kind, stamp):
        # The arrays stored in the IMU slots are copied on admission and immutable.
        self.journal.append((kind, stamp, self.est._imu_latest.copy()))

    def enqueue(self, event):
        if self.pending is not None:
            self.replaced += 1
        self.pending = event, self.est._imu_latest.copy()
        self._dispatch()

    def _dispatch(self):
        if self.pending is None or self.in_flight is not None:
            return
        event, slot = self.pending
        ready = event["monotonic_ns"]
        deltas = [row for row in self.est._imu_ring if self.last_sent_imu < row[0] <= ready]
        if deltas:
            self.last_sent_imu = deltas[-1][0]
        self.input.put_nowait((event, slot, deltas, time.monotonic_ns()))
        self.in_flight = self.pending
        self.pending = None

    def poll(self):
        try:
            result = self.output.get_nowait()
        except Empty:
            if not self.process.is_alive():
                raise RuntimeError("encoder worker exited before completing")
            return None

        ready, cycle, anchor, ik_failed, credibility, residual, rms, info, stages, stats, cpu = result
        event, slot = self.in_flight
        assert ready == event["monotonic_ns"] and cycle == event["raw"]["uart_cycle_sequence"]
        self.in_flight = None
        self.trace.extend(stages)
        self.worker_stats, self.worker_cpu_ns = stats, cpu
        started, start_cpu = time.monotonic_ns(), time.thread_time_ns()
        try:
            self._commit(ready, slot, anchor, ik_failed, credibility, residual, rms)
        finally:
            self.trace.append(dict(kind="encoder_commit", start_ns=started, end_ns=time.monotonic_ns(),
                                   thread_cpu_ns=time.thread_time_ns()-start_cpu,
                                   ready_ns=ready, cycle=cycle,
                                   worker_end_ns=stages[-1]["end_ns"], anchor_adopted=self.est._anchor is anchor and anchor is not None))
        self._dispatch()
        return info

    def _commit(self, ready, slot, anchor, ik_failed, credibility, residual, rms):
        est = self.est
        est._anchor_ik_failed = ik_failed
        if anchor is None:
            return
        latest_event = est._event_ns
        if (latest_event - anchor.oldest_rx_ns > est.max_encoder_hold_ns or
                len(self.journal) == self.journal.maxlen and self.journal[0][1] > ready):
            self.too_late += 1
            return
        if est._anchor is not None and anchor.anchor_ns <= est._anchor.anchor_ns:
            raise RuntimeError("encoder commit tried to rewind the published anchor")
        est._anchor, est._cred = anchor, credibility
        est._last_res_um, est._last_res_rms_um = residual, rms
        self.apply_count += 1
        current_slots = est._imu_latest
        try:
            est._imu_latest = slot
            est._reset_live_from_anchor(anchor)
            for kind, stamp, historical_slots in self.journal:
                if not ready < stamp <= latest_event:
                    continue
                est._imu_latest = historical_slots
                raw, _, health, _, _ = est._sensor_health(stamp)
                if kind == "imu":
                    est._step_live(stamp, raw)
                elif health != "dual_imu_ok":
                    est._reset_live(stamp, None)
        finally:
            est._imu_latest = current_slots

    def close(self):
        # At shutdown no new state can use pending work. Drain a completed result
        # so the worker's feeder can leave, without publishing during shutdown.
        self.pending = None
        if self.in_flight is not None and self.process.is_alive():
            try:
                self.output.get(timeout=2)
            except Empty:
                pass
        if self.process.is_alive():
            self.input.put(None, timeout=2)
            self.process.join(timeout=3)
        if self.process.is_alive():
            self.process.terminate()
            self.process.join(timeout=2)
        self.input.close()
        self.output.close()
        if self.process.exitcode != 0:
            raise RuntimeError(f"encoder worker exit code {self.process.exitcode}")
