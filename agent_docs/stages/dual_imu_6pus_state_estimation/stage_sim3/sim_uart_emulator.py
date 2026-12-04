"""Stage Sim-3: Binary INSIM LAF D-Type UART Firmware Emulator over Linux Virtual PTY.

Runs the PTY responder inside a DEDICATED OS PROCESS (zero Python GIL contention with
1000 Hz physics or ROS2 spinning!) communicating with the plant via lock-free shared
multiprocessing arrays.

Creates an isolated kernel PTY pair (/dev/pts/N) — NEVER touches physical serial ports
(/dev/ttyUSB*, /dev/ttyACM*, /dev/serial/*).
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import errno
import multiprocessing as mp
import os
import select
import signal
import termios
import time
import tty

import numpy as np

import bootstrap_sim3
from pus6_motor_driver.protocol import (
    CMD_FRAME_HEADER,
    CMD_RD_REGISTER,
    CMD_RD_STATUS,
    CMD_WR_REGISTER,
    Frame,
    FrameStreamParser,
    RSP_FRAME_HEADER,
    calculate_checksum,
)
from pus6_motor_driver.safety import (
    ACTUAL_FORCE_ADDR,
    ACTUAL_POSITION_ADDR,
    CONTROL_MODE_ADDR,
    FORCE_ADC_ADDR,
    LOWER_LIMIT_ADDR,
    MOTOR_IDS,
    PAUSE_ADDR,
    TARGET_FORCE_ADDR,
    TARGET_POSITION_ADDR,
    TARGET_SPEED_ADDR,
    UPPER_LIMIT_ADDR,
)


def _i16_to_u16(val: int) -> int:
    return int(val) & 0xFFFF


def _u16_to_i16(val: int) -> int:
    v = int(val) & 0xFFFF
    return v - 65536 if v >= 32768 else v


@dataclass
class UartChannelConfig:
    delay_ms: float = 0.12
    jitter_ms: float = 0.04
    fragment_rx: bool = True
    drop_rate: float = 0.0
    outage_start_s: float | None = None
    outage_duration_s: float = 0.0
    seed: int = 101


def _uart_worker_main(
    master_fd: int,
    slave_path: str,
    channel: UartChannelConfig,
    shm_modes,
    shm_tgt_pos,
    shm_tgt_force,
    shm_paused,
    shm_act_pos,
    shm_act_force,
    shm_currents,
    shm_mode3_mono,
    stop_event,
    audit_pipe,
) -> None:
    """Dedicated GIL-free OS process emulating 6 INSIM LAF50-024D motors on one RS485 bus."""
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    os.set_blocking(master_fd, False)

    rng = np.random.RandomState(channel.seed)
    parser = FrameStreamParser(expected_header=CMD_FRAME_HEADER)

    target_speeds = [50] * 6
    temperatures_c = [30] * 6
    fault_codes = [0] * 6
    lower_limits = [200] * 6
    upper_limits = [1800] * 6
    overcurrent_ma = [1500] * 6
    fwd_output_max = [1000] * 6
    rev_output_max = [1000] * 6

    audit = {
        "slave_path": slave_path,
        "rx_frames_total": 0,
        "tx_frames_total": 0,
        "cmd_counts": {"0x30": 0, "0x31": 0, "0x32": 0},
        "write_reg_counts": {},
        "dropped_frames": 0,
        "outage_dropped_frames": 0,
        "fragmented_frames": 0,
        "parse_errors": 0,
        "mode3_entries": 0,
        "mode0_exits": 0,
        "max_turnaround_ms": 0.0,
    }

    def in_outage(now_mono: float) -> bool:
        if channel.outage_start_s is None or channel.outage_duration_s <= 0.0:
            return False
        m3 = shm_mode3_mono.value
        if m3 <= 0.0:
            return False
        elapsed = now_mono - m3
        return channel.outage_start_s <= elapsed < (channel.outage_start_s + channel.outage_duration_s)

    def build_status(mid: int, cmd: int, reg: int) -> bytes:
        idx = mid - 1
        tgt = _i16_to_u16(shm_tgt_pos[idx])
        cur_pos = _i16_to_u16(shm_act_pos[idx])
        cur_ma = int(max(0, min(65535, shm_currents[idx])))
        act_fg = int(shm_act_force[idx])
        force_g = _i16_to_u16(act_fg)
        force_adc = int(max(0, min(65535, 2048 + act_fg // 4)))
        temp = int(temperatures_c[idx]) & 0xFF
        err = int(fault_codes[idx]) & 0xFF
        data = bytearray(
            [
                0xAA,
                0x55,
                0x0F,
                mid,
                cmd,
                reg & 0xFF,
                (reg >> 8) & 0xFF,
                tgt & 0xFF,
                (tgt >> 8) & 0xFF,
                cur_pos & 0xFF,
                (cur_pos >> 8) & 0xFF,
                cur_ma & 0xFF,
                (cur_ma >> 8) & 0xFF,
                force_g & 0xFF,
                (force_g >> 8) & 0xFF,
                force_adc & 0xFF,
                (force_adc >> 8) & 0xFF,
                temp,
                err,
            ]
        )
        data.append(calculate_checksum(bytes(data), start=2, end=None))
        return bytes(data)

    def read_reg(idx: int, addr: int) -> int:
        if addr == 0x20:
            return overcurrent_ma[idx]
        if addr == 0x21:
            return fwd_output_max[idx]
        if addr == 0x22:
            return rev_output_max[idx]
        if addr == UPPER_LIMIT_ADDR:
            return upper_limits[idx]
        if addr == LOWER_LIMIT_ADDR:
            return lower_limits[idx]
        if addr == CONTROL_MODE_ADDR:
            return int(shm_modes[idx])
        if addr == TARGET_FORCE_ADDR:
            return _i16_to_u16(shm_tgt_force[idx])
        if addr == TARGET_SPEED_ADDR:
            return target_speeds[idx]
        if addr == TARGET_POSITION_ADDR:
            return _i16_to_u16(shm_tgt_pos[idx])
        if addr == ACTUAL_POSITION_ADDR:
            return _i16_to_u16(shm_act_pos[idx])
        if addr == 0x2B:
            return int(shm_currents[idx])
        if addr == ACTUAL_FORCE_ADDR:
            return _i16_to_u16(shm_act_force[idx])
        if addr == FORCE_ADC_ADDR:
            return int(max(0, min(65535, 2048 + int(shm_act_force[idx]) // 4)))
        if addr == 0x2E:
            return temperatures_c[idx]
        if addr == 0x2F:
            return fault_codes[idx]
        return 0

    def handle_frame(frame: Frame, now_mono: float) -> bytes | None:
        mid = frame.motor_id
        if mid not in MOTOR_IDS:
            return None
        idx = mid - 1
        cmd = frame.command
        reg = frame.register_addr

        audit["rx_frames_total"] += 1
        ckey = f"0x{cmd:02X}"
        audit["cmd_counts"][ckey] = audit["cmd_counts"].get(ckey, 0) + 1

        if in_outage(now_mono):
            audit["outage_dropped_frames"] += 1
            return None

        if (
            channel.drop_rate > 0.0
            and cmd == CMD_WR_REGISTER
            and reg == TARGET_FORCE_ADDR
            and rng.rand() < channel.drop_rate
        ):
            audit["dropped_frames"] += 1
            return None

        if cmd == CMD_RD_STATUS:
            return build_status(mid, CMD_RD_STATUS, 0x0000)

        if cmd == CMD_RD_REGISTER:
            count = frame.data[0] if len(frame.data) >= 1 else 1
            payload = bytearray()
            for offset in range(count):
                val = read_reg(idx, reg + offset) & 0xFFFF
                payload.extend(val.to_bytes(2, "little"))
            data_len = 3 + len(payload)
            body = bytes((data_len, mid, CMD_RD_REGISTER)) + reg.to_bytes(2, "little") + bytes(payload)
            ck = calculate_checksum(body, start=0, end=None)
            return RSP_FRAME_HEADER + body + bytes((ck,))

        if cmd == CMD_WR_REGISTER:
            rkey = f"0x{reg:02X}"
            audit["write_reg_counts"][rkey] = audit["write_reg_counts"].get(rkey, 0) + 1
            values = [
                int.from_bytes(frame.data[i : i + 2], "little")
                for i in range(0, len(frame.data), 2)
            ]
            prev_all_mode3 = all(shm_modes[j] == 3 for j in range(6))
            for offset, val in enumerate(values):
                addr = reg + offset
                if addr == PAUSE_ADDR:
                    shm_paused[idx] = 1 if val else 0
                elif addr == CONTROL_MODE_ADDR:
                    old_mode = int(shm_modes[idx])
                    shm_modes[idx] = int(val)
                    if val == 3 and old_mode != 3:
                        shm_paused[idx] = 0
                        audit["mode3_entries"] += 1
                    elif val == 0 and old_mode == 3:
                        audit["mode0_exits"] += 1
                elif addr == TARGET_FORCE_ADDR:
                    shm_tgt_force[idx] = _u16_to_i16(val)
                elif addr == TARGET_SPEED_ADDR:
                    target_speeds[idx] = int(val)
                elif addr == TARGET_POSITION_ADDR:
                    shm_tgt_pos[idx] = _u16_to_i16(val)

            if not prev_all_mode3 and all(shm_modes[j] == 3 for j in range(6)):
                if shm_mode3_mono.value <= 0.0:
                    shm_mode3_mono.value = now_mono

            return build_status(mid, CMD_WR_REGISTER, reg)
        return None

    def write_all(data: bytes) -> None:
        view = memoryview(data)
        total = 0
        while total < len(data) and not stop_event.is_set():
            try:
                n = os.write(master_fd, view[total:])
                if n <= 0:
                    break
                total += n
            except BlockingIOError:
                time.sleep(0.00005)
            except OSError as exc:
                if exc.errno in (errno.EIO, errno.EBADF):
                    break
                raise

    tx_queue: deque[tuple[float, bytes, float, bool]] = deque()
    wire_free_mono = 0.0
    tx_seq = 0

    try:
        while not stop_event.is_set():
            now = time.monotonic()
            while tx_queue and tx_queue[0][0] <= now:
                _, payload, rx_origin, is_last = tx_queue.popleft()
                write_all(payload)
                if is_last:
                    turnaround_ms = (time.monotonic() - rx_origin) * 1e3
                    audit["tx_frames_total"] += 1
                    if turnaround_ms > audit["max_turnaround_ms"]:
                        audit["max_turnaround_ms"] = turnaround_ms

            if tx_queue:
                timeout = max(0.00005, min(0.001, tx_queue[0][0] - time.monotonic()))
            else:
                timeout = 0.010

            try:
                rlist, _, _ = select.select([master_fd], [], [], timeout)
            except (OSError, ValueError):
                break
            if not rlist:
                continue
            try:
                chunk = os.read(master_fd, 4096)
            except BlockingIOError:
                continue
            except OSError as exc:
                if exc.errno in (errno.EIO, errno.EBADF):
                    time.sleep(0.002)
                    continue
                break
            if not chunk:
                continue

            rx_mono = time.monotonic()
            try:
                frames = parser.feed(chunk)
            except Exception:
                audit["parse_errors"] += 1
                parser.clear()
                continue

            for frame in frames:
                rsp = handle_frame(frame, rx_mono)
                if rsp is None:
                    continue
                delay_s = max(
                    0.0,
                    (channel.delay_ms + rng.uniform(-channel.jitter_ms, channel.jitter_ms)) * 1e-3,
                )
                start_tx = max(wire_free_mono, rx_mono + delay_s)
                tx_seq += 1
                if channel.fragment_rx and len(rsp) >= 12 and (tx_seq % 3 == 0):
                    split = len(rsp) // 2
                    tx_queue.append((start_tx, rsp[:split], rx_mono, False))
                    tx_queue.append((start_tx + 0.00006, rsp[split:], rx_mono, True))
                    wire_free_mono = start_tx + 0.00008
                    audit["fragmented_frames"] += 1
                else:
                    tx_queue.append((start_tx, rsp, rx_mono, True))
                    wire_free_mono = start_tx + 0.00004
    finally:
        try:
            audit_pipe.send(audit)
        except Exception:
            pass
        try:
            audit_pipe.close()
        except Exception:
            pass


class VirtualUartMotorBus:
    """Dedicated-process INSIM LAF D-type UART firmware emulator over a virtual PTY."""

    def __init__(
        self,
        *,
        initial_steps: list[int] | None = None,
        hold_forces_g: list[int] | None = None,
        channel: UartChannelConfig | None = None,
    ) -> None:
        self.channel = channel or UartChannelConfig()

        # Create kernel PTY pair in raw mode
        self.master_fd, self.slave_fd = os.openpty()
        tty.setraw(self.master_fd)
        tty.setraw(self.slave_fd)
        for fd in (self.master_fd, self.slave_fd):
            attrs = termios.tcgetattr(fd)
            attrs[0] = 0
            attrs[1] = 0
            attrs[3] = 0
            termios.tcsetattr(fd, termios.TCSANOW, attrs)

        self.slave_path = os.ttyname(self.slave_fd)
        if not self.slave_path.startswith("/dev/pts/"):
            self.close()
            raise RuntimeError(f"Safety violation: expected /dev/pts/*, got {self.slave_path}")

        init_pos = list(initial_steps) if initial_steps is not None else [1000] * 6
        init_f = list(hold_forces_g) if hold_forces_g is not None else [420, -180, -350, 210, -190, -310]

        ctx = mp.get_context("fork")
        self._shm_modes = ctx.RawArray("i", [0] * 6)
        self._shm_tgt_pos = ctx.RawArray("i", init_pos)
        self._shm_tgt_force = ctx.RawArray("i", init_f)
        self._shm_paused = ctx.RawArray("i", [0] * 6)
        self._shm_act_pos = ctx.RawArray("i", init_pos)
        self._shm_act_force = ctx.RawArray("i", init_f)
        self._shm_currents = ctx.RawArray("i", [45] * 6)
        self._shm_mode3_mono = ctx.RawValue("d", 0.0)
        self._stop_event = ctx.Event()
        self._audit_parent, self._audit_child = ctx.Pipe(duplex=False)
        self._ctx = ctx
        self._proc = None

        self.audit = {"slave_path": self.slave_path}

    @property
    def mode3_first_entered_mono(self) -> float | None:
        v = self._shm_mode3_mono.value
        return None if v <= 0.0 else float(v)

    def start(self) -> None:
        if self._proc is not None:
            return
        self._proc = self._ctx.Process(
            target=_uart_worker_main,
            args=(
                self.master_fd,
                self.slave_path,
                self.channel,
                self._shm_modes,
                self._shm_tgt_pos,
                self._shm_tgt_force,
                self._shm_paused,
                self._shm_act_pos,
                self._shm_act_force,
                self._shm_currents,
                self._shm_mode3_mono,
                self._stop_event,
                self._audit_child,
            ),
            name="sim_uart_pty_worker",
            daemon=True,
        )
        self._proc.start()
        self._audit_child.close()

    def get_commands(self) -> tuple[list[int], list[int], list[int], list[bool]]:
        return (
            [int(self._shm_modes[i]) for i in range(6)],
            [int(self._shm_tgt_pos[i]) for i in range(6)],
            [int(self._shm_tgt_force[i]) for i in range(6)],
            [bool(self._shm_paused[i]) for i in range(6)],
        )

    def update_plant_feedback(
        self,
        *,
        actual_positions_steps: list[int],
        actual_forces_g: list[int],
        currents_ma: list[int],
    ) -> None:
        for i in range(6):
            self._shm_act_pos[i] = int(actual_positions_steps[i])
            self._shm_act_force[i] = int(actual_forces_g[i])
            self._shm_currents[i] = int(currents_ma[i])

    def stop(self) -> None:
        self._stop_event.set()
        if self._proc is not None:
            if self._audit_parent.poll(1.5):
                try:
                    self.audit = self._audit_parent.recv()
                except Exception:
                    pass
            self._proc.join(timeout=2.0)
            if self._proc.is_alive():
                self._proc.terminate()
                self._proc.join(timeout=1.0)
            self._proc = None

    def close(self) -> None:
        self.stop()
        try:
            self._audit_parent.close()
        except Exception:
            pass
        for attr in ("master_fd", "slave_fd"):
            fd = getattr(self, attr, None)
            if fd is not None:
                try:
                    os.close(fd)
                except OSError:
                    pass
                setattr(self, attr, None)
