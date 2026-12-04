"""One same-host snapshot between the DDS observer and UART Child."""
import mmap
import struct
import time

SIZE = 16384
HEADER = 64
PHASE, ACTIVE_START, WINDOW_START, WINDOW_END = 0, 8, 16, 24
GENERATION, LENGTH, RECEIVED, AVAILABLE = 32, 40, 48, 56
IDLE, OFF_BEFORE, STARTING, OFF_AFTER = range(4)
PHASE_NAMES = {IDLE: "unmeasured", OFF_BEFORE: "off_before",
               STARTING: "transition", OFF_AFTER: "off_after"}


class SnapshotSlot:
    def __init__(self, path, create=False):
        with open(path, "x+b" if create else "r+b") as file:
            if create:
                file.truncate(SIZE)
            self.memory = mmap.mmap(file.fileno(), SIZE)

    def close(self):
        self.memory.close()

    def get(self, offset):
        return struct.unpack_from("<Q", self.memory, offset)[0]

    def set(self, offset, value):
        struct.pack_into("<Q", self.memory, offset, value)

    def phase_at(self, stamp):
        phase = self.get(PHASE)
        if phase == STARTING and 0 < self.get(WINDOW_START) <= stamp < self.get(WINDOW_END):
            return "shadow_on"
        return PHASE_NAMES.get(phase, "unmeasured")

    def publish(self, payload, received_ns):
        # Single writer. The aligned generation is odd during an update.
        generation = self.get(GENERATION)
        if len(payload) > SIZE-HEADER:
            payload = b""
        self.set(GENERATION, generation+1)
        self.set(AVAILABLE, 0)
        self.memory[HEADER:HEADER+len(payload)] = payload
        self.set(LENGTH, len(payload))
        self.set(RECEIVED, received_ns)
        self.set(GENERATION, generation+2)
        # Timestamp only after the payload generation became readable.
        self.set(AVAILABLE, time.monotonic_ns())

    def read_at(self, cutoff):
        generation = self.get(GENERATION)
        if generation % 2:
            return None, None, None, "snapshot_write_in_progress"
        length = self.get(LENGTH)
        if not length:
            return None, None, None, "no_snapshot"
        if length > SIZE-HEADER:
            return None, None, None, "invalid_snapshot_length"
        received, available = self.get(RECEIVED), self.get(AVAILABLE)
        payload = self.memory[HEADER:HEADER+length]
        if self.get(GENERATION) != generation:
            return None, None, None, "snapshot_write_in_progress"
        if not 0 < received <= available <= cutoff:
            return None, None, None, "snapshot_after_cycle_start"
        return payload, received, available, None
