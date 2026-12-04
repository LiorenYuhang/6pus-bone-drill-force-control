"""Reuse the A08.1 raw observer and forward the exact accepted DDS snapshot."""
import argparse
from pathlib import Path
import sys
import time

from a082_slot import SnapshotSlot, WINDOW_END, WINDOW_START

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.with_name("ccsv_online_v2_2_a081")))
import capture


class RelayObserver(capture.RawObserver):
    def __init__(self, args, writer):
        self.slot = args.slot
        super().__init__(args, writer)
        self.slot.set(WINDOW_END, self.end)
        self.slot.set(WINDOW_START, self.epoch)

    def _state(self, message):
        super()._state(message)
        if self.latest is None:
            self.slot.publish(b"", time.monotonic_ns())
        else:
            self.slot.publish(message.data.encode(), self.latest["receive_ns"])


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--slot", type=Path, required=True)
    p.add_argument("--seconds", type=int, required=True)
    p.add_argument("--warmup", type=float, required=True)
    args = p.parse_args()
    from protocol import BASE, PLATFORM, ENCODER, STATE
    args.source = "hardware"
    args.base_topic, args.platform_topic, args.encoder_topic, args.state_topic = BASE, PLATFORM, ENCODER, STATE
    args.out.mkdir(exist_ok=False)
    args.slot = SnapshotSlot(args.slot)
    capture.RawObserver = RelayObserver
    try:
        return capture.record(args)
    finally:
        args.slot.close()


if __name__ == "__main__":
    raise SystemExit(main())
