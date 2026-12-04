"""A08.5: exact 4/24/8-second candidate schedule under existing Real-1 limits."""
import argparse
import os
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.with_name("ccsv_online_v2_2_a083")))
from run_a083 import run


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    os.environ["PUS6_A084_FIXED_SHADOW_XYZ"] = "1"
    raise SystemExit(run(args.out.resolve(), launch_args=[
        "--off-seconds","4","--seconds","24","--off-after-seconds","8",
        "--pre-off-seconds","0.5","--warmup-seconds","0.5","--real1-baseline-seconds","10",
    ], cue_start_s=2, cue_stop_lead_s=8))
