"""Keep the original Real-1 launch and safety checks, with static-only prompts."""
import os
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.with_name("stage_real1")))
import run_real1_step1 as original
native_run = original.native_run


def prioritize_child_adapter():
    # Original setup modules prepend their source roots. Restore this
    # candidate's precedence before native_run starts its separate Child.
    overlay = str(HERE/"overlay")
    others = [p for p in os.environ.get("PYTHONPATH", "").split(os.pathsep) if p and p != overlay]
    os.environ["PYTHONPATH"] = os.pathsep.join([overlay, *others])


def native_with_adapter(config, *args, **kwargs):
    prioritize_child_adapter()
    if os.environ.get("PUS6_A086_TIMED_STOP") == "1":
        config = dict(config, finish_after_runout=True)
    return native_run(config, *args, **kwargs)


class StaticNotice:
    def __init__(self, tracking_path, baseline_s, duration_s):
        print("A08.2: keep the platform still throughout the run.", flush=True)

    def close(self):
        pass


if __name__ == "__main__":
    if os.environ.get("PUS6_A084_FIXED_SHADOW_XYZ") == "1":
        sys.path.insert(0, str(HERE.with_name("ccsv_online_v2_2_a084")))
        from fixed_shadow_plan import FixedShadowPlan
        original.Real1Step1ShadowPlan = FixedShadowPlan
    original.Step1OperatorPrompts = StaticNotice
    original.native_run = native_with_adapter
    raise SystemExit(original.main())
