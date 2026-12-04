"""Run native CCSV conditional sensitivity on the archived A08 matched windows."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import json
from pathlib import Path

import offline_replay as replay
import numpy as np

from calibration_cases import cases


def save_json(path, data):
    with path.open("x") as out:
        json.dump(data, out, indent=2, allow_nan=False)
        out.write("\n")


def save_replay(task):
    name, case, out = task
    estimates, _ = replay.replay_ccsv(SESSIONS[name], case)
    np.savez_compressed(out/name/f"{case['name']}.npz", **estimates)
    return name, case["name"], int(np.isfinite(estimates["q"]).all(axis=1).sum())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--draws", type=int, default=32)
    parser.add_argument("--seed", type=int, default=20261203)
    parser.add_argument("--workers", type=int, default=8)
    parser.add_argument("--sessions", nargs="+", choices=replay.SESSIONS, default=list(replay.SESSIONS))
    args = parser.parse_args()
    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=False)
    scenarios, evidence = cases(replay.bootstrap_v2.DEFAULT_CALIBRATION, args.draws, args.seed)
    save_json(out/"calibration_uncertainty.json", evidence)
    save_json(out/"scenarios.json", [dict((k,v) for k,v in c.items() if k != "cal") for c in scenarios])

    global SESSIONS
    SESSIONS = {n: replay.load_session(n, scenarios[0]["cal"]) for n in args.sessions}
    save_json(out/"input_manifest.json", {n: s.manifest for n, s in SESSIONS.items()})
    for name in SESSIONS:
        (out/name).mkdir()
    tasks = [(name, case, out) for case in scenarios for name in SESSIONS]
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        for k, result in enumerate(pool.map(save_replay, tasks), 1):
            print(k, "/", len(tasks), *result, flush=True)


if __name__ == "__main__":
    main()
