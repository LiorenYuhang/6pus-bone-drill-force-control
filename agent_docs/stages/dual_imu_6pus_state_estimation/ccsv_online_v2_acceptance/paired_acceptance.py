"""A07: grade frozen online output and an offline causal comparison on one fixed plan."""
import argparse
from bisect import bisect_right
import copy
import json
import math
from pathlib import Path
import sys

sys.dont_write_bytecode = True
HERE = Path(__file__).resolve().parent
CONFIG = json.loads((HERE / "fixtures/contract.json").read_text())["pairing"]
KEY_FIELDS = ("run", "anchor_ns", "target_rx_ns", "ready_ns", "axis")


def require(condition, message):
    if not condition:
        raise ValueError(message)


def integer(row, field):
    value = row[field]
    require(type(value) is int and value >= 0, f"{field} must be a nonnegative integer")
    return value


def finite(value):
    require(type(value) in (float, int) and math.isfinite(value), "expected finite numeric value")
    return value


def key(row):
    run = row["run"]
    require(isinstance(run, str) and run, "missing run name")
    fields = (run, *(integer(row, f) for f in KEY_FIELDS[1:]))
    require(fields[-1] < 6, "axis is outside [0,5]")
    return fields


def unique(rows, by, name):
    index = {}
    for row in rows:
        k = by(row)
        require(k not in index, f"{name}: duplicate key {k}")
        index[k] = row
    return index


def capture_key(row):
    return row["run"], integer(row, "sequence")


def check_frozen(row, label):
    _, anchor, target_rx, ready, _ = key(label)
    state = integer(row, "state_ns")
    used = integer(row, "max_source_available_ns")
    frozen = integer(row, "frozen_ns")
    require(state == label["state_ns"], "prediction uses a different evaluation state epoch")
    require(anchor <= used <= state <= frozen <= target_rx and frozen < ready,
            "input or capture timestamp crosses the causal scoring boundary")


def grade(labels, online, offline, captures):
    planned = unique(labels, key, "labels")
    require(planned, "empty plan")
    for k, row in planned.items():
        _, anchor, target_rx, ready, _ = k
        require(anchor <= integer(row, "state_ns") <= target_rx <= ready and anchor < target_rx,
                f"invalid label timeline {k}")
        finite(row["q_meas_m"])
    captured = unique(captures, capture_key, "publisher captures")
    previous = {}
    for (run, sequence), pkt in captured.items():
        frozen = integer(pkt, "captured_ns")
        stamp = integer(pkt, "stamp_ns")
        anchor = integer(pkt, "anchor_ns")
        used = integer(pkt, "max_source_available_ns")
        sequence_before, time_before, stamp_before = previous.get(run, (-1, -1, -1))
        require(sequence > sequence_before and frozen >= time_before and stamp > stamp_before,
                "publisher captures are duplicated, out of order, or backdated")
        require(anchor <= used <= stamp <= frozen, "invalid publisher capture provenance")
        require(type(pkt["valid"]) is bool, "capture valid must be boolean")
        require(len(pkt["q_pred_m"]) == 6, "published q must contain six axes")
        if pkt["valid"]:
            for value in pkt["q_pred_m"]:
                finite(value)
        previous[run] = sequence, frozen, stamp

    def prediction_index(rows, name):
        records = unique(rows, key, name)
        require(records.keys() == planned.keys(),
                f"{name}: missing {len(planned.keys()-records.keys())}, "
                f"foreign {len(records.keys()-planned.keys())} keys")
        valid = {}
        for k, row in records.items():
            try:
                require(type(row["valid"]) is bool, "valid must be boolean")
                if not row["valid"]:
                    require(isinstance(row.get("reason"), str) and row["reason"].strip(),
                            "invalid sample needs explicit reason")
                    continue
                require(not {"q_meas_m", "actual"} & row.keys(), "truth present in prediction file")
                check_frozen(row, planned[k])
                value = finite(row["q_pred_m"])
                if name == "online":
                    pkt = captured[(k[0], integer(row, "capture_seq"))]
                    require(pkt["valid"] and pkt["anchor_ns"] == k[1] and pkt["stamp_ns"] == row["state_ns"]
                            and pkt["captured_ns"] == row["frozen_ns"]
                            and pkt["max_source_available_ns"] == row["max_source_available_ns"],
                            "prediction is not linked to the original eligible publisher record")
                    require(abs(value - pkt["q_pred_m"][k[-1]]) <= CONFIG["label_atol_m"],
                            "prediction differs from the original publisher record")
                valid[k] = value
            except (ValueError, KeyError, TypeError) as exc:
                raise ValueError(f"{name} {k}: {exc}") from exc
        return valid

    lhs = prediction_index(online, "online")
    rhs = prediction_index(offline, "offline")
    per_run = {}
    for run in sorted({k[0] for k in planned}):
        ks = {k for k in planned if k[0] == run}
        both = sorted(ks & lhs.keys() & rhs.keys())

        def rmse(values):
            if not both:
                return None
            return 1e6 * math.sqrt(math.fsum((values[k] - planned[k]["q_meas_m"])**2 for k in both)
                                   / len(both))

        coverage = len(both) / len(ks)
        per_run[run] = dict(planned=len(ks), online_valid=len(ks & lhs.keys()), offline_valid=len(ks & rhs.keys()),
                            common=len(both), common_fraction=coverage, online_rmse_um=rmse(lhs),
                            offline_rmse_um=rmse(rhs), pass_coverage=coverage >= CONFIG["min_common_fraction_of_planned"])
    status = "PASS" if all(x["pass_coverage"] for x in per_run.values()) else "FAIL"
    return {"status": status, "scope": "matched causal encoder-domain scoring", "cases": per_run}


def build_labels(out, runs):
    sys.path.insert(0, str(HERE.parent / "ccsv_online_v2"))
    import bootstrap_v2
    from ccsv_benchmark import ALL_RUNS
    from data import load
    from encoder_gap_replay import tracking_windows, step_values
    from reuse import channel

    out.mkdir(parents=True, exist_ok=False)
    source_root = bootstrap_v2.ROOT / "results/dual_imu_6pus_state_estimation"
    details = {}
    with (out / "labels.jsonl").open("x") as dst:
        for name in runs:
            data = load(source_root / ALL_RUNS[name], name)
            windows = tracking_windows(data, name)
            actuator = data.metadata["geometry"]["actuator"]
            base_stamps = [int(row["monotonic_ns"]) for row in data.base
                           if all(channel(row, field)[1] for field in ("angular_velocity", "linear_acceleration"))]
            values = [step_values(row, actuator) for row in data.joints]
            count = 0
            horizon = CONFIG["historical_horizon_batches"]
            for i in range(0, len(data.joints) - horizon, CONFIG["anchor_stride"]):
                anchor = int(data.joints[i]["monotonic_ns"])
                j = i + horizon
                end = next((hi for lo, hi in windows if lo <= anchor <= hi), None)
                if end is None or values[i] is None or values[j] is None:
                    continue
                ready = int(data.joints[j]["monotonic_ns"])
                for axis, (rx, q) in enumerate(zip(*values[j])):
                    rx = int(rx)
                    if not anchor < rx <= min(end, anchor + 120_000_000):
                        continue
                    # Use the timing grid the Base IMU provides, without interpolating a future state.
                    k = bisect_right(base_stamps, min(rx, ready - 1)) - 1
                    if k < 0 or base_stamps[k] < anchor:
                        continue
                    label = dict(run=name, anchor_ns=anchor, state_ns=base_stamps[k], target_rx_ns=rx,
                                 ready_ns=ready, axis=axis, q_meas_m=float(q))
                    dst.write(json.dumps(label, allow_nan=False) + "\n")
                    count += 1
            require(count > 0, f"{name}: empty plan")
            details[name] = {"planned": count, "source": str(Path(data.source).relative_to(source_root)), "windows": windows}
            print(f"{name}: {count} planned axes", flush=True)
    return {"status": "PLAN_ONLY", "algorithm_results": "NOT_RUN", "scope": "real schedule and encoder labels",
            "pairing": CONFIG, "cases": details}


def self_test():
    fixture = json.loads((HERE / "fixtures/pairing.json").read_text())
    results = {"fixed_fixture": grade(**fixture)["status"]}

    def bad(name, change, expected):
        test = copy.deepcopy(fixture)
        change(test)
        try:
            report = grade(**test)
        except ValueError as exc:
            require(expected in str(exc), f"{name}: unexpected rejection {exc}")
        else:
            require(report["status"] == "FAIL" and expected == "coverage",
                    f"{name}: failed to reject corrupt comparison")
        results[name] = "PASS"

    bad("same_count_different_key", lambda x: x["online"][0].update(anchor_ns=999), "foreign")
    bad("wrong_epoch", lambda x: x["offline"][0].update(state_ns=1110), "different evaluation")
    bad("received_after_target", lambda x: x["online"][0].update(frozen_ns=1220), "causal scoring")
    bad("future_offline_input", lambda x: x["offline"][0].update(max_source_available_ns=1170), "causal scoring")
    bad("altered_published_q", lambda x: x["online"][0].update(q_pred_m=0.061), "differs")
    bad("duplicated_row", lambda x: x["offline"].append(x["offline"][0]), "duplicate")
    bad("missing_capture", lambda x: x["online"][0].update(capture_seq=9999), "9999")
    bad("masked_coverage", lambda x: x["offline"][0].update(valid=False, reason="no eligible state"), "coverage")
    require(all(status == "PASS" for status in results.values()), "bad positive fixture")
    return {"status": "PASS", "scope": "checker self-test only", "cases": results}


def read_jsonl(path):
    def reject(value):
        raise ValueError(f"{path}: nonfinite constant {value}")
    with path.open() as src:
        return [json.loads(line, parse_constant=reject) for line in src]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--self-test", action="store_true")
    mode.add_argument("--build-manifest", action="store_true")
    mode.add_argument("--grade", action="store_true")
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--runs", nargs="+", choices=CONFIG["historical_runs"], default=CONFIG["historical_runs"])
    parser.add_argument("--labels", type=Path)
    parser.add_argument("--online", type=Path)
    parser.add_argument("--offline", type=Path)
    parser.add_argument("--capture", type=Path)
    args = parser.parse_args()
    if len(set(args.runs)) != len(args.runs):
        parser.error("each selected run must appear once")
    report_path = args.out / "manifest.json" if args.build_manifest else args.out
    if args.out.exists():
        parser.error("--out must be new")
    if args.build_manifest:
        report = build_labels(args.out, args.runs)
    elif args.self_test:
        report = self_test()
    else:
        if None in (args.labels, args.online, args.offline, args.capture):
            parser.error("--grade requires --labels, --online, --offline, --capture")
        try:
            labels = read_jsonl(args.labels)
            require({row["run"] for row in labels} == set(args.runs), "plan runs differ from the requested runs")
            report = grade(labels, *map(read_jsonl, (args.online, args.offline, args.capture)))
            report["complete_ten_run_plan"] = set(args.runs) == set(CONFIG["historical_runs"])
        except (ValueError, KeyError, TypeError) as exc:
            report = {"status": "FAIL", "error": str(exc)}
    with report_path.open("x") as dst:
        json.dump(report, dst, ensure_ascii=False, indent=2, allow_nan=False)
        dst.write("\n")
    return 0 if report["status"] in {"PASS", "PLAN_ONLY"} else 1


if __name__ == "__main__":
    raise SystemExit(main())
