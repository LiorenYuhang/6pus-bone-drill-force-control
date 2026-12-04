import json
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from analyze import compare_execution_setup, owner_diagnostics, score, spectrum


def _write_trial(folder, *, mode="A", stimulus="roll", duration=10.0, source="REAL_HARDWARE",
                 hardware_write_count=200, outcome="completed", physical_stop_confirmed=True,
                 feedback_source=2, dry_run=False, error_deg_amp=2.0, dropped=False):
    folder.mkdir(parents=True, exist_ok=True)
    dt_ns = 20_000_000  # 50 Hz
    n_cycles = int(duration * 50)
    t0 = 1_000_000_000
    used_name = "pid" if mode == "A" else "dual_gyro"

    with (folder / "owner_cycles.jsonl").open("w") as f:
        for seq in range(n_cycles):
            t_s = seq * 0.02
            cycle_ns = t0 + seq * dt_ns
            # Sinusoidal error at 2 Hz during [2s, 6s], decaying after 6s
            if 2.0 <= t_s <= 6.0:
                ang = error_deg_amp * np.sin(2 * np.pi * 2.0 * (t_s - 2.0))
            elif t_s > 6.0:
                ang = error_deg_amp * np.exp(-(t_s - 6.0) / 0.25)
            else:
                ang = 0.0
            legacy_r = Rotation.from_euler("x", ang, degrees=True).as_matrix().tolist()
            used_r = np.eye(3).tolist() if mode == "B" else legacy_r
            diag = {
                "attitude_feedback": {
                    "reference_r_wp": np.eye(3).tolist(),
                    "legacy_r_wp": legacy_r,
                    "used_r_wp": used_r,
                    "used": used_name,
                    "fallback": None,
                }
            }
            row = {
                "packet": {
                    "cycle_start_ns": cycle_ns,
                    "feedback_source": feedback_source,
                    "dry_run": dry_run,
                    "feedback_complete": True,
                    "control_mode": 3,
                    "command_seq": seq,
                    "command_publish_ns": cycle_ns + 1_000_000,
                    "tx_end_ns": [cycle_ns + 500_000] * 6,
                    "dispatched_forces_g": [0] * 6,
                },
                "accepted_pid": {
                    "command_seq": seq,
                    "publish_ns": cycle_ns + 1_000_000,
                    "actuator_limited": False,
                    "diagnostics": diag,
                },
            }
            f.write(json.dumps(row) + "\n")

    exp = {
        "mode": mode,
        "stimulus": stimulus,
        "requested_seconds": duration,
        "source": source,
        "outcome": outcome,
        "physical_stop_confirmed": physical_stop_confirmed,
        "hardware_write_count": hardware_write_count,
        "active_start_ns": t0,
        "initial_steps": [1000, 1000, 1000, 1000, 1000, 1000],
        "recorder": {
            "closed": True,
            "error": None,
            "dropped": {"owner_cycles": 1 if dropped else 0},
            "accepted": {"owner_cycles": n_cycles},
            "written": {"owner_cycles": n_cycles},
        },
    }
    (folder / "experiment.json").write_text(json.dumps(exp))
    cfg = {
        "attitude": {"attitude_kp": [0.05, 0.05, 0.025]},
        "joint": {"joint_kp_n_m": [8000.0] * 6},
    }
    (folder / "configuration.json").write_text(json.dumps(cfg))


def test_score_ab_metrics_and_welch_spectrum(tmp_path):
    a_dir = tmp_path / "A"
    b_dir = tmp_path / "B"
    _write_trial(a_dir, mode="A", error_deg_amp=2.0)
    _write_trial(b_dir, mode="B", error_deg_amp=1.0)

    diff = compare_execution_setup((a_dir, b_dir))
    assert diff == [0, 0, 0, 0, 0, 0]

    res_a = score(a_dir, onset=2.0, end=6.0, window=9.0, threshold=0.3, dwell=0.2)
    res_b = score(b_dir, onset=2.0, end=6.0, window=9.0, threshold=0.3, dwell=0.2)

    assert res_a["axis_order"] == ["roll", "pitch", "yaw"]
    assert len(res_a["axis_rmse_deg"]) == 3
    assert len(res_a["axis_max_abs_deg"]) == 3
    assert len(res_a["axis_std_deg"]) == 3
    assert res_a["axis_rmse_deg"][0] > res_b["axis_rmse_deg"][0]
    assert res_a["axis_max_abs_deg"][0] == pytest.approx(2.0, abs=0.05)
    assert res_a["spectrum"]["status"] == "available"
    assert res_a["spectrum"]["band_hz"] == [0.5, 5.0]
    assert res_a["spectrum"]["peak_hz"][0] == pytest.approx(2.0, abs=0.3)
    assert res_a["recovery_s"] is not None and res_a["recovery_s"] > 0.0
    assert "not independent ground truth" in res_a["reference_signal"]


@pytest.mark.parametrize("bad_kwargs", [
    {"source": "MOCK"},
    {"dry_run": True},
    {"hardware_write_count": 0},
    {"physical_stop_confirmed": False},
    {"outcome": "fault"},
    {"feedback_source": 1},
    {"dropped": True},
])
def test_owner_diagnostics_rejects_mock_dry_or_incomplete(tmp_path, bad_kwargs):
    d = tmp_path / "bad"
    _write_trial(d, **bad_kwargs)
    with pytest.raises(ValueError):
        list(owner_diagnostics(d))


def test_compare_execution_setup_rejects_mismatched_pid(tmp_path):
    a_dir = tmp_path / "A"
    b_dir = tmp_path / "B"
    _write_trial(a_dir, mode="A")
    _write_trial(b_dir, mode="B")
    cfg_b = json.loads((b_dir / "configuration.json").read_text())
    cfg_b["attitude"]["attitude_kp"] = [0.1, 0.05, 0.025]
    (b_dir / "configuration.json").write_text(json.dumps(cfg_b))
    with pytest.raises(ValueError, match="different PID"):
        compare_execution_setup((a_dir, b_dir))
