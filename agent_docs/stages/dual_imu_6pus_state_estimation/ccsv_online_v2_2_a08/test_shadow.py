"""Focused A08 validation of freshness, the timing grid and causal pairing."""
from analyze import pair, sample_grid
from protocol import METHODS, freshness


def packet(stamp=1_000_000_000):
    return dict(state_valid=True, shadow_valid=True, invalid_reason=None, mode="dual_inertial_verified",
                stamp_ns=stamp, anchor_ns=stamp-10_000_000, encoder_cycle=17, shadow_sequence=2,
                imu_source_ns={"B":stamp-1_000_000,"P":stamp-5_000_000},
                encoder_rx_ns=[stamp-12_000_000]*6,
                methods={k:{"q_pred_m":[0.05]*6} for k in METHODS})


def test_consumer_uses_genuine_source_ages_without_refreshing_cached_snapshot():
    snapshot=packet()
    stamp=snapshot["stamp_ns"]
    assert freshness(snapshot,stamp+20_000_000) is None
    assert freshness(snapshot,stamp+20_000_001)=="imu_stale_at_consume"
    snapshot["encoder_rx_ns"][0]=stamp-149_000_000
    assert freshness(snapshot,stamp+1_000_000) is None
    assert freshness(snapshot,stamp+1_000_001)=="encoder_stale_at_consume"
    snapshot["imu_source_ns"]["B"]=stamp+1
    assert freshness(snapshot,stamp+1_000_001)=="invalid_source_time"


def test_expected_slots_use_the_actual_independent_receive_boundary():
    snapshot=packet()
    t=snapshot["stamp_ns"]
    before, instant, stopped=list(sample_grid(
        [dict(receive_ns=t+100,packet=snapshot),dict(receive_ns=t+300,packet=None)],
        [t+99,t+100,t+300]))
    assert before[2]=="no_snapshot"
    assert instant[1] is snapshot and instant[2] is None
    assert stopped[2]=="no_snapshot"


def test_pairing_uses_one_strictly_prior_cycle_and_same_six_axis_feedback():
    a=packet()
    b=packet(a["stamp_ns"]+4)
    b["shadow_sequence"]=3
    for method in METHODS:
        b["methods"][method]["q_pred_m"]=[.05001]*6
    t=a["stamp_ns"]
    cycles=[dict(valid=True,consume_ns=t+5,snapshot_sequence=2),
            dict(valid=True,consume_ns=t+7,snapshot_sequence=3)]
    msg=dict(monotonic_ns=t+10,raw=dict(uart_cycle_sequence=18,fault_codes=[0]*6,
         per_axis_rx_done_monotonic_ns=[t+5,t+6,t+7,t+8,t+9,t+9],raw_steps=[1000]*6))
    actuator=dict(operating_home_stroke_m=[.05]*6,operating_home_raw_steps=[1000]*6,meters_per_step=25e-6)
    rows=list(pair(cycles,[{"packet":a},{"packet":b}],[msg],actuator,t+20))
    assert [r["axis"] for r in rows]==[2,3,4,5,6]
    assert [r["state_ns"] for r in rows]==[t,t,t+4,t+4,t+4]
    assert all(r[f"{m}_q_m"]==r["ccsv_q_m"] for m in METHODS for r in rows)


def test_existing_control_tick_trace_is_aligned_without_claiming_consumption(tmp_path):
    import json
    from math import isclose
    from analyze import control_timing

    p=tmp_path/"test_control_trace.jsonl"
    state=packet()
    stamp=state["stamp_ns"]
    starts=[stamp-30_000_000,stamp-10_000_000,stamp+4_000_000,stamp+24_000_000]
    p.write_text("".join(json.dumps(dict(cycle_start_ns=t,cycle_end_ns=t+800_000,wake_lateness_ns=100_000))+"\n"
                         for t in starts))
    trace=control_timing(p,dict(baseline_start_ns=stamp-40_000_000,baseline_end_ns=stamp),
                         stamp,stamp+30_000_000,[dict(receive_ns=stamp+1_000_000,packet=state)])
    assert trace["baseline"]["cycle_gap_ms"]["p50"]==20
    assert isclose(trace["shadow"]["cycle_work_ms"]["p50"],.8)
    assert trace["shadow"]["available_at_existing_control_ticks"]==.5
