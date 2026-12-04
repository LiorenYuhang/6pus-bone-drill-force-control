"""Summarize the frozen A06 record and separate A07.3 predictive/delivery metrics."""
import argparse
import csv
import json
from pathlib import Path
import numpy as np


def load(path):
    return json.loads(path.read_text())


def write(path,rows):
    with path.open("x",newline="") as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def rt_summary(folder):
    all_rows=[]
    for f in sorted(folder.glob("*/report.json")):
        d=f.parent
        report=load(f)
        measure=report["metrics"]
        trace=load(d/"sink_gc.json")
        intervals=[]
        start=None
        for phase,gen,wall,cpu in trace["events"]:
            if phase=="start":
                start=(gen,wall,cpu)
            elif start is not None:
                intervals.append((gen,start[1],wall,wall-start[1],cpu-start[2]))
                start=None
        longest=report["longest_gaps"][0]
        before=after=None
        with (d/"received.jsonl").open() as stream:
            for pkt in map(json.loads,stream):
                if pkt["receive_ns"]==longest["start_ns"]:
                    before=pkt
                if pkt["receive_ns"]==longest["end_ns"]:
                    after=pkt
        overlaps=[x for x in intervals if x[1]<longest["end_ns"] and x[2]>longest["start_ns"]]
        assert before and after
        previous_cb_end=before["receive_ns"]+before["sink_callback_ns"]
        gc_in_callback=max((max(0,min(previous_cb_end,i[2])-max(before["receive_ns"],i[1])) for i in overlaps),default=0)
        dds_receipt=after["rmw_received_realtime_ns"]-after["ros_clock_offset_ns"]
        all_rows.append(dict(run=d.name,status=report["status"],received_hz=measure["output_received_hz"],
                             gap_max_ms=measure["gap_max_ms"],gap_p99_ms=measure["gap_p99_ms"],
                             min_packets_per_full_s=measure["lowest_full_1s_outputs"],invalid=measure["invalid_nominal_packets"],
                             sequence_missing=measure["missing_sequence"],state_age_p99_ms=measure["state_to_receive_p99_ms"],
                             leading_sequence=before["sequence"],prev_sink_callback_ms=before["sink_callback_ns"]*1e-6,
                             prev_sink_cpu_ms=before["sink_callback_cpu_ns"]*1e-6,
                             gc_overlap_prev_sink_cb_ms=gc_in_callback*1e-6,
                             max_gc_ms=max((x[3] for x in intervals),default=0)*1e-6,
                             max_gen_2_gc_ms=max((x[3] for x in intervals if x[0]==2),default=0)*1e-6,
                             next_dds_to_wait_return_ms=(after["waitset_return_ns"]-dds_receipt)*1e-6,
                             next_wait_return_to_executor_ms=(after["executor_ready_ns"]-after["waitset_return_ns"])*1e-6,
                             next_dds_to_executor_ms=(after["executor_ready_ns"]-dds_receipt)*1e-6,
                             publishes_inside=longest["published_in_gap"],hardware_write_count=report["hardware_write_count"]))
    return all_rows


def replay_summary(folder):
    all_rows=[]
    for f in sorted(folder.glob("*/report.json")):
        r=load(f)
        prediction=r["native_predictive_pair"]
        delivery=r["native_on_time_delivery_pair"]
        all_rows.append(dict(run=f.parent.name,planned_axes=r["planned_axes"],matched_axes=prediction["axes"],
                             timely_delivered_axes=delivery["axes"],coverage=prediction["axes"]/r["planned_axes"],
                             delivery_coverage=delivery["axes"]/r["planned_axes"],receive_hz=r["receive_hz"],
                             base_hz=r["source_hz"]["B"],platform_hz=r["source_hz"]["P"],encoder_hz=r["source_hz"]["J"],
                             max_gap_ms=r["gaps_ms"]["max"],p99_gap_ms=r["gaps_ms"]["p99"],
                             state_age_p99_ms=r["state_age_ms"]["p99"],invalid=r["invalid"],
                             sequence_missing=r["missing_output_sequence"],ros_prediction_rmse_um=prediction["ros_rmse_um"],
                             offline_same_rows_rmse_um=prediction["offline_matched_rmse_um"],
                             ros_on_time_rmse_um=delivery["ros_rmse_um"],
                             offline_on_time_same_rows_rmse_um=delivery["offline_matched_rmse_um"],
                             state_epoch_slip_p99_ms=r["state_epoch_slip_ms"]["p99"],
                             hardware_write_count=r["hardware_write_count"]))
    return all_rows


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("results",type=Path)
    a=p.parse_args()
    d=a.results
    rt=rt_summary(d/"a062")
    h=replay_summary(d/"a073")
    if rt:
        write(d/"a062_summary.csv",rt)
    if h:
        write(d/"a073_summary.csv",h)
        print("DDS prediction",sum(r["matched_axes"] for r in h),"/",sum(r["planned_axes"] for r in h),
              "on-time delivery",sum(r["timely_delivered_axes"] for r in h))
        subset=[r for r in h if r["matched_axes"]]
        print("DDS same-row session-weighted",np.mean([r["ros_prediction_rmse_um"] for r in subset]),
              np.mean([r["offline_same_rows_rmse_um"] for r in subset]))


if __name__=="__main__":
    main()
