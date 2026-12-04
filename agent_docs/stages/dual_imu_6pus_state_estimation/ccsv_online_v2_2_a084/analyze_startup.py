"""Analyze the original Force startup trace when the A08.4 ON window did not start."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


def read(path):
    with path.open() as stream:
        return [json.loads(line) for line in stream]


def analyze(run, out):
    force = run/"force"
    control = force/"control"
    fault = json.loads((control/"parent_fault.json").read_text())
    terminal = json.loads((control/"force_shutdown.json").read_text())
    stamp = fault["ns"]
    cycle = [r for r in read(control/"child_perf_cycles.jsonl") if r["cycle_start_ns"] < stamp]
    bridge = read(control/"bridge_feedback_pipeline.jsonl")
    raw, = (force/"raw").iterdir()
    imu = {side:[r for r in read(raw/f"{side}_imu.jsonl") if r["monotonic_ns"] < stamp]
           for side in ("base","platform")}
    times = np.asarray([r["cycle_start_ns"] for r in cycle],dtype=np.int64)
    gap = np.diff(times)*1e-6
    work = np.asarray([(r["cycle_end_ns"]-r["cycle_start_ns"])*1e-6 for r in cycle])
    t = lambda ts: (np.asarray(ts,dtype=np.int64)-stamp)*1e-9
    out.mkdir(parents=True,exist_ok=False)
    with (out/"startup_cycles.csv").open("x") as stream:
        writer = csv.writer(stream)
        writer.writerow(("force_sequence","cycle_start_ns","cycle_end_ns","work_ms"))
        writer.writerows((r["uart_cycle_sequence"],r["cycle_start_ns"],r["cycle_end_ns"],w)
                         for r,w in zip(cycle,work))
    summary = dict(fault=fault["error"], force_cycles=len(cycle), force_hz=float((len(times)-1)*1e9/(times[-1]-times[0])),
                   max_gap_ms=float(gap.max()), work_p50_p95_p99_ms=np.quantile(work,[.50,.95,.99]).tolist(),
                   bridge_records_before_abort=sum(r["t_bridge_recv_ns"] < stamp for r in bridge),
                   bridge_max_ipc_age_ms=max(r["ipc_age_ms"] for r in bridge),
                   bridge_max_gap_ms=max(r["feedback_gap_ms"] for r in bridge),
                   imu_records_before_abort={key:len(rows) for key,rows in imu.items()},
                   mode0_confirmed=terminal["position_hold_confirmed"], shadow_on_cycles=0)
    (out/"summary.json").write_text(json.dumps(summary,indent=2)+"\n")
    fig, axes = plt.subplots(4,1,sharex=True,figsize=(10,8),layout="constrained")
    axes[0].plot(t(times[1:]),gap,".")
    axes[1].plot(t(times),work,".")
    axes[2].plot(t([r["t_bridge_recv_ns"] for r in bridge]),[r["ipc_age_ms"] for r in bridge],".")
    for side,rows in imu.items():
        sensor = [r["raw"]["angular_velocity"] for r in rows]
        norm = np.linalg.norm([[v[key] for key in "xyz"] for v in sensor],axis=1)
        axes[3].plot(t([r["monotonic_ns"] for r in rows]),norm,label=side)
    axes[3].legend()
    for ax,label in zip(axes,("Force cycle gap (ms)","Force work (ms)","Bridge IPC age (ms)","Gyro norm (rad/s)")):
        ax.set_ylabel(label)
        ax.axvline(0,ls="--",color="tab:red",label="Parent abort")
        ax.grid(alpha=.25)
    axes[-1].set_xlabel("Seconds relative to initial-hold abort")
    fig.savefig(out/"force_startup_abort.png",dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("session",type=Path)
    p.add_argument("--out",type=Path,required=True)
    a = p.parse_args()
    analyze(a.session,a.out)
