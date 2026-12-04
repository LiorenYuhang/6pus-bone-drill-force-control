"""Summarize shared rows with separate axis-lead and feedback-batch strata."""
import argparse
from collections import defaultdict
import csv
import json
from pathlib import Path
import sys

from replay_a072 import HERE, METHODS, RESULTS
sys.path.insert(0, str(HERE.parent / "ccsv_online_v2_1_a07"))
from score_a07 import summary_rows as legacy_summary
import score_a07
import numpy as np


def csv_rows(path, rows):
    with path.open("x", newline="") as file:
        writer=csv.DictWriter(file,fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def metrics(groups):
    score_a07.METHODS=METHODS
    return list(legacy_summary(groups))


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("result",type=Path)
    args=p.parse_args()
    folder=args.result
    datasets={}
    for path in sorted(folder.glob("*/paired.jsonl")):
        datasets[path.parent.name]=[json.loads(x) for x in path.open()]
    groups=defaultdict(list)
    batch_counts=defaultdict(set)
    paired_old=defaultdict(list)
    thresholds={"axis_lead":(15,20,25),"batch_interval":(20,25,35)}
    labels=("low","mid","high","tail")
    for run,rows in datasets.items():
        old_path=RESULTS/"ccsv_online_2_1_a07_20261202"/"replay"/run/"paired.jsonl"
        archive=[json.loads(x) for x in old_path.open()]
        for r,old in zip(rows,archive,strict=True):
            identity=("run","anchor_ns","state_ns","target_rx_ns","ready_ns","axis","q_meas_m")
            assert all(r[k]==old[k] for k in identity)
            if not r["predictions_m"]:
                continue
            pred=r["predictions_m"]
            errors=np.asarray([(pred[k]-r["q_meas_m"])*1e6 for k in METHODS])
            bins=[("session",run),("motion",r["motion"]),("session_motion",run+"/"+r["motion"])]
            for kind,t_field in (("axis_lead","target_rx_ns"),("batch_interval","ready_ns")):
                ms=(r[t_field]-r["anchor_ns"])*1e-6
                name=labels[np.searchsorted(thresholds[kind],ms,side="right")]
                bins.extend(((kind,name),("session_"+kind,run+"/"+name)))
            for kind,name in bins:
                groups[kind,name,"all"].append((run,errors))
                groups[kind,name,r["axis"]+1].append((run,errors))
                batch_counts[kind,name].add((run,r["ready_ns"]))
            if "online_ccsv" in old["predictions_m"]:
                paired_old[run].append(np.asarray([old["predictions_m"]["online_ccsv"]-r["q_meas_m"],
                                                    pred["cadence_only"]-r["q_meas_m"],
                                                    pred["online_ccsv"]-r["q_meas_m"]])*1e6)
    rows=metrics(groups)
    for r in rows:
        r["stratum_distinct_batches"]=len(batch_counts[r["split"],r["group"]])
    csv_rows(folder/"metrics.csv",rows)
    older=[]
    primary=[]
    for run,values in paired_old.items():
        values=np.asarray(values)
        rmse=np.sqrt(np.mean(values**2,axis=0))
        older.append(dict(run=run,n=len(values),archived_rmse_um=rmse[0],cadence_only_rmse_um=rmse[1],
                          new_rmse_um=rmse[2],max_reconstructed_old_error_um=np.max(np.abs(values[:,0]-values[:,1]))))
    csv_rows(folder/"same_rows_old_vs_new.csv",older)
    for motion in ("all","static_reference","dynamic_reference"):
        relevant=[r for r in rows if r["axis"]=="all" and
                 (r["split"]=="session" if motion=="all" else
                  r["split"]=="session_motion" and r["group"].endswith("/"+motion))]
        cv={r["group"]:r["rmse_um"] for r in relevant if r["method"]=="encoder_cv"}
        for method in METHODS:
            chosen=[r for r in relevant if r["method"]==method]
            values=[r["rmse_um"] for r in chosen]
            mean=np.mean(values)
            base=np.mean([cv[r["group"]] for r in chosen])
            primary.append(dict(motion=motion,method=method,sessions=len(chosen),axes=sum(r["n"] for r in chosen),
                                mean_session_rmse_um=mean,gain_vs_cv_pct=100*(1-mean/base)))
    csv_rows(folder/"session_weighted.csv",primary)

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, axes=plt.subplots(1,2,figsize=(12,5),layout="constrained")
    for ax,kind,bin_names in zip(axes,("axis_lead","batch_interval"),
                                (("<15","15–<20","20–<25","≥25"),("<20","20–<25","25–<35","≥35")),strict=True):
        counts=[len(batch_counts[kind,n]) for n in labels]
        ax.bar(bin_names,counts,color="#446992")
        for i,count in enumerate(counts):
            ax.annotate(str(count),(i,count),xytext=(0,4),textcoords="offset points",ha="center")
        ax.set_yscale("symlog",linthresh=5)
        ax.set_xlabel("Axis prediction lead (ms)" if kind=="axis_lead" else "Feedback batch interval (ms)")
        ax.set_ylabel("Distinct session/batch pairs")
        ax.grid(axis="y",alpha=.3)
    fig.savefig(folder/"a072_support_by_timing.png",dpi=160)
    print("A07.2 matched",sum(r["n"] for r in rows
          if r["axis"]=="all" and r["split"]=="session" and r["method"]=="online_ccsv"))


if __name__=="__main__":
    main()
