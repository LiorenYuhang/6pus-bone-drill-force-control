"""Plot subscriber delivery and measured scheduling latency from A06 run files."""
import argparse
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def metric_plot(paths, out):
    fig,axes=plt.subplots(3,1,figsize=(12,10),layout="constrained")
    for path in paths:
        window=json.loads((path/"window.json").read_text())
        lo,hi=window["start_ns"],window["end_ns"]
        with (path/"received.csv").open() as f:
            rows=[r for r in csv.DictReader(f) if r["sequence"]]
        recv=np.array([int(r["receive_ns"]) for r in rows],dtype=np.int64)
        rel=(recv-lo)/1e9
        seconds=np.arange(int((hi-lo)/1e9)+1)
        per_second=np.histogram(rel,bins=seconds)[0]
        line,=axes[0].step(seconds[:-1],per_second,where="post",label=path.name,linewidth=1.3)
        gaps=np.diff(recv)/1e6
        axes[1].plot(rel[1:],gaps,color=line.get_color(),alpha=.72,lw=.5,label=path.name)
        age=np.sort([(int(r["receive_ns"])-int(r["stamp_ns"]))/1e6 for r in rows])
        axes[2].plot(age,100*np.arange(1,len(age)+1)/len(age),color=line.get_color(),label=path.name,lw=1.3)
    axes[0].axhline(195,color="black",linestyle="--",label="195 per complete second")
    axes[1].axhline(20,color="black",linestyle="--",label="20 ms maximum")
    axes[2].axvline(10,color="black",linestyle="--",label="10 ms p99 limit")
    axes[2].axhline(99,color=".55",linestyle=":")
    axes[0].set(ylabel="Subscriber packets / s",xlabel="Time in measurement window (s)")
    axes[1].set(ylabel="Subscriber inter-arrival gap (ms)",xlabel="Time in measurement window (s)")
    axes[2].set(ylabel="Empirical cumulative share (%)",xlabel="Subscriber receive time minus state time (ms)")
    for ax in axes:
        ax.grid(alpha=.2)
        ax.legend(fontsize=8,loc="best")
    fig.suptitle("CCSV Online 2.1 — A06 subscriber timing on NUC13")
    fig.savefig(out,dpi=165)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out",type=Path,required=True)
    parser.add_argument("--faults",action="store_true")
    parser.add_argument("runs",nargs="+",type=Path)
    args=parser.parse_args()
    if args.faults:
        fault_plot(args.runs,args.out)
    else:
        metric_plot(args.runs,args.out)


def fault_plot(paths,out):
    fig,axes=plt.subplots(len(paths),1,figsize=(12,3.4*len(paths)),squeeze=False,layout="constrained")
    for (ax,),path in zip(axes,paths):
        window=json.loads((path/"window.json").read_text())
        lo=window["start_ns"]
        with (path/"received.csv").open() as f:
            rows=[r for r in csv.DictReader(f) if r["sequence"]]
        seconds=[(int(row["receive_ns"])-lo)/1e9 for row in rows]
        valid=[row["state_valid"]=="True" for row in rows]
        for weight in ("w_cv","w_rot","w_trans"):
            ax.plot(seconds,[float(r[weight]) for r in rows],lw=.8,label=weight)
        ax.step(seconds,valid,where="post",lw=1.3,color="black",label="State valid")
        for kind,start,end in window["faults"]:
            ax.axvspan((start-lo)/1e9,(end-lo)/1e9,alpha=.18,color="tab:red")
            ax.text(((start+end)/2-lo)/1e9,.9,kind,ha="center",fontsize=8)
        ax.set(title=path.name,ylim=(-.05,1.10),xlabel="Time in measurement window (s)",
               ylabel="Published weights and validity")
        ax.grid(alpha=.2)
        ax.legend(loc="lower right",ncols=4,fontsize=8)
    fig.savefig(out,dpi=165)


if __name__=="__main__":
    main()
