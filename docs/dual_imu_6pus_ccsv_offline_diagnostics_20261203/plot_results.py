"""Paper figures from the shared-mask A08 offline diagnostics."""
import argparse
import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from calibration_cases import LABELS, load


MAIN = "A086_3"
PHASES = ("static", "transition", "sustained", "recovery")
COLORS = ("#285f99", "#e47721", "#4d9664", "#983d73", "#668c90", "#7f725d", "#525ead")


def csv_rows(path):
    with path.open(newline="") as stream:
        return list(csv.DictReader(stream))


def values(rows, metric):
    return [float(r[metric]) for r in rows if r[metric] != ""]


def fig_save(fig, target):
    fig.savefig(target, dpi=160, bbox_inches="tight")
    plt.close(fig)


def figures_sensitivity(analysis, out):
    data = csv_rows(analysis/"sensitivity.csv")
    fig, panels = plt.subplots(1, 2, figsize=(13, 9), sharey=True, layout="constrained")
    ix = np.arange(len(LABELS))
    metrics = ("position_vector_change_rms_um", "target_rmse_change_pct")
    for ax, metric in zip(panels, metrics):
        for index, phase in enumerate(("static", "sustained")):
            selected = [r for r in data if r["kind"] == "OAT" and r["session"] == MAIN and r["phase"] == phase]
            plus = [float(next(r[metric] for r in selected if r["scenario"] == label+"_+1sigma")) for label in LABELS]
            minus = [float(next(r[metric] for r in selected if r["scenario"] == label+"_-1sigma")) for label in LABELS]
            lo, hi = np.minimum(plus, minus), np.maximum(plus, minus)
            xx = ix + (index-.5)*.29
            ax.hlines(xx, lo, hi, color=COLORS[index], linewidth=1.6)
            ax.scatter(plus, xx, marker="o", facecolors="none", edgecolors=COLORS[index], s=17, label=f"{phase} +1σ")
            ax.scatter(minus, xx, marker="x", color=COLORS[index], s=17, label=f"{phase} −1σ")
        ax.axvline(0, color=".5", lw=.8)
        ax.grid(axis="x", alpha=.22)
        ax.legend(fontsize=8)
    panels[0].set_yticks(ix, LABELS)
    panels[0].invert_yaxis()
    panels[0].set_xlabel("Output XYZ change, vector RMS (µm)")
    panels[1].set_xlabel("Signed change in matched slider RMSE (%)")
    fig.suptitle("A08.6 run 3 — conditional ±1σ sensitivity")
    fig_save(fig,out/"sensitivity_oat.png")

    fig, ax = plt.subplots(figsize=(10, 4.3), layout="constrained")
    groups = [(run, phase) for run in ("A085","A086_1","A086_2","A086_3") for phase in ("static","sustained")]
    data_by_phase = [(run, phase, values([r for r in data if r["kind"] == "MC" and r["session"] == run and r["phase"] == phase],
                                       "target_rmse_change_pct")) for run,phase in groups]
    keep = [(r,p,s) for r,p,s in data_by_phase if s]
    b = ax.boxplot([s for _,_,s in keep], patch_artist=True, tick_labels=[f"{r}\n{p}" for r,p,_ in keep])
    for (r,p,_), patch in zip(keep,b["boxes"]):
        patch.set_facecolor(COLORS[p=="sustained"])
        patch.set_alpha(.60)
    ax.axhline(0,color=".3",lw=.8)
    ax.set(ylabel="Change in matched slider RMSE (%)", title="Joint calibration Monte Carlo — conditional on host timing and nominal geometry")
    ax.grid(axis="y",alpha=.2)
    fig_save(fig,out/"sensitivity_monte_carlo.png")


def figures_accel(analysis,out):
    with np.load(analysis/f"{MAIN}_series.npz") as data:
        t = data["time_s"]
        keep = data["common"]
        labels = ("Differential specific force", "Dual-Acc minus Gyro Only (short)", "Recorded CCSV translation weight")
        fig, panels = plt.subplots(3,1, figsize=(11,8), sharex=True, layout="constrained")
        for i, k in enumerate("XYZ"):
            panels[0].scatter(t[keep],data["differential"][keep,i],s=3,color=COLORS[i],label=k)
            dp = (data["dual_acc_short_p"][:,i]-data["gyro_only_short_p"][:,i])*1e6
            panels[1].scatter(t[keep],dp[keep],s=3,color=COLORS[i],label=k)
        panels[2].scatter(t[keep],data["native_w_trans"][keep],color=COLORS[3],s=3)
        for ax, label, unit in zip(panels,labels,("m/s²", "µm", "Weight")):
            ax.set(title=label,ylabel=unit)
            ax.grid(alpha=.2)
        panels[0].legend(ncol=3)
        panels[-1].set_xlabel("Time from Shadow ON (s)")
        fig.suptitle("A08.6 run 3 — rated Force snapshots")
        fig_save(fig,out/"dual_imu_acceleration.png")


def figures_closure(root, out):
    d = load(root/"ablations"/MAIN/"closure.json")
    manifest = load(root/"input_manifest.json")[MAIN]
    lo,hi = manifest["window_ns"]
    time = lambda r: (int(r["stamp_ns"])-lo)*1e-9
    js = [r for r in d["jacobians"] if lo<=r["stamp_ns"]<hi]
    up = [r for r in d["innovations"] if lo<=r["stamp_ns"]<hi]
    fig, panels = plt.subplots(2,2, figsize=(13,8), layout="constrained")
    ax = panels[0,0]
    for idx, method in enumerate(("open","closed_prior","closed_posterior")):
        rows = [r for r in up if r[method]["slider_um"] is not None]
        residual = [np.sqrt(np.mean(np.array(r[method]["slider_um"])**2)) for r in rows]
        ax.plot([time(r) for r in rows], residual, color=COLORS[idx], lw=.75, label=method)
    ax.set(xlabel="Time from Shadow ON (s)", ylabel="Slider residual RMS (µm)", yscale="symlog",
           title="Same-batch innovation (fit epoch)")
    ax.legend(fontsize=8)
    ax = panels[0,1]
    qt = np.array([r["xyz_quant_sigma_um"] for r in js]); known = np.array([r["xyz_quant_sigma_known_rotation_um"] for r in js]); t=[time(r) for r in js]
    for i, axis in enumerate("XYZ"):
        ax.plot(t,qt[:,i],color=COLORS[i],label=f"{axis}, rotation unknown")
        ax.plot(t,known[:,i],color=COLORS[i],ls="--",label=f"{axis}, rotation given")
    ax.set(xlabel="Time from Shadow ON (s)",ylabel="LSB-only mapped σ (µm)",title="Geometry-conditioned XYZ sensitivity")
    ax.legend(fontsize=7,ncol=2)
    ax = panels[1,0]
    for j,v in enumerate(np.array([r["scaled_singular_values"] for r in js]).T):
        ax.plot(t,v,label=f"s{j+1}",lw=.9)
    ax.set(xlabel="Time from Shadow ON (s)",ylabel="Scaled singular value",title="Six-slider observation Jacobian")
    ax.legend(fontsize=7,ncol=3)
    ax = panels[1,1]
    for color,name in zip(COLORS,("static","sustained")):
        a,b=manifest["windows_ns"][name][0]
        block_idxs={int(r["block"]) for r in js if a<=r["stamp_ns"]<b}
        spectra=[w["normalized_singular_values"] for w in d["relative_horizon_observability"]
                 if w["block"] in block_idxs and len(w["normalized_singular_values"])==21]
        if spectra:
            ax.semilogy(np.arange(1,22),np.median(spectra,axis=0),"o-",ms=3,color=color,label=name)
    ax.axhline(1e-3, color=".4", lw=.7, ls="--")
    ax.set(xlabel="Singular direction",ylabel="Relative singular value",title="One-second scaled 21-state observability")
    ax.legend(fontsize=8)
    for ax in panels.flat:
        ax.grid(alpha=.2)
    fig_save(fig,out/"closure_observability.png")


def figures_methods(analysis,out):
    rows = csv_rows(analysis/"metrics.csv")
    panels_of_methods = (
        (("encoder_cv","dual_gyro","ccsv","ccsv_no_trans"),
         ("Encoder CV","Dual Gyro","CCSV Full","CCSV w/o Translation"), "Recorded predictors at native horizon"),
        (("gyro_only_short","base_acc_short","platform_acc_short","dual_acc_short"),
         ("Gyro Only","Base Acc","Platform Acc","Dual Acc"), "Matched short updates, every encoder batch"),
        (("gyro_only_open","base_acc_open","platform_acc_open","dual_acc_open","dual_acc_closed"),
         ("Gyro Only","Base Acc","Platform Acc","Dual Acc open","Dual Acc + closure"), "One-second initialization blocks"),
    )
    fig, panels=plt.subplots(3,1,figsize=(11,9),sharex=True,layout="constrained")
    for ax,(keys,labels,title) in zip(panels,panels_of_methods):
        n = len(keys)
        for j,(key, label) in enumerate(zip(keys,labels)):
            y = [float(next(r["rmse_um"] for r in rows if r["session"]==MAIN and r["phase"]==s and r["axis"]=="all" and r["method"]==key))
                 for s in PHASES]
            ax.bar(np.arange(len(PHASES))+(j-(n-1)/2)*.15, y, .145,color=COLORS[j],label=label)
        ax.set(title=title,ylabel="Slider RMSE (µm)")
        ax.grid(axis="y",alpha=.2)
        ax.legend(ncol=n,fontsize=8)
    panels[-1].set_xticks(np.arange(len(PHASES)),PHASES)
    fig.suptitle("A08.6 run 3 — identical rated axis samples")
    fig_save(fig,out/"algorithm_comparison.png")

    fig, ax=plt.subplots(figsize=(11,4),layout="constrained")
    for j,(name,label) in enumerate(zip(*panels_of_methods[0][:2])):
        r = [next(r for r in rows if r["session"]==MAIN and r["phase"]=="sustained" and r["axis"]==str(axis) and r["method"]==name) for axis in range(1,7)]
        ax.bar(np.arange(1,7)+(j-1.5)*.18,[float(s["rmse_um"]) for s in r],.17,color=COLORS[j],label=label)
    ax.set(xlabel="Slider axis", ylabel="RMSE (µm)", title="A08.6 run 3 — sustained motion by axis",xticks=np.arange(1,7))
    ax.grid(axis="y",alpha=.2)
    ax.legend(ncol=4,fontsize=9)
    fig_save(fig,out/"algorithm_per_axis.png")


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out",type=Path,required=True)
    args=parser.parse_args()
    root=args.out
    out=root/"figures"
    out.mkdir(exist_ok=False)
    figures_sensitivity(root/"analysis",out)
    figures_accel(root/"analysis",out)
    figures_closure(root,out)
    figures_methods(root/"analysis",out)


if __name__ == "__main__":
    main()
