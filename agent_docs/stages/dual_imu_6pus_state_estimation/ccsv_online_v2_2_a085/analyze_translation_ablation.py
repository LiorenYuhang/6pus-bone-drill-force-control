"""Output-only w_trans ablation at the identical logged Force snapshots."""
import argparse
import csv
import json
from pathlib import Path
import sys

import numpy as np
from scipy.spatial.transform import Rotation

HERE = Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.with_name("ccsv_online_v2_2_a082")))
from analyze_a082 import DEFAULT_GEOMETRY
from pus6_kinematics import Analytical6PusKinematics


def statistics(values):
    a = np.asarray(values)
    if not len(a):
        return dict(n=0,rmse_um=None,mae_um=None,bias_um=None,p95_abs_um=None)
    return dict(n=len(a),rmse_um=float(np.sqrt(np.mean(a*a))),mae_um=float(np.mean(abs(a))),
                bias_um=float(np.mean(a)),p95_abs_um=float(np.quantile(abs(a),.95)))


def analyze(session, out):
    kin = Analytical6PusKinematics(config_path=DEFAULT_GEOMETRY)
    source = session/"force/control/a082_force_cycles.jsonl"
    states = {}
    max_native_difference = 0.
    max_inactive_difference = 0.
    with source.open() as stream:
        for line in stream:
            row = json.loads(line)
            if row["experiment_phase"]!="shadow_on" or not row["valid"]:
                continue
            p = row["snapshot"]
            if p["methods"] is None:
                continue
            original = np.asarray(p["q_pred_m"])
            xyz = np.asarray(p["p_BP_m"])
            orientation = Rotation.from_quat(p["quat_BP_xyzw"]).as_euler("xyz")
            full = np.asarray(kin.inverse_kinematics(np.r_[xyz,orientation]))
            max_native_difference = max(max_native_difference,float(np.max(abs(full-original))))
            anchor = xyz - np.asarray(p["dp_short_m"])
            cv = np.asarray(p["methods"]["encoder_cv"]["p_BP_m"])
            # Original synthesis is p_base + w_trans*(p_acc-p_cv).
            # Set only the output term to zero; keep the original orientation,
            # encoder baseline, weights, timestamps and target labels.
            q = np.asarray(kin.inverse_kinematics(np.r_[anchor+p["w_cv"]*(cv-anchor),orientation]))
            if p["w_trans"]==0:
                max_inactive_difference = max(max_inactive_difference,float(np.max(abs(q-original))))
            states[row["cycle_start_ns"]]=(p["w_trans"],q)
    if max(max_native_difference,max_inactive_difference)>1e-10:
        raise ValueError("logged output or inactive-channel identity failed")
    rows = []
    with (session/"a085_analysis/segmented_pairs.csv").open() as stream:
        for pair in csv.DictReader(stream):
            w,q = states[int(pair["consume_ns"])]
            index = int(pair["axis"])-1
            label = float(pair["q_meas_m"])
            rows.append(dict(**pair,w_trans=w,ccsv_no_trans_q_m=q[index],
                             ccsv_error_um=(float(pair["ccsv_q_m"])-label)*1e6,
                             ccsv_no_trans_error_um=(q[index]-label)*1e6))
    summary = {}
    for segment in ("static","transition","sustained","recovery"):
        summary[segment] = {}
        for label in ("all","positive"):
            selection = [r for r in rows if r["segment"]==segment and (label=="all" or r["w_trans"]>0)]
            full,ablated = (statistics([r[k] for r in selection]) for k in ("ccsv_error_um","ccsv_no_trans_error_um"))
            summary[segment][label] = dict(full=full,output_without_w_trans=ablated,
                full_vs_without_pct=100*(1-full["rmse_um"]/ablated["rmse_um"]) if ablated["rmse_um"] else None)
    out.mkdir(parents=True,exist_ok=False)
    with (out/"paired_output_ablation.csv").open("x") as stream:
        writer = csv.DictWriter(stream,fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    (out/"summary.json").write_text(json.dumps(dict(metrics=summary,
        max_recomputed_native_q_difference_m=max_native_difference,
        max_inactive_identity_difference_m=max_inactive_difference),indent=2,allow_nan=False)+"\n")


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("session",type=Path)
    p.add_argument("--out",type=Path,required=True)
    a=p.parse_args()
    analyze(a.session,a.out)
