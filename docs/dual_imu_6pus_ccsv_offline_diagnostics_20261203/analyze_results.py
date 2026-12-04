"""Shared causal masks, curve-ready statistics, and domain diagnostics."""
import argparse
import csv
from pathlib import Path

import offline_replay as replay
import numpy as np

from run_ablations import METHODS
from run_replay import save_json


METHOD_SET = (*replay.METHOD_COLUMNS, "ccsv_replay", *[m for m in METHODS if m != "dual_acc_free"])


def write(path, rows):
    with path.open("x", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def stats(x):
    x = np.asarray(x, dtype=float)
    if len(x):
        return dict(rmse=float(np.sqrt(np.mean(x*x))), mae=float(np.mean(abs(x))),
                    bias=float(np.mean(x)), p95=float(np.quantile(abs(x), .95)))
    return dict(rmse=None, mae=None, bias=None, p95=None)


def rms(x):
    a = np.asarray(x, dtype=float)
    a = a[np.isfinite(a)]
    return float(np.sqrt(np.mean(a*a))) if len(a) else None


def vector_rms(x):
    a = np.asarray(x, dtype=float)
    valid = a.ndim == 2 and len(a) and np.any(np.isfinite(a).all(axis=1))
    return rms(np.linalg.norm(a, axis=1)) if valid else None


def quant(x, q):
    a = np.asarray(x, dtype=float)
    a = a[np.isfinite(a)]
    return float(np.quantile(a, q)) if len(a) else None


def read_npz(path):
    with np.load(path) as d:
        return dict(d)


def original_states(session):
    states = {k: {"p": [], "v": [], "q": []} for k in replay.METHOD_COLUMNS}
    for t,p in session.states:
        anchor = np.asarray(p["p_BP_m"])-p["dp_short_m"]
        cv = np.asarray(p["methods"]["encoder_cv"]["p_BP_m"])
        dt = (t-p["anchor_ns"])*1e-9
        vcv = (cv-anchor)/dt if dt > 0 else np.full(3, np.nan)
        for method in replay.METHOD_COLUMNS:
            short = p["methods"].get(method)
            if short is not None:
                states[method]["p"].append(short["p_BP_m"])
                states[method]["q"].append(short["q_pred_m"])
            else:
                states[method]["p"].append(anchor+p["w_cv"]*(cv-anchor))
                states[method]["q"].append([np.nan]*6)  # Reuse scored ablation CSV below.
            vel = (p["v_BP_m_s"] if method == "ccsv" else
                   p["w_cv"]*vcv if method == "ccsv_no_trans" else vcv)
            states[method]["v"].append(vel)
    return {k: {v: np.array(a) for v,a in fields.items()} for k,fields in states.items()}


def block_intervals(t, errors, mask, rng, candidate, baseline):
    if not np.any(mask):
        return 0, None, None
    rel = t[mask]-min(t[mask])
    blocks = np.unique(rel // 1_000_000_000)
    if len(blocks) < 5:
        return len(blocks), None, None
    indices = rel//1_000_000_000
    sums = np.array([[np.sum(errors[m][mask][indices == b]**2) for m in (candidate, baseline)]
                     for b in blocks])
    totals = np.sum(sums[rng.integers(0,len(blocks),(1000,len(blocks)))], axis=1)
    if np.any(totals[:,1] == 0):
        return len(blocks), None, None
    gain = 100*(1-np.sqrt(totals[:,0]/totals[:,1]))
    return len(blocks), *np.quantile(gain, [.025,.975]).tolist()


def read_comparison(session, base, cases):
    states = original_states(session)
    outputs = {case["name"]: read_npz(base/session.name/f"{case['name']}.npz") for case in cases}
    states["ccsv_replay"] = outputs["nominal"]
    path = base/"ablations"/session.name
    arrays = read_npz(path/"methods.npz")
    for name in METHODS:
        states[name] = {k: arrays[f"{name}__{k}"] for k in ("p", "v", "q", "quaternion")}
    i = np.array([r["index"] for r in session.pairs])
    ax = np.array([r["axis"]-1 for r in session.pairs])
    label = np.array([r["q_meas_m"] for r in session.pairs])
    q_all = {m: (np.array([r[f"{m}_q_m"] for r in session.pairs]) if m in replay.METHOD_COLUMNS else s["q"][i,ax])
             for m,s in states.items()}
    for name in replay.METHOD_COLUMNS[:-1]:
        np.testing.assert_allclose(q_all[name], states[name]["q"][i,ax], atol=1e-12, rtol=0)
    errs = {k: (v-label)*1e6 for k,v in q_all.items()}
    available = np.array([np.isfinite(errs[m]) for m in METHOD_SET]).all(axis=0)
    sens_support = np.array([np.isfinite(v["q"][i,ax]) for v in outputs.values()]).all(axis=0)
    common = available & sens_support
    return states, i, ax, label, q_all, errs, available, sens_support, common, outputs


def generate_session(session, root, cases, rng, result):
    name = session.name
    states,i,ax,label,q_all,errs,available,sens_support,common,outputs = read_comparison(session,root,cases)
    seg = np.array([r["segment"] for r in session.pairs])
    state_t = np.array([t for t,_ in session.states], dtype=np.int64)
    target_t = np.array([r["target_rx_ns"] for r in session.pairs], dtype=np.int64)
    accel = read_npz(root/"ablations"/name/"accel_diagnostics.npz")
    closure = replay.load(root/"ablations"/name/"closure.json")
    manifest = session.manifest
    raw_weights = np.array([p["w_trans"] for _,p in session.states])
    nominal = outputs["nominal"]
    w = nominal["confidence"][:,2]

    for j,r in enumerate(session.pairs):
        result["paired"].append(dict(session=name, segment=r["segment"], axis=r["axis"], anchor_cycle=r["anchor_cycle"],
           target_cycle=r["target_cycle"], state_ns=r["state_ns"], consume_ns=r["consume_ns"], target_rx_ns=r["target_rx_ns"],
           target_ready_ns=r["target_ready_ns"], used_all=bool(common[j]), q_meas_m=label[j],
           **{f"{k}_q_m": None if not np.isfinite(q_all[k][j]) else q_all[k][j] for k in METHOD_SET}))

    result["domain"].extend(dict(session=name, method=m, original_keys=len(i), valid_axis=int(np.isfinite(errs[m]).sum()),
                                 native_comparison_keys=int(available.sum()), all_sensitivity_keys=int(sens_support.sum()),
                                 shared_keys=int(common.sum())) for m in states)
    result["domain"].extend(dict(session=name, method=c["name"], original_keys=len(i),
                                 valid_axis=int(np.isfinite(outputs[c["name"]]["q"][i,ax]).sum()),
                                 native_comparison_keys=int(available.sum()), all_sensitivity_keys=int(sens_support.sum()),
                                 shared_keys=int(common.sum())) for c in cases)

    for phase in (*replay.PHASES, "all"):
        in_phase = (seg == phase) if phase != "all" else np.ones(len(i), bool)
        mask = common & in_phase
        unique_states = np.unique(i[mask])
        time_ranges = list(manifest["windows_ns"].get(phase, [])) if phase != "all" else [manifest["window_ns"]]
        for axis in range(-1,6):
            axis_mask = in_phase if axis == -1 else in_phase & (ax == axis)
            if axis == -1:
                possible = (manifest["recorded_nonfaulted_axes"] if phase == "all" else manifest["possible_by_phase"].get(phase,0))
            elif phase == "all":
                possible = sum(a[axis+1] for a in manifest["possible_by_axis"].values())
            else:
                possible = manifest["possible_by_axis"].get(phase, {}).get(axis+1,0)
            m = axis_mask & common
            n = int(m.sum())
            for k in METHOD_SET:
                result["metrics"].append(dict(session=name, phase=phase, axis="all" if axis < 0 else axis+1, method=k,
                       n=n, archived_axes=int(axis_mask.sum()), recorded_nonfaulted_axes=possible,
                       coverage=n/possible if possible else None,
                       **{f"{field}_um": v for field,v in stats(errs[k][m]).items()}))
        for m in METHOD_SET:
            for j,axis in enumerate("XYZ"):
                p = states[m]["p"][unique_states,j]*1e3
                v = states[m]["v"][unique_states,j]*1e3
                dp = p-states["gyro_only_short"]["p"][unique_states,j]*1e3
                dv = v-states["gyro_only_short"]["v"][unique_states,j]*1e3
                result["xyz"].append(dict(session=name,phase=phase,axis=axis,method=m,n=len(unique_states),
                      position_ptp_mm=float(np.ptp(p)) if len(p) else None,
                      speed_rms_mm_s=rms(v),
                      **{f"position_difference_{k}_mm": val for k,val in stats(dp[np.isfinite(dp)]).items()},
                      **{f"velocity_difference_{k}_mm_s": val for k,val in stats(dv[np.isfinite(dv)]).items()}))
        for test, ref in (("dual_gyro","encoder_cv"),("ccsv","dual_gyro"),("ccsv","ccsv_no_trans"),
                          ("dual_acc_short","gyro_only_short"),("dual_acc_closed","dual_acc_open")):
            t_rmse, r_rmse = rms(errs[test][mask]), rms(errs[ref][mask])
            blocks, lb, ub = block_intervals(target_t, errs, mask, rng, test, ref)
            result["gains"].append(dict(session=name,phase=phase,candidate=test,baseline=ref,n=int(mask.sum()),
                                        rmse_reduction_pct=100*(1-t_rmse/r_rmse) if r_rmse else None,
                                        within_session_blocks=blocks, block_percentile_2_5=lb, block_percentile_97_5=ub))

        if not np.any(mask):
            continue
        ix = unique_states
        sub = nominal["confidence"][ix]
        r_no = errs["ccsv_no_trans"][mask]
        delta = nominal["unweighted_dq"][i[mask],ax[mask]]*1e6
        diff_q = (q_all["ccsv"][mask]-q_all["ccsv_no_trans"][mask])*1e6
        sq = float(np.sum(delta*delta))
        oracle = float(np.clip(-(r_no@delta)/sq,0,1)) if sq else 0.
        result["gates"].append(dict(session=name,phase=phase,n=len(ix),paired_axes=int(mask.sum()),
              anchor_age_p50_ms=quant([(session.states[k][0]-session.states[k][1]["anchor_ns"])*1e-6 for k in ix],.5),
              anchor_age_p95_ms=quant([(session.states[k][0]-session.states[k][1]["anchor_ns"])*1e-6 for k in ix],.95),
              force_to_target_p50_ms=quant([(session.pairs[k]["target_rx_ns"]-session.pairs[k]["consume_ns"])*1e-6 for k in np.flatnonzero(mask)],.5),
              recorded_w_trans_active_fraction=float(np.mean(raw_weights[ix]>0)),replay_w_trans_active_fraction=float(np.mean(w[ix]>0)),
              replay_substep_fraction=float(np.mean(sub[:,5]>0)),replay_separability_lt_0_1=float(np.mean(sub[:,4]<.1)),
              replay_f_trans_le_3_5=float(np.mean(sub[:,3]<=3.5)),replay_w_trans_mean=float(np.mean(w[ix])),
              raw_translation_delta_xyz_rms_um=vector_rms(nominal["unweighted_dp"][ix]*1e6),
              raw_translation_delta_slider_rms_um=rms(delta),weighted_native_delta_slider_rms_um=rms(diff_q),
              no_translation_rmse_um=rms(r_no),raw_delta_to_residual_amplitude_ratio=rms(delta)/rms(r_no) if rms(r_no) else None,
              retrospectively_best_linear_scalar=oracle,retrospective_linear_gain_pct=100*(1-rms(r_no+oracle*delta)/rms(r_no)) if rms(r_no) else None))
        for key, values in accel.items():
            sub = values[ix]
            if sub.ndim == 1:
                result["accel"].append(dict(session=name,phase=phase,signal=key,axis="all",n=int(np.isfinite(sub).sum()),
                    mean=float(np.nanmean(sub)),rms=rms(sub),centered_rms=rms(sub-np.nanmean(sub)),p95_abs=quant(abs(sub),.95),unit="ms"))
                continue
            for j,axis in enumerate((*"XYZ","norm")):
                v = sub[:,j] if j<3 else np.linalg.norm(sub,axis=1)
                centered = (v-np.nanmean(v)) if j<3 else np.linalg.norm(sub-np.nanmean(sub,axis=0),axis=1)
                result["accel"].append(dict(session=name,phase=phase,signal=key,axis=axis,n=int(np.isfinite(v).sum()),
                    mean=float(np.nanmean(v)),rms=rms(v),centered_rms=rms(centered),p95_abs=quant(abs(v),.95),unit="m/s^2"))

        def in_time(stamp):
            return any(a <= stamp < b for a,b in time_ranges)
        js = [r for r in closure["jacobians"] if in_time(r["stamp_ns"])]
        update = [r for r in closure["innovations"] if in_time(r["stamp_ns"])]
        values = [r["scaled_condition"] for r in js]
        if js:
            vs = np.array([r["marginal_xyz_singular_values"] for r in js])
            joint_weak_xyz = np.sqrt(np.mean(np.asarray([r["weak_xyz_direction"] for r in js])**2,axis=0))
            blocks = {r["block"] for r in js}
            ob = [r for r in closure["relative_horizon_observability"] if r["block"] in blocks]
            result["geometry"].append(dict(session=name,phase=phase,n=len(js),
                condition_median=quant(values,.5),condition_p95=quant(values,.95),
                min_scaled_singular_median=quant([r["scaled_singular_values"][-1] for r in js],.5),
                **{f"marginal_xyz_s{j+1}_median": quant(vs[:,j],.5) for j in range(3)},
                **{f"weak_xyz_loading_{k}": x for k,x in zip("XYZ",joint_weak_xyz)},
                **{f"quant_sigma_{k}_um": quant([r["xyz_quant_sigma_um"][j] for r in js],.5) for j,k in enumerate("XYZ")},
                **{f"quant_sigma_known_R_{k}_um": quant([r["xyz_quant_sigma_known_rotation_um"][j] for r in js],.5) for j,k in enumerate("XYZ")},
                observability_rank_median_1e3=quant([r["rank_at_relative_1e3"] for r in ob],.5),
                observability_rank_median_1e6=quant([r["rank_at_relative_1e6"] for r in ob],.5),
                finite_difference_max=closure["fd_max_error"]))
        for v in ("open","closed_prior","closed_posterior"):
            q = [r[v]["slider_um"] for r in update if r[v]["slider_um"] is not None]
            xyz = [r[v]["xyz_um"] for r in update]
            result["closure"].append(dict(session=name,phase=phase,method=v,n_updates=len(update),n_feasible=len(q),
                                          slider_rmse_um=rms(q),position_residual_vector_rms_um=vector_rms(xyz),
                                          robust_weight_median=quant([r["weight"] for r in update],.5)))

        for case in cases:
            if case["kind"] in ("nominal","timing_reference"):
                continue
            s, ref = outputs[case["name"]], outputs[case["reference"]]
            error = (s["q"][i[mask],ax[mask]] - label[mask])*1e6
            ref_e = (ref["q"][i[mask],ax[mask]] - label[mask])*1e6
            shift = s["p"][ix] - ref["p"][ix]
            delta_vel = s["v"][ix] - ref["v"][ix]
            tr = s["confidence"][ix,2] - ref["confidence"][ix,2]
            d_rmse = rms(error)-rms(ref_e)
            result["sensitivity"].append(dict(session=name,phase=phase,scenario=case["name"],kind=case["kind"],
                reference=case["reference"],n_axes=int(mask.sum()),n_states=len(ix),
                position_vector_change_rms_um=vector_rms(shift*1e6), velocity_vector_change_rms_mm_s=vector_rms(delta_vel*1e3),
                **{f"position_{k}_change_rms_um": rms(shift[:,j]*1e6) for j,k in enumerate("XYZ")},
                **{f"velocity_{k}_change_rms_mm_s": rms(delta_vel[:,j]*1e3) for j,k in enumerate("XYZ")},
                unweighted_position_change_rms_um=vector_rms((s["acc_p"][ix]-ref["acc_p"][ix])*1e6),
                unweighted_velocity_change_rms_mm_s=vector_rms((s["acc_v"][ix]-ref["acc_v"][ix])*1e3),
                w_trans_change_rms=rms(tr), w_trans_active_fraction=float(np.mean(s["confidence"][ix,2]>0)),
                w_trans_active_reference=float(np.mean(ref["confidence"][ix,2]>0)),
                historical_closed_chain_reference_rmse_um=rms(ref["last_res"][ix]),
                historical_closed_chain_rmse_um=rms(s["last_res"][ix]),
                target_reference_rmse_um=rms(ref_e),target_rmse_um=rms(error),target_rmse_change_um=d_rmse,
                target_rmse_change_pct=100*d_rmse/rms(ref_e) if rms(ref_e) else None))

    series = dict(time_s=(state_t-manifest["window_ns"][0])*1e-9, common=np.isin(np.arange(len(state_t)),np.unique(i[common])),
                  native_w_trans=raw_weights, raw_translation_dp_um=nominal["unweighted_dp"]*1e6,
                  **{f"{m}_p": data["p"] for m,data in states.items()},
                  **{f"{m}_v": data["v"] for m,data in states.items()},
                  **{key:val for key,val in accel.items()})
    np.savez_compressed(root/"analysis"/f"{name}_series.npz",**series)
    return dict(original_keys=len(i), all_methods_keys=int(available.sum()),
                all_sensitivity_keys=int(sens_support.sum()), strict_common=int(common.sum()),
                score_availability_relative_to_original=float(np.mean(common)), hardware_write_count=0)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True, type=Path)
    args=parser.parse_args()
    root=args.out
    analysis=root/"analysis"
    analysis.mkdir(exist_ok=False)
    scenarios=replay.load(root/"scenarios.json")
    calibration=replay.load(replay.bootstrap_v2.DEFAULT_CALIBRATION)
    rng=np.random.default_rng(20261203)
    names=replay.load(root/"input_manifest.json")
    result={k:[] for k in ("paired","domain","metrics","xyz","gains","gates","accel","geometry","closure","sensitivity")}
    summary={name:generate_session(replay.load_session(name,calibration),root,scenarios,rng,result) for name in names}
    for k,v in result.items():
        write(analysis/f"{k}.csv", v)
    save_json(analysis/"summary.json",summary)


if __name__=="__main__":
    main()
