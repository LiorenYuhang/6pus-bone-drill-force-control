# Stage G implementation

Human-facing conclusions and commands: `docs/dual_imu_6pus_stage_g_results.md`.
All new computation artifacts are under `results/dual_imu_6pus_state_estimation/Stage_G_offline_20261129_120254/`.
No existing stage, calibrated transform, PID, UART or protection configuration was changed.

Stage G1 common-braking correction and actual software results: [G1_RESULTS.md](G1_RESULTS.md).
This replaces the invalid per-leg monotonicity prerequisite with exact-IK
common-path interval feasibility. Original reference constraints and final-hold
conditions remain. One full dynamic three-process Mock completed; two static
Mock attempts still hit pre-runout IMU freshness protection (details in report).

## Modules

- `g_attitude.py`: adapt the native fixed-C90 quaternion interface to the saved separate measured mounts. Native Base SO(3) inverse feedforward, Platform-world LADRC feedback, gains, residual limits and observer continuity are retained.
- `g_translation.py`: calibrated mechanical-origin dual inertial increments, matched-filter world-relative FK subtraction, explicit process prediction when an acceleration channel is missing, conditional covariance. Default common corner 0.08 Hz; 0.04/0.06 Hz alternatives are evaluated, not advertised as superior.
- `g_reference.py`: stopping-distance task guide, lexicographic orientation/common-XYZ/coast progress before exact IK; same stroke/v/a limits and 8 ms optimization budget. Common incoming-task-twist braking uses actual sample intervals and exact IK; no per-leg target clipping.
- `g_adapter.py`: Stage E1 geometry_gyro observer, causal per-axis encoder history and native plan integration; stationary activation origin and existing one-second quintic translation handover.
- `estimator.py`: existing read-only ROS subscription chain, 200 Hz state timer, original timestamps, async writer. Does not own a hardware port.
- `run_stage_g.py`, `bone_ws/scripts/run_stage_g.sh`: retained single-Child native lifecycle, operator prompts, collector and perf records. Hardware only on explicit invocation.
- `history_g.py`, `evaluate_references.py`, `replay_g.py`, `simulate_g.py`, `plot_results.py`: offline evaluations.
- `mock_chain.py`: native three processes + ROS mock IMUs/observer/collector on an isolated DDS domain, FakeBus only.
- `experimental_integrator.py`: rejected weak-damping integration experiment. Its static drift is preserved as a negative result; runtime does not import it.

## Coordinates and model

`T_AB` maps coordinates from B to A. `R_WB` is a manufacturer fused-quaternion increment through the measured Base mount, anchored to initial Base mechanical orientation. `R_BP,r_BP` are geometry_gyro relative mechanical states, not absolute world-position observations.

For either calibrated sensor i, with `C_M_I`, lever `l_M`, body angular rate `w_M`, and causal fitted angular acceleration `alpha_M`:

```
a_origin_W = R_WM [ C_M_I (a_I-b_a) - alpha_M x l_M
                   - w_M x (w_M x l_M) ] + g_W
```

Base uses its own fused attitude; Platform gravity uses its own fused-quaternion increment anchored once to initial FK, avoiding conversion of delayed/noisy FK tilt into fictitious gravity-projection acceleration. Alpha remains a causal 60 ms gyro fit. Saved mount/lever/bias files are read unchanged. No device timestamp or TID is fabricated; original host-arrival times are retained and no negative time-offset backdating is applied.

Let `d=R_WB r_BP`, `d_dot=R_WB(v_BP+w_B x r_BP)`, `L(s)=s/(s+w)^3`, `H(s)=s^2 L(s)`. After the declared static activation origin:

```
p_B_hat = weight_B L[a_B] + (1-weight_B) ( L[a_P] - H[d] )
v_B_hat = derivative of that same matched-filter state
weight_B = variance_P / (variance_B + variance_P)
w = 2*pi*0.08 rad/s
```

Exact causal first-order-hold state transitions use only the previous and now-available sample. A missing acceleration is an explicitly uncertain process prediction, never a substituted raw observation. The Platform-relative initial velocity term is retained; Base zero initial velocity is assumed only in the operator-declared static baseline. No online ZUPT or forced zero velocity is used. Conditional covariance includes sample noise/static-mean uncertainty and an engineering unknown-input prior of 0.05 m/s² during missing input; it excludes common bias drift, mount/FK/gravity-model errors and their correlations. It is not an absolute-accuracy bound.

The filtered relative geometric term must use the SAME `H`; subtracting unfiltered FK displacement would invent Base motion during Platform-only motion. Noisy 50 Hz positions are not twice differentiated.

DC world position and common constant velocity are unobservable with the allowed sensors. Washout and low-frequency phase error remain. New ideal-position phase is `3 atan(fc/f)`, and its in-phase sign changes below `sqrt(3)*fc` (~0.139 Hz for default); this is not an all-frequency displacement sensor. E1 crossover is ~0.216 Hz. Static noise increases as the corner decreases; the weakly damped/unbounded candidate failed actual E0 and was rejected.

### Reference advancement

Use full requested attitude independently from XYZ. A one-sample stopping-distance guide solves `d=v*dt+v²/(2*a)` for each task direction's maximum IK change; a shared task-pose optimization then maximizes rotation progress first, XYZ second. It evaluates exact IK and all six v/a/stroke inequalities. The ballistic coast is common task motion, not six independent target shapers. Original 6.283 mm/s and 19.928 mm/s² constraints remain. Exact accepted pose/IK is separate from measured feedback FK.

Finite actuator capacity still couples tasks: lexicographic instantaneous priority cannot guarantee identical future attitude performance to an attitude-only experiment under arbitrary XYZ requests. The simulation explicitly measures this remaining tradeoff.

## Reproduce (offline, no ports)

From repository root:

```bash
source /opt/ros/jazzy/setup.bash
source bone_ws/install/setup.bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
G=agent_docs/stages/dual_imu_6pus_state_estimation/stage_g
OUT="$PWD/results/dual_imu_6pus_state_estimation/Stage_G_replay_$(date +%Y%m%d_%H%M%S)"
python3 "$G/replay_g.py" --out "$OUT/validated_replay"
python3 "$G/history_g.py" --out "$OUT/history"
python3 "$G/evaluate_references.py" --out "$OUT/references"
python3 "$G/evaluate_references.py" --runtime-budget-ms 8 --out "$OUT/runtime_references"
python3 "$G/simulate_g.py" --out "$OUT/simulation"
python3 "$G/plot_results.py" --out "$OUT"
python3 -m pytest -q "$G/tests" agent_docs/stages/dual_imu_6pus_state_estimation/stage_e1/test_e1.py
ROS_DOMAIN_ID=121 ROS_LOCALHOST_ONLY=1 python3 "$G/mock_chain.py" --out "$OUT/mock"
```

All targets must be new directories. The earlier native test's two HISTORY cases use data left in the original Force tree; the research copy intentionally does not duplicate that input. The remaining native direct-reference cases ran against the research sources; both historical cases also passed when only their HISTORY variable was pointed read-only at the retained original directory. No expected assertion was changed.

Reference replay is open-loop counterfactual reference computation on the original task requests. It does not generate new physical FK data or re-identify plant response. The coupled simulation uses an illustrative 120 ms first-order actuator, synthetic dual IMUs, quantized encoders and actual IK/FK. The native FakeBus run is a separate software/lifecycle test, not that dynamic plant model or hardware qualification.
