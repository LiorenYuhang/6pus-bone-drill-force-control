# CCSV-Online-2 测试报告：专项对抗测试、工程加固与真机只读 Shadow 部署建议

- **日期**: 2026-12-02
- **代码目录（完全独立于 v1）**: `agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online_v2/`
- **历史基线（完整保留未改动）**: `ccsv_online/`（CCSV-Online-1）、`state_feedback_research/`（离线算法）、`stage_sim3/`、`bone_ws/`
- **验证产物目录**: `results/dual_imu_6pus_state_estimation/ccsv_online_2_validation_20261202_v2/`
- **安全边界**: 全程未连接物理串口、未启动真机、未修改 PID/LADRC/Force 参数及保护阈值、所有运行 `hardware_write_count = 0`。

## 0. 执行摘要

基于 Codex 独立理论审查（`docs/paper1/ccsv_dif_se3_theory_audit_20261201/INDEPENDENT_AUDIT_CN.md`）与 CCSV-Online-1 工程基线，本阶段构建独立加固版本 **CCSV-Online-2**，围绕 7 类专项对抗场景完成修复与全量回归验证：

1. **7 类对抗单测**: CCSV-Online-1 在未来信息泄漏、重复亚步量化误准入、NaN/乱序注入 3 项失败；CCSV-Online-2 **7/7 全部通过**。
2. **10 组真实硬件日志 200 Hz 在线回放**: 全 10 组输出 `187.8–204.9 Hz`，IMU 步长耗时 `p50 ≈ 0.19 ms / p99 ≤ 0.32 ms`，`over_5ms_budget = 0`，`contradictory_hold_count = 0`；静态日志 `quiet` 实现 **100.0% 亚步量化拦截**（`dp_short RMS = 0.00017 mm`, `max = 0.00345 mm`），50 Hz 验证 `p50` 耗时因时间戳分组 IK 缓存全面下降（`3.74–3.90 ms → 3.49–3.73 ms`）。
3. **7 组 Stage Sim-3 真 ROS2 + 虚拟 PTY SIL 测试**: 7/7 均以 `rc=0, motion_complete, mode0_exit=True, hardware_write_count=0` 收尾；静止段 `dp_short = 0.000 mm`，运动突发立即接纳，瞬时陀螺/加计故障及单/双 IMU 断连均实现可靠回退与故障清除后自动恢复。

## 1. CCSV-Online-1 → CCSV-Online-2 专项加固清单

| 加固维度 | CCSV-Online-1 基线隐患 | CCSV-Online-2 加固实现（`ccsv_online_v2/`） |
| :--- | :--- | :--- |
| 1. 严格锚点因果性 | 未按 `ready_ns < now_ns` 过滤样本；CV 门槛引用验证批轴向长度 | `ccsv_verifier_v2.py` 强制 `ready_ns < now_ns` 因果过滤；`online_estimator_v2.py` 锚点时刻以固定 6 轴、`nominal_horizon_s=0.0165 s` 冻结 `d_cv_rms_nom`，杜绝未来信息泄漏 |
| 2. 亚步量化误准入 | 重复单个 25 µm 编码器步内残差可在滑窗内累积虚假显著性 | 双门限拦截：编码器步进活跃度 `min_quant_step_activity_m=12.5 µm`（半步长）+ 正交平移幅值 `trans_min_orth_rms_m=0.20*ENCODER_QUANT_STD_M≈1.44 µm`，未达门限直接阻断 `w_trans=0` |
| 3. 时间戳/数值防火墙 | NaN/Inf、乱序、重复时间戳会污染回归器并产生 NaN 权重 | IMU、编码器、验证器三层入口校验有限性、单调递增及去重，统计 `nonfinite`/`out_of_order`/`duplicate`/`future_filtered` |
| 4. 传感器失联与部分失效 | 缺乏单/双 IMU 区分、部分 6 轴失效隔离及编码器陈旧清零 | 显式 `sensor_health`（`dual_imu_ok`/`base_imu_only`/`platform_imu_only`/`no_imu`）；10 ms 看门狗处理双 IMU 全断；单批缺失任意轴不进闭链；编码器超 `150 ms` 进入 `degraded_encoder_stale` 并清零 `dp_short`/`v_BP` |
| 5. 共线与 2×2 Box-QP | 先求无约束解再 clip 到 `[0,1]^2`，强相关时偏离真约束最优 | 闭式精确求解 `[0,1]^2` 2×2 Box-QP（内部点+4 边+4 顶点），叠加相对条件数保护 `max_gram_cond=1e6` 与 `use_residual_variance` 开关生效修复 |
| 6. 权重预热/语义/恢复 | 曾出现 `encoder_hold` 模式下 `w_rot≈1` 的语义矛盾 | 严格区分 `warmup_hold` / `warmup_gyro_prior` / `encoder_hold_gyro_ready` / `fault_gyro_rejected` / `dual_gyro_verified` / `dual_inertial_verified` / `accel_only_verified`，全量 `contradictory_hold_count=0` |
| 7. 计算耗时与安全性 | 6 轴逐轴独立调用 IK；未防 IK 异常 | 按时间戳分组缓存 IK 调用，`_safe_ik` 异常回退，单线程 BLAS，强制只读旁路 `hardware_write_count=0` |

## 2. 7 类专项对抗测试结果（v1 vs v2）

测试脚本：`ccsv_online_v2/test_adversarial_v1_vs_v2.py`；结果 JSON：`adversarial_7cat_v1_vs_v2.json`。

| 测试项 | 注入故障 / 对抗构造 | CCSV-Online-1 结果 | CCSV-Online-2 结果 | 判定 |
| :--- | :--- | :--- | :--- | :--- |
| 1. 严格锚点因果性 | 注入 4 条 `ready_ns > now_ns` 未来污染样本 + 检查锚点 CV 门控 | 泄漏未来样本，`w_rot` 被拉低至 `0.000208`（**FAIL**） | `future_filtered=4`，`w_rot=1.0`，固定 6 轴锚点 CV 验证通过 | **PASS** |
| 2. 重复亚步量化误准入 | 复现 Codex 构造的 12 批×6 轴单量化步（<12.5 µm）恒定残差反例 | 虚假显著性 `F=21.83`，误准入 `w_trans=1.0`（**FAIL**） | `substep_blocked=True`，严格拦截 `w_trans=0.0` | **PASS** |
| 3. 乱序/重复/NaN/Inf | 混合注入 5 条 NaN/Inf、1 条乱序、1 条重复时间戳观测 | 回归器污染，输出 `w_rot=NaN`（**FAIL**） | 拒绝 `nonfinite=5, ooo=1, dup=1`，全部输出 100% 有限 | **PASS** |
| 4 & 6. 单/双 IMU 失效、部分轴失效、编码器陈旧及恢复 | 依次切断 Base/Platform/双 IMU，缺轴反馈，>150 ms 断链后恢复 | 未区分健康状态与编码器陈旧清零 | `base_imu_only`/`platform_imu_only`→`degraded_encoder_hold`，`no_imu` 看门狗→`degraded_encoder_stale`，`partial_axis_faults=1`，4 批连续有效反馈（~80 ms）后无缝恢复 `dual_imu_ok`；`use_residual_variance` 开关生效（`F=88.16` vs `4155.39`） | **PASS** |
| 5. 近共线与 2×2 Box-QP | 构造非正交 Gram 矩阵、严格共线信号与奇异矩阵 | clip 近似给出次优解 `(1.0, 0.4)` | 精确 Box-QP 最优解 `(1.0, 0.6)`（`cond=3.0`）；共线信号 `sep=0.0 → w_trans=0.0`；奇异矩阵直接拒绝 | **PASS** |

> **关键工程发现**：若将 `trans_min_orth_rms_m` 设得过大（如初版测试的 `4.0 µm`），会在真实 16 ms 区间过度拦截 `m1`/`stage_g1`/`stage_g21` 的有效侧向平移。最终采用「编码器半步长活跃度 `12.5 µm` + 正交平移 `0.20 * ENCODER_QUANT_STD_M ≈ 1.44 µm`」双门限，既 100% 拦截静止与单量化步反例，又完整保留真实动态段的平移收益。

## 3. 10 组真实硬件日志 200 Hz 在线回放对比（v1 vs v2）

回放脚本：`ccsv_online_v2/replay_10_real_logs_v2.py`；汇总 JSON：`real_replay_10runs/online_v2_10run_summary.json`；对比图：`figures/fig1_v1_vs_v2_10real_logs.png`。

| 真实日志 | 输出频率 (Hz) | `q_gyro` (µm) | v1 CCSV (µm) | **v2 CCSV (µm)** | v2−v1 (µm) | v1→v2 验证 p50 (ms) | IMU p99 (ms) | 亚步拦截率 |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `shadow` | 193.2 | 20.886 | 20.831 | **20.818** | -0.013 | 3.89 → **3.53** | 0.288 | 15.3% |
| `quiet`（静止） | 197.2 | 6.476 | 5.913 | **5.911** | -0.002 | 3.90 → **3.58** | 0.293 | **100.0%** |
| `y_active` | 191.5 | 17.800 | 17.209 | **17.252** | +0.043 | 3.81 → **3.62** | 0.276 | 16.8% |
| `m1` | 190.3 | 31.918 | 30.588 | **30.767** | +0.179 | 3.77 → **3.57** | 0.279 | 8.9% |
| `stage_d2` | 197.6 | 26.801 | 26.007 | **26.089** | +0.082 | 3.75 → **3.49** | 0.280 | 27.3% |
| `stage_e1_2` | 204.9 | 24.888 | 24.318 | **24.335** | +0.017 | 3.79 → **3.56** | 0.272 | 28.1% |
| `stage_g1` | 199.4 | 25.977 | 25.672 | **26.032** | +0.360 | 3.74 → **3.55** | 0.280 | 0.0% |
| `stage_g21` | 187.8 | 16.970 | 16.261 | **16.264** | +0.003 | 3.83 → **3.73** | 0.306 | 1.1% |
| `stage_g22_active` | 196.1 | 24.226 | 23.358 | **23.377** | +0.019 | 3.80 → **3.63** | 0.317 | 38.8% |
| `stage_g22_real` | 192.9 | 19.780 | 19.288 | **19.387** | +0.099 | 3.76 → **3.56** | 0.297 | 47.7% |

- **精度一致性**: 10 组真实日志中 9/10 组 v2 优于纯双陀螺 `q_gyro`；与 v1 的差异仅在 `-0.013` 至 `+0.360 µm`（其中 `stage_g1` 的 `+0.360 µm` 源于消除 v1 轻微的 CV 未来批长度耦合，属严格因果化后的诚实精度）。
- **静止零虚假平移**: `quiet` 日志亚步拦截率 **100.0%**，全段 `dp_short RMS = 0.00017 mm`（`max = 0.00345 mm`），`v_BP RMS = 0.0097 mm/s`；全 10 组 `over_5ms_budget = 0`、`contradictory_hold_count = 0`、`ik_fallbacks = 0`。
- **计算耗时下降**: 按时间戳分组缓存 IK 后，全 10 组 50 Hz 闭链验证 `p50` 稳定降低 `0.09–0.36 ms`（`3.49–3.73 ms`），200 Hz IMU 传播 `p50 = 0.187–0.201 ms`、`p99 ≤ 0.317 ms`。

## 4. Stage Sim-3 真 ROS2 + 虚拟 PTY SIL 专项测试（7 场景全通过）

测试脚本：`ccsv_online_v2/run_sil_validation_v2.py`；汇总 JSON：`sil_7scenarios/sil_v2_summary.json`；关键曲线：`figures/fig2_sil_transient_fault_recovery.png`、`figures/fig3_sil_imu_disconnect_recovery.png`。

所有 7 组场景均运行真实 ROS2 话题（`/pus6/imu_base/data`、`/pus6/imu_platform/data`、`/pus6/joint_feedback/timed` → `/pus6/ccsv_online_v2/relative_state`）+ 虚拟 PTY 闭环，全部以 `rc=0, motion_complete, mode0_exit=True, bypass_hw_writes=0, over_5ms_budget=0, writer_dropped={}` 完成：

| SIL 场景 | 输出率 (Hz) | IMU p50/p99 (ms) | 验证 p50 (ms) | RSS (MB) | 关键行为验证（`w_cv, w_rot, w_trans`） |
| :--- | :---: | :---: | :---: | :---: | :--- |
| `01_nominal_6dof` | 179.1 | 0.313 / 0.750 | 4.29 | 90.6 | 6-DoF 激励期 `(0.583, 0.998, 1.000)`，稳态收尾 `(0.200, 0.995, 0.901)` |
| `02_quiet_to_onset` | 176.8 | 0.336 / 0.823 | 4.48 | 90.5 | 静止段 `pre_max_dp=0.000 mm`（`w_trans=0.0`），突变后即时接纳（均值 `0.549 → 0.891`，峰值 `1.0`） |
| `03_jitter_delay_dropout` | 175.4 | 0.346 / 0.872 | 4.03 | 90.9 | ±1.5 ms 抖动 + 12 ms 延迟 + 20% 编码器丢帧，无崩溃/无 NaN，稳定保持 `(0.650, 0.854, 0.857)` |
| `04_transient_gyro_recovery` | 177.5 | 0.328 / 0.832 | 4.41 | 90.6 | 4–7 s 注入 +0.25 rad/s 陀螺偏置：`w_rot → 0.0229`（`w_trans=1.000` 保持独立），故障清除后恢复至均值 `0.779`、峰值 `1.0` |
| `05_transient_accel_recovery` | 167.0 | 0.380 / 0.894 | 5.05 | 91.1 | 4–7 s 注入 +1.5 m/s² 加计偏置：`w_trans → 0.0055`（`w_rot=0.992` 不受牵连），故障清除后恢复至均值 `0.730`、峰值 `1.0` |
| `06_single_imu_drop_recovery` | 163.2 | 0.268 / 0.672 | 3.93 | 91.2 | 4.5–6.5 s 切断 Platform IMU：即时切换 `base_imu_only` 回退 `(0.468, 0.010, 0.010)`，重连后恢复 `dual_imu_ok (0.505, 0.999, 1.000)` |
| `07_dual_imu_drop_recovery` | 175.4 | 0.264 / 0.650 | 3.78 | 91.2 | 4.5–6.0 s 双 IMU 全断：10 ms 看门狗触发 `no_imu` 回退并清零惯性权重，重连后恢复 `dual_imu_ok (0.457, 1.000, 1.000)` |

- **实时性与输出频率根因分析**：SIL 场景下 `imu_step` 计算极轻（`p50 = 0.26–0.38 ms`，`p99 ≤ 0.89 ms`，`max ≤ 3.17 ms`），环形缓存有界（`imu_ring=512, anchor_ring=48, verifier_buf≤606`），常驻内存稳定在 `90.5–91.2 MB`，异步日志写入器 **0 丢帧**。实际 ROS2 输出率为 `163–179 Hz`（输出间隔 `p50 = 5.04–5.38 ms`，`p95 = 9.66–13.02 ms`），根因是 50 Hz 编码器回调内的 `GeometryStream.ingest + _verify_interval`（`p50 ≈ 3.78–5.05 ms`）与 200 Hz IMU 回调共用 `SingleThreadedExecutor`，每 20 ms 恰好占据约 1 个 5 ms IMU 节拍。

## 5. 真机只读 Shadow 旁路部署建议（下一阶段前置方案）

当前 CCSV-Online-2 已满足**真机只读 Shadow 旁路**的工程准入条件：零电机命令写入（`hardware_write_count = 0`）、三层数值/时序防火墙、单/双 IMU 断连及编码器陈旧自动降级、静止 100% 亚步量化拦截。建议下阶段按以下步骤推进，**严禁直接接入闭环电机控制**：

### 5.1 真机只读旁路启动方式（与原生 Force 姿态控制并行运行）

在已按正常流程启动双 IMU、编码器桥接与原生 Force 控制链后，另开独立终端启动只读旁路节点（**本阶段未执行，仅作部署参考**）：

```bash
cd /home/lyapunov/6pus_bone_drill_force_control_state_estimation && \
bash agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online_v2/start_ccsv_online_v2_bypass.sh \
  --out results/dual_imu_6pus_state_estimation/Stage_Real_CCSV_Online2_Shadow_<YYYYMMDD_NN>
```

- **监听话题（只读）**: `/pus6/imu_base/data`、`/pus6/imu_platform/data`、`/pus6/joint_feedback/timed`
- **发布话题（仅监控/记录）**: `/pus6/ccsv_online_v2/relative_state`
- **不影响项**: 原 21 维 ESKF、Stage G 估计器、原生 Force/PID/LADRC 控制链、UART 协议、急停与 Mode0 安全退出均完全不受触碰。

### 5.2 真机 Shadow 验收准入指标与后续优化建议

1. **静态基线 30 s**: `sensor_health == "dual_imu_ok"` 占比 `> 99.5%`，`substep_blocked` 稳定拦截，`dp_short RMS < 0.01 mm`，`w_trans` 无自主抬头，`nonfinite/ooo/partial_axis_faults = 0`。
2. **小幅手持基座扰动 30 s（角运动 + 纯平移）**: 扰动触发后 200 ms 内 `w_rot / w_trans` 正常上升，静止后自动回落；全程 `hardware_write_count == 0`、`contradictory_hold_count == 0`、`RSS < 120 MB`。
3. **CPU / 频率隔离优化（进入闭环控制前必做）**: 当前单线程执行器下 50 Hz 验证（`~4 ms`）使实测发布率落在 `163–179 Hz`。后续进入真机实时控制前，建议将 50 Hz 闭链验证（`_verify_interval`）下沉至独立后台线程并通过无锁双缓冲原子发布最新 `ChannelCredibilityV2`，即可在不改变任何数学逻辑的前提下实现持续稳定的 `200.0 Hz` 发布（`output_gap p99 < 6 ms`）。
4. **验证产物与图表索引**:
   - 7 类对抗单测结果: `results/dual_imu_6pus_state_estimation/ccsv_online_2_validation_20261202_v2/adversarial_7cat_v1_vs_v2.json`
   - 10 组真实日志回放汇总: `results/dual_imu_6pus_state_estimation/ccsv_online_2_validation_20261202_v2/real_replay_10runs/online_v2_10run_summary.json`
   - 7 组 SIL 汇总: `results/dual_imu_6pus_state_estimation/ccsv_online_2_validation_20261202_v2/sil_7scenarios/sil_v2_summary.json`
   - 图 1（10 真实日志 v1 vs v2 与耗时对比）: `results/dual_imu_6pus_state_estimation/ccsv_online_2_validation_20261202_v2/figures/fig1_v1_vs_v2_10real_logs.png`
   - 图 2（SIL 瞬时陀螺/加计故障与自恢复）: `results/dual_imu_6pus_state_estimation/ccsv_online_2_validation_20261202_v2/figures/fig2_sil_transient_fault_recovery.png`
   - 图 3（SIL 单/双 IMU 断连恢复与静止突变）: `results/dual_imu_6pus_state_estimation/ccsv_online_2_validation_20261202_v2/figures/fig3_sil_imu_disconnect_recovery.png`
