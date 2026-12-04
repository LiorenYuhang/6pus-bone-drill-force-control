# CCSV-Online-2.1 A07 十组真机日志因果配对

**2026-12-02 · 冻结 A07 验收未通过。** 十组固定计划 43,444 个轴样本，九种方案共同有效 42,550 个（97.94%），仅四组达到每会话 99% 要求。894 个失配中，890 个在指定 Base 状态时刻没有在线包，4 个在线包已标记 IMU 缺失。冻结评分器的键、时序和发布来源检查通过。所有预测指标均基于同一个共同有效集合，解释范围限于留出编码器位置。

## 来源与因果核查

使用冻结清单的十组历史日志、稳定窗、h1、锚点 stride 3 和原始逐轴 RX。读取日志时沿用原加载器，Base 与 Platform IMU 可用时刻为历史记录的主机单调回调时间。ROS header 与回调 ROS 时钟差用于推导发布年龄及去重身份。它只能支持主机侧回放因果性。IMU 设备采样时刻、硬件同步误差及同时独立外部位姿真值均为 **UNAVAILABLE**。编码器整批只在记录的回调时刻交付，逐轴 RX 决定预测的截止时刻。保存输入清洗、接收/接受计数、源路径和无效原因。  
[冻结计划](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/ccsv_online_2_1_a07_20261202/../ccsv_online_2_acceptance_20261202/a07_historical_plan/manifest.json) · [因果审计](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/ccsv_online_2_1_a07_20261202/replay/audit.json)

在线分支运行冻结 2.1 估计器的实时事件入口，按原有源身份、25 ms IMU 龄限、2.5 ms 到达节流及状态有效性处理。每次返回的公开包在进入下一输入事件前完整捕获，共 129,676 包。在隔离离线回放中直接调用估计器，记录是这次回放的实际输出边界，未经过 DDS，历史 ROS 调度及未记录的 watchdog 相位无法重建。没有使用目标反馈到达后的内部评分行作为在线预测。固定键无匹配包时保留无效原因。

离线参考共享相同可用锚点、几何、标定和已接受 IMU，调用历史 CCSV 传播和闭链验证器。各分支只用到指定状态时刻已可用的前缀。旧加计单权重使用原 2 s、至少 4 批和 1.05 收缩规则。在历史整批反馈到达前，离线参考缓存当时已冻结的候选预测，反馈到达后才加入历史；同一时刻的新锚点先冻结，再加入当批标签。旧离线 CCSV 的 CV 门使用锚点已有的名义预测跨度，避开原批量代码对未来逐轴 RX 支持集的依赖。它应被称为**同状态时刻的因果离线参考**，与原归档整段基准结果的数值口径不同。双陀螺取 CV 平移和完整双陀螺旋转；完整双惯性加入加计平移；固定 0.25、0.50、0.75 和旧单权重按原实现混合关节预测。在线和离线 CCSV 按各自公开权重合成 SE(3) 后做 IK。所有分支使用相同机械锚点。

冻结评分器完整核查 `(run, anchor_ns, target_rx_ns, ready_ns, axis)`、相同 `state_ns`、`used ≤ state ≤ frozen ≤ target_rx` 和 `frozen < ready`，以及在线标量与真实捕获序号及对应轴的一致性。离线导出器对用于历史更新的原始 q 和逐轴 RX 与固定标签逐条复核。129,676 个回放输出中，127,952 个有效包由独立的旋转组合、平移式和 IK 按三个公开权重复算。最大差为平移 5.55×10⁻¹⁷ m、旋转 1.68×10⁻¹⁶ rad、六轴 5.55×10⁻¹⁷ m。权重与输出数值一致，权重的统计置信含义及真实空间位姿精度不由该检验证明。  
[数学推导](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/paper1/ccsv_dif_se3_theory_audit_20261201/MATHEMATICAL_DERIVATION_CN.md) · [理论审查](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/paper1/ccsv_dif_se3_theory_audit_20261201/INDEPENDENT_AUDIT_CN.md) · [Online-1 独立审查](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_ccsv_online_1_independent_audit_20261202.md) · [冻结核心及 A06 记录](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_ccsv_online_2_1_a06_report_20261202.md)

## 会话配对结果

| 会话 | 共同轴 / 计划 | 覆盖率 | 在线 CCSV RMSE (µm) | 因果离线 CCSV RMSE (µm) |
|---|---:|---:|---:|---:|
| shadow | 684 / 702 | 97.44% | 22.491 | 22.421 |
| quiet | 1,992 / 1,992 | 100.00% | 5.727 | 5.730 |
| y_active | 1,998 / 1,998 | 100.00% | 17.494 | 17.429 |
| m1 | 18,552 / 18,982 | 97.73% | 32.974 | 32.882 |
| stage_d2 | 3,298 / 3,300 | 99.94% | 27.414 | 27.377 |
| stage_e1_2 | 3,282 / 3,282 | 100.00% | 26.856 | 26.831 |
| stage_g1 | 3,232 / 3,300 | 97.94% | 27.072 | 27.046 |
| stage_g21 | 3,204 / 3,294 | 97.27% | 15.810 | 15.837 |
| stage_g22_active | 3,192 / 3,294 | 96.90% | 24.383 | 24.413 |
| stage_g22_real | 3,116 / 3,300 | 94.42% | 19.034 | 19.356 |

主统计先在每会话的共同有效集合计算 RMSE，再对会话等权汇总。配对差区间为 20,000 次会话配对重采样的描述性 95% 区间，十组不是随机物理试验重复。Bias 定义为预测减编码器位置，P95 取绝对误差。分轴和总体合并统计为补充，保留每个分层的分母。  
[九方案十会话及分轴 CSV](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/ccsv_online_2_1_a07_20261202/score/ten_session_metrics.csv) · [会话配对及描述性区间](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/ccsv_online_2_1_a07_20261202/score/paired_session_comparisons.csv)

| 方法 | 等权会话 RMSE (µm) | 在线 CCSV 相对改善 | 在线 CCSV 胜/负 |
|---|---:|---:|---:|
| 编码器 CV | 24.112 | +9.07% | 10 / 0 |
| 固定双陀螺 | 22.049 | +0.56% | 7 / 3 |
| 完整双惯性 | 21.877 | −0.22% | 4 / 6 |
| 固定加计 0.25 | 21.950 | +0.11% | 7 / 3 |
| 固定加计 0.50 | 21.889 | −0.17% | 3 / 7 |
| 固定加计 0.75 | 21.865 | −0.28% | 4 / 6 |
| 旧加计单权重 | 21.854 | −0.33% | 4 / 6 |
| 因果离线 CCSV | 21.932 | +0.03% | 4 / 6 |
| 在线 CCSV | 21.925 |  |  |

在线 CCSV 相对 CV 的会话配对差为 −2.187 µm，描述性 95% 区间为 [−2.945, −1.625] µm。相对双陀螺为 −0.124 µm，[−0.288, +0.041] µm。相对完整双惯性及旧加计单权重的均值由后两者略优，区间均跨零。当前共同样本支持“优于编码器 CV”，不支持“自适应普遍优于固定权重”。合并样本在线 CCSV RMSE、MAE、Bias、P95 为 27.524、16.620、−0.215、61.183 µm。六轴合并 RMSE 依次为 27.433、26.227、29.782、25.741、24.885、30.609 µm。

### 加计贡献、静止和较长反馈

- 以记录的控制参考为分层代理，评估时刻前 200 ms 六轴参考跨度均不超过一编码器步归为静止参考，其余为动态参考。静止参考 10,941 个轴、十会话。完整双惯性相对固定双陀螺等权 RMSE 高 **0.72%**，9/10 会话退化。在线 CCSV 相对双陀螺低 **5.78%**，10/10 改善。动态参考 31,609 个轴、九会话，完整双惯性改善 **0.72%**、在线 CCSV 改善 **0.05%**。参考状态不等同于外部传感器确认的平台静止/运动。
- 整批可用间隔 25–35 ms 有 714 个共同轴、四会话。完整双惯性相对双陀螺平均改善 **1.75%**，仅 2/4 会话改善。在线 CCSV 改善 **2.86%**，4/4 会话改善。整批间隔 ≥35 ms 仅 M1 的一批六轴，不能当作长间隔重复观测。
- 实际预测提前量是锚点至逐轴 RX，而非整批可用间隔。冻结 h1 的轴 RX 提前量最大 **24.90 ms**，≥20 ms 的共同轴为 366 个、七会话。该子集完整双惯性改善 **2.32%**（5/7），在线 CCSV 改善 **7.93%**（7/7）。25 ms 以上的真实逐轴提前量为 **UNAVAILABLE**，无法据此确认双加计在 40–80 ms 失联等待中的收益。  
  [分层覆盖率](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/ccsv_online_2_1_a07_20261202/score/coverage_by_stratum.csv) · [完整分层指标](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/ccsv_online_2_1_a07_20261202/score/paired_metrics.csv) · [总体及分轴图](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/ccsv_online_2_1_a07_20261202/score/a07_overall_and_axes.png) · [反馈间隔及参考运动分层图](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/ccsv_online_2_1_a07_20261202/score/a07_gap_and_motion.png)

## 复现与文件

冻结评分器自检 9/9，逐组验收为 FAIL，缺口保留原样。A07 新增 `replay_a07.py` 和 `score_a07.py`。原始包、逐键输出、有效性、数据出处和复算记录保存于 `/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/ccsv_online_2_1_a07_20261202/replay`。软件重放无 ROS、串口或硬件驱动导入，`hardware_write_count=0`。ROS 2 实际收运行为从 A06.1 的独立订阅试验判断。

```bash
stage=agent_docs/stages/dual_imu_6pus_state_estimation
out=$(mktemp -d /tmp/ccsv-a07.XXXXXX)
python3 "$stage/ccsv_online_v2_1_a07/replay_a07.py" --out "$out/replay" --workers 5
python3 "$stage/ccsv_online_v2_1_a07/score_a07.py" --replay "$out/replay" --out "$out/score"
```
