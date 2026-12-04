# CCSV-Online-2.1 A07 · 历史日志因果配对执行方案

**2026-12-02 · 方案就绪，历史算法对照尚未执行**

A07 比较 Online-2.1 与离线 CCSV 在同一锚点、同一状态时刻、同一编码器目标与共同有效样本上的短时轴预测误差。使用既有十组历史日志，只读重放和独立导出。冻结评分器已有一项正对照和八项反例通过的记录，计划不修改评分器。

## 固定输入和算法版本

1. 使用现有 `a07_historical_plan/manifest.json` 与 `labels.jsonl`。沿原稳定窗、后续一批 `h1`、stride 3、锚点后 120 ms 和逐轴 RX 规则，共有 43,444 个轴标签。每个键为 `(run, anchor_ns, target_rx_ns, ready_ns, axis)`，已有 `state_ns` 是目标 RX 前或当时、且严格早于整批可用时刻的最近有效 Base IMU 时刻。
2. 在线主比较用冻结的 CCSV-Online-2.1。离线参考用已有 `state_feedback_research/ccsv_benchmark.py` 和 `encoder_gap_replay.py` 中的 CCSV、稳定窗口和几何/标定配置，约束为相同事件前缀的因果重放。执行时记录两边入口、版本和实用配置。实时性候选可作为另行标明的对照组。
3. 同一只读调度器提供两个算法输入。每个事件只在历史原始可用时刻投递，保持批次完整语义及稳定的同时间戳顺序。逐轴 RX 仅确定评分截点，轴目标值留给评分器。按历史日志字段填写输入来源可用时间。缺少可用时刻或真实数据来源无法判定时，显式记录原因和覆盖损失。

[冻结验收说明](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_ccsv_online_2_acceptance_20261202.md) · [十组数据清单](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/ccsv_online_2_acceptance_20261202/a07_historical_plan/manifest.json) · [原离线 CCSV](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/agent_docs/stages/dual_imu_6pus_state_estimation/state_feedback_research/ccsv_benchmark.py) · [冻结评分器](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online_v2_acceptance/paired_acceptance.py)

## 冻结和导出

| 文件 | 生成边界与核心字段 |
|---|---|
| `capture.jsonl` | 每次产出真实公开在线状态时立刻记录，早于处理下一输入事件。每行含 `run, sequence, stamp_ns, anchor_ns, captured_ns, max_source_available_ns, valid, q_pred_m`，其中 `q_pred_m` 是六轴数组。用真实重放事件时钟记录捕获时间。 |
| `online.jsonl` | 每个标签键恰好一行。有效行包括 `state_ns, frozen_ns, max_source_available_ns, q_pred_m, capture_seq`。标量预测取实际捕获状态的对应轴，遵守冻结评分器 10⁻¹² m 一致性容差。 |
| `offline.jsonl` | 相同键、相同评估时刻和字段，省略 `capture_seq`。离线方法只接收该时刻前已可用的输入前缀，使用实际冻结预测。 |
| 无效行 | 两个算法都为每个计划键提供显式行。不存在合格状态时写 `valid:false` 和具体 `reason`，例如没有同锚点状态、该时刻回退失效、来源时刻不可追溯。 |

有效行要求实际最大来源时刻不晚于冻结时刻，`state_ns ≤ frozen_ns ≤ target_rx_ns`，且 `frozen_ns < ready_ns`。公开捕获匹配按实际 `capture_seq` 连接。以现有验收定义核对在线和离线的状态锚点及状态时刻。运行整个日志后再从完整序列插值、平滑、补写预测或倒填时间，都会让预测使用未来信息。若现有离线入口只提供全段结果，在独立导出器中按有序前缀调用现有计算，保留原离线算法文件。

## 执行和判读

1. 先检查一组历史记录的发布捕获、输入来源字段和失效原因，抽查整批可用时刻附近和异步轴的键。若有覆盖缺口，归因到输入字段、锚点、晚到、回退或缺少匹配输出。
2. 用全部十组生成两边和捕获三份 JSONL，再用原 `--grade` 一次评分。报告每组计划数、在线有效数、离线有效数、共同有效数和共同覆盖率，要求每组至少 99% 的计划轴样本在共同有效集合。两边 RMSE 只在同一个共同有效集合计算，单位 µm。若出现评分拒绝或覆盖不足，保留原导出和失败原因。
3. A07 轴预测 RMSE 表征编码器域短时预测。它和 A06 的接收实时性、真机外部位姿精度分别由各自证据判断。

```bash
stage=agent_docs/stages/dual_imu_6pus_state_estimation
plan=results/dual_imu_6pus_state_estimation/ccsv_online_2_acceptance_20261202/a07_historical_plan
# out 指向本次独立导出的新目录，内含 online/offline/capture JSONL。
python3 "$stage/ccsv_online_v2_acceptance/paired_acceptance.py" --grade \
  --labels "$plan/labels.jsonl" --online "$out/online.jsonl" \
  --offline "$out/offline.jsonl" --capture "$out/capture.jsonl" \
  --out "$out/a07_report.json"
```

本轮交付止于该方案。A07 导出与评分仍待执行，历史日志和评分代码保留原样。
