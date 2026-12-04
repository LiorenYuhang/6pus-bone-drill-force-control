# CCSV-Online-2 专项验收

本套件以 Online-1 独立审查的反例为起点，在原入口上运行 Online-1 和当前 Online-2 候选。A01–A05 检查估计器和验证器，A06 在 NUC 上运行完整 ROS2 节点和独立订阅者，A07 以相同锚点和样本评分。参数、随机种子、通过阈值全部固定。测试目录和结果目录独立于算法及历史日志。[Online-1 独立审查](dual_imu_6pus_ccsv_online_1_independent_audit_20261202.md) · [验收参数](../agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online_v2_acceptance/fixtures/contract.json)

## 测试清单与通过条件

| 编号 | 用例与输入 | 通过条件 | 当前 Online-2 |
|---|---|---|---|
| A01 时序和因果性 | 10 项。正常六轴、原样重复、相同 UART 序号和 RX 换新到达时间、旧源帧重盖时间、超龄批次、同源 IMU 重复或乱序、远未来 IMU、跨流迟到，以及异步轴窗和部分轴 RMS。 | 拒收事件不改变现有锚点、可信度及计数。正常鲜帧仍可推进。最终状态不回拨。锚点到第一轴 RX 固定为 20 ms，其他轴的 RX 用 20、40、130 ms 重放，第一轴预测最大差 ≤ 10⁻¹⁰ m。残差 RMS 的分母使用实际有效轴数。 | **4/10** |
| A02 输入和回退 | 8 项。IMU NaN/Inf、编码器 NaN 和单轴故障、轴时间戳 Inf/NaN、仅一路启动、基座失联、两路失联、编码器超时、有效输入恢复及持续 IK 异常。 | 异常输入不得刷新相应有效期，输出可按严格 JSON 解码。IMU 最大龄 25 ms，两路失联在最后有效输入后 50 ms 内有降级输出，失联后惯性权重归零。编码器锚点最大龄 150 ms，过期进入保持且三权重归零。新鲜双 IMU 输入和有效编码器恢复后 50 ms 内输出可用状态。IK 失败需显式失效或发布一致的冻结位姿及滑块值，权重归零。 | **6/8** |
| A03 量化误准入 | 3 项。25 µm 步长、12 批 × 6 轴。各轴静止且相同格点、各轴静止但具有不同固定格点、真实跨格三组。 | 两个静止反例均满足 `w_trans ≤ 10⁻¹²`。每批实际跨格的正对照满足 `w_trans ≥ 0.1`。空间上六根滑块的固定行程偏置不能充当任一滑块随时间跨格的证据。 | **2/3** |
| A04 预热和权重 | 2 项。少于四个独立批次时使陀螺先验产生相对旋转。随后在健康状态注入三通道权重并独立重算合成位姿和 IK。 | 预热输出没有已验证标签。保持模式若使用陀螺先验，应单独输出 `rot_state=provisional`，或使用明确的先验传播模式。公开权重在 [0,1]，能复现实际发布的位姿与滑块预测。坐标误差容差 10⁻¹⁰ m，旋转矩阵元素误差容差 10⁻⁸。 | **1/2** |
| A05 联合 MAP | 2 项。面上最优解和 24 个固定种子的正定算例。另测共线、非正定、条件数超过 10⁶ 及非有限 Hessian。 | `[0,1]²` 中联合解与独立约束优化坐标差 ≤ 10⁻⁶，归一化目标差 ≤ 10⁻⁹。固定反例最优解为 `[1, 0.6]`。不可辨识或病态时求解器拒绝，共线平移权重 ≤ 10⁻¹²。 | **2/2** |
| A06 ROS2 端到端 200 Hz | 隔离 Mock 双 IMU 各 200 Hz，六轴 50 Hz，原样运行 ROS 节点，独立进程订阅输出。Z 向平移叠加 yaw，六滑块由现有 IK 生成并量化。 | 预热至少 5 s，完整计数至少 30 s。双 IMU 输入各 199–201 Hz、六轴 49–51 Hz，输出 198–202 Hz。每完整 1 s 至少 195 包，间隔 p99 ≤ 10 ms、最大 ≤ 20 ms。序号缺口 ≤ 1%，序号和状态时间严格递增，正常输入下无失效包。状态时间戳至订阅者的 p99 ≤ 10 ms，且无负值。 | **FAIL** |
| A07 公平配对 | 十组既有实机日志，使用同一稳定窗口、h1、stride 3、逐轴 RX、同一状态时刻和同一原始编码器标签。另有一组独立正对照和八个反例检测评分器。 | 两边显式覆盖计划键，每组日志共同有效的轴样本 ≥ 99%。在线预测能匹配发布时捕获的状态和六轴预测，双方冻结时刻均位于目标轴 RX 前或当时，且严格早于批次可用时刻。仅在共同有效集合计算各自 RMSE，报告覆盖率。 | **评分器通过。历史算法对照待导出** |

阈值用于本次验收，按 200 Hz 标称值采用 ±1% 输出容差。ROS 测试按独立订阅者的收到数除以完整窗口时长计算频率，同时检查尾部间隙。状态年龄表示状态时间戳到订阅者之间的差值，目标消息的硬件采样延迟没有纳入该量。单帧计算时间另报，控制链并行负载未纳入这轮测试。

## 运行命令

以下命令从工程根目录执行。每个输出路径需为空的新路径。核心用例和配对评分只使用 Python、项目现有依赖及本地文件。

```bash
test_dir=agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online_v2_acceptance
out_dir=$(mktemp -d /tmp/ccsv-online-2-acceptance.XXXXXX)

OPENBLAS_NUM_THREADS=1 python3 "$test_dir/core_acceptance.py" --version 1 --out "$out_dir/core_v1.json"
OPENBLAS_NUM_THREADS=1 python3 "$test_dir/core_acceptance.py" --version 2 --out "$out_dir/core_v2.json"
python3 "$test_dir/paired_acceptance.py" --self-test --out "$out_dir/paired_checker.json"
OPENBLAS_NUM_THREADS=1 python3 "$test_dir/paired_acceptance.py" --build-manifest --out "$out_dir/a07_plan"

source /opt/ros/jazzy/setup.bash
source bone_ws/install/setup.bash
python3 "$test_dir/ros2_e2e.py" --version 2 --out "$out_dir/a06_ros2"
```

`core_acceptance.py --only <用例名>` 可定向复查，`--help` 显示完整名称。正常全部通过时退出码为 0，断言失败为 1。ROS 测试会生成本地私有 ROS 域、独立话题、输入与订阅者时间记录及 `report.json`。缩短运行会标为 `SMOKE_ONLY`，输入出不了规定速率会标为 `INVALID_SOURCE`，进程或接收准备失败会报告 `HARNESS_ERROR`。这些情况退出码为 2。

## A07 导出接口

计划由历史原始日志的只读加载器生成，独立于两套算法。清理非递增时刻后，按批次原序号步长 3 选取稳定窗口内的有效锚点，取随后第一个批次的有效轴，保留锚点后 120 ms 内的目标。评分时刻 `state_ns` 预先选为不晚于目标轴 RX 且严格早于批次可用时刻的最近有效 Base IMU 时刻。每组日志复用同一几何、标定、可用性口径及历史时序。对照严格复用该时刻，禁止插值到未来输出。公开权重仍可使用此前已可用的编码器历史，目标轴编码器值只由评分器读取。本次计划对十组共生成 **43,444** 条轴标签。`--grade` 默认要求十组完整，`--runs` 可定向评分。

| JSONL | 每行内容 |
|---|---|
| `labels.jsonl` | 主键 `(run,anchor_ns,target_rx_ns,ready_ns,axis)`，预定 `state_ns` 及独立标签 `q_meas_m`。轴号 0–5，位移 m，时间为原始回放的整型单调 ns。 |
| `capture.jsonl` | 在公开状态输出边界捕获 `run,sequence,stamp_ns,anchor_ns,captured_ns,max_source_available_ns,valid,q_pred_m`。其中 `q_pred_m` 为六轴数组，`max_source_available_ns` 为所用输入中最晚可用时刻。回放在每次产出时记录原始事件时钟，仅供这个因果回放对照。全 ROS2 的独立到达速度见 A06。 |
| `online.jsonl` | 每个计划主键一条，`valid` 为布尔值。有效行含 `state_ns,frozen_ns,max_source_available_ns,q_pred_m,capture_seq`。标量预测与对应已捕获输出的轴元素一致到 10⁻¹² m。无可用输出时写 `valid:false` 和 `reason`。 |
| `offline.jsonl` | 同样主键、时刻、有效性和标量预测，省略 `capture_seq`。只按相同输入事件前缀运行离线方法，在目标到达前冻结状态和预测。 |

导出程序应在进入下一输入事件之前把实际输出及其来源写入捕获流，使用相同调度产生离线预测。用源事件时钟填写冻结时刻，不用标签时钟倒填。评分器检查已提供的来源字段和发布一致性，算法侧负责如实提供来源。当前 V2 回放脚本保存聚合结果及收到目标批次后重建的评分行，缺少这些发布前记录。Antigravity 应增加独立导出入口，使用同一实测事件序列和相同初始条件。相同样本的滑块误差表征短时闭链预测，不能由此推断外部位姿精度。[现有 V2 回放](../agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online_v2/replay_10_real_logs_v2.py) · [配对格式样例](../agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online_v2_acceptance/fixtures/pairing.json)

```bash
python3 "$test_dir/paired_acceptance.py" --grade \
  --labels "$out_dir/a07_plan/labels.jsonl" \
  --online "$out_dir/online.jsonl" --offline "$out_dir/offline.jsonl" \
  --capture "$out_dir/capture.jsonl" --out "$out_dir/a07_report.json"
```

## 当前结果与实现顺序

Online-1 **4/25**，当前 Online-2 **15/25**。Online-2 通过固定轴窗 CV 因果性、主要失联回退和联合盒约束求解。联合解与独立参考的最大坐标差为 `3.92×10⁻¹³`。当前仍有以下十项核心失败。[Online-1 结果](../results/dual_imu_6pus_state_estimation/ccsv_online_2_acceptance_20261202/core_v1_final.json) · [Online-2 结果](../results/dual_imu_6pus_state_estimation/ccsv_online_2_acceptance_20261202/core_v2_final.json)

NUC 上 A06 完整复测的双 IMU 输入均为 **200.00 Hz**，编码器为 **50.00 Hz**。独立订阅者收到 **197.00 Hz**，最稀疏的完整一秒收到 **189 包**，最大收包间隙 **47.59 ms**，有 **4 个正常输入下的失效包**。订阅者序号无缺口，收包间隔 p99 为 **8.03 ms**。节点记录的状态合成耗时 p99 约 **0.61 ms**，50 Hz 验证回调耗时 p99 约 **9.01 ms**。[A06 复测报告](../results/dual_imu_6pus_state_estimation/ccsv_online_2_acceptance_20261202/ros2_v2_multisource/report.json) · [节点耗时](../results/dual_imu_6pus_state_estimation/ccsv_online_2_acceptance_20261202/ros2_v2_multisource/node/ccsv_online_health.json)

1. **先修输入时序与异常回退。** A01 的 `retimed_dup`、`ooo_batch`、`expired_batch`、`imu_future`、`cross_order` 需约束来源身份、来源年龄和全局事件顺序。A02 的 `malformed_stamp` 需在整数转换前拒绝非有限值，`ik_fallback` 需在公开包中明确失效或返回一致的冻结状态。
2. **再校正可信度及观测指标。** A01 的 `partial_rms` 按有效轴数归一化。A03 的 `fixed_mixed_axes` 应逐轴按时间核实跨格，当前静态输入得到 `w_trans=1`。A04 的 `warmup` 应把实测约 0.0005 rad 的先验传播如实标出来。
3. **在独立 ROS2 测试中修复 A06。** 对照订阅者长间隙、失效包、节点发布节奏与验证回调时长，定位缺帧所在。序号连续只能说明订阅者未发现序号缺口。
4. **接入 A07 导出。** 合成评分器已通过九个自检用例。当前真实日志对照状态为 `NOT_RUN`，需用十组冻结逐行输出运行评分器。[配对自检](../results/dual_imu_6pus_state_estimation/ccsv_online_2_acceptance_20261202/paired_checker.json) · [十组计划和各组轴计数](../results/dual_imu_6pus_state_estimation/ccsv_online_2_acceptance_20261202/a07_historical_plan/manifest.json)

验收包已就绪，当前候选尚未通过专项验收。测试未接入硬件，未修改 Online-1、Online-2、原始算法、控制器或既有实验数据。
