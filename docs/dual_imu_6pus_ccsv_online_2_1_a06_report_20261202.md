# CCSV-Online-2.1 A06 · NUC ROS 2 端到端验证

**2026-12-02 · A06 FAIL · 暂不进入 CCSV-Real-Shadow**

实时性候选版在常规负载下连续 60 s 收到 12,000 个状态，平均 200.00 Hz。独立订阅者两次观察到超过 20 ms 的最大间隙，分别为 21.28 ms 和 22.20 ms。四路 CPU 负载下平均频率仍分别达到 199.18 Hz 和 198.95 Hz，但最大间隙为 53.53 ms 和 43.54 ms，同时出现正常输入下的失效包。故障回退和恢复、因果顺序、输出一致性及已有核心回归通过。

## 实验配置

- 主机 `lyapunov-NUC13ANKi5`，Intel Core i5-1340P（12 核、16 逻辑 CPU），Ubuntu 24.04.5 LTS，Linux 7.0.0-44-generic，ROS 2 Jazzy、rclpy 7.1.13、Fast DDS `rmw_fastrtps_cpp` 8.4.5。
- 模拟源、估计器、独立订阅者各自运行在独立进程，通过本机专用 DDS 域和隔离话题通信。估计节点沿用单线程 Executor、10 ms 看门狗和原消息接口。输入为两路 `sensor_msgs/Imu` 和一路 `TimedJointFeedback`，采用 sensor-data QoS。输出为原有 `std_msgs/String` JSON 状态，Best Effort、深度 1。
- Base 和 Platform IMU 分别以 200 Hz 发送，六轴编码器批次以 50 Hz 发送。Platform IMU 相对 Base 错相 1 ms，编码器批次错相 2.5 ms，批内各轴 RX 模拟 1.5 ms 和 0.3 ms 两档可用延迟。合成运动为 Z 向 1.5 mm、1 Hz 叠加 yaw 0.04 rad、0.5 Hz。轴值经现有 IK 和编码器量化生成，编码器标识 `SOURCE_MOCK`。
- 预热 5 s。原版各测量 30 s，候选四组连续测量 60 s，两组故障各 30 s，合计 360 s 计数。CPU 压力由四个独立 worker 施加，每约 20 ms 忙 15 ms，每 worker 实测约占一个逻辑 CPU 的 72–73%。绑核试验将估计器、订阅者、源依次放在不同物理性能核的逻辑 CPU 2、4、6，负载运行在其余核。亲和性仅由本次子进程使用。
- 全程模拟数据和 ROS 2 软件链路。八组 `hardware_write_count=0`，未连接真机、未打开物理串口、未发送电机命令或接入主动控制。
- 七组既有 SIL 覆盖 6-DoF、静止起振、抖动与延时掉样、陀螺偏置、加速度计偏置、单 IMU 断流和双 IMU 断流。历史发布侧记录为 163.2–179.1 Hz，50 Hz 验证中位耗时约 3.78–5.05 ms。本轮据此重点观测异步、丢失回退和编码器回调。另一次 Online-2 独立订阅验收记录 197.00 Hz、最大间隙 47.59 ms、4 个失效包，本次原版 2.1 使用相同冻结判据重新计数。  
  [七组 SIL 报告](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_ccsv_online_2_report.md) · [冻结验收标准及独立 Online-2 记录](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_ccsv_online_2_acceptance_20261202.md)

## 独立订阅结果

接收时刻取自独立订阅者回调入口的单调时钟，在 JSON 解码之前记录。频率为固定计数窗内实收包数除以窗长。间隙由相邻接收时刻相减，同时检查计数窗边界。全秒包数按完整的一秒窗统计。序号、状态时间和有效标志均来自实收状态。沿用冻结标准中 198–202 Hz、最大间隙 ≤20 ms、间隙 p99 ≤10 ms、每完整秒 ≥195 包、正常输入零失效包、严格递增及时间戳到接收 p99 ≤10 ms 的要求。

| 组别 | 窗长 | 实收 Hz | 间隙 p99 / 最大 (ms) | 最少包/秒 | 状态时间戳至接收 p99 (ms) | 正常输入失效包 | A06 |
|---|---:|---:|---:|---:|---:|---:|---|
| 2.1 原版，常规 | 30 s | 182.13 | 11.08 / 24.43 | 174 | 2.39 | 2 | FAIL |
| 2.1 原版，四路负载 | 30 s | 166.97 | 15.58 / 59.82 | 149 | 3.20 | 32 | FAIL |
| 实时性候选，常规 | 60 s | 200.00 | 9.25 / 21.28 | 199 | 2.42 | 0 | FAIL |
| 实时性候选，四路负载 | 60 s | 199.18 | 11.96 / 53.53 | 149 | 3.06 | 40 | FAIL |
| 实时性候选，绑核常规 | 60 s | 200.00 | 8.33 / 22.20 | 199 | 2.54 | 0 | FAIL |
| 实时性候选，绑核四路负载 | 60 s | 198.95 | 9.22 / 43.54 | 164 | 2.91 | 51 | FAIL |

六组正常源的输入发送实测均为 200.00 / 200.00 / 50.00 Hz。八组实收状态时间戳严格递增，状态序号无重复、倒序或编号缺口，无负状态延时。输出序号连续只说明已编号输出的连续性。源到回调的记录表明负载下仍会漏掉输入帧。

异步一致性检查通过。八组有效输出均通过公开状态字段校验、六轴预测重算及锚点顺序检查。公开融合位姿的六轴 IK 重算，与公开预测最大差为 4.16×10⁻¹⁷ m。候选常规组相对模拟真值的平移误差 p99 为 113.36 µm，姿态误差 p99 为 1.75 mrad。绑核负载组在有效状态上的结果为 114.81 µm 和 1.75 mrad，51 个失效包单独计入 A06。这里的误差来源于本轮已知的模拟轨迹。

## 各进程与瓶颈

| 组别 | 源 / 估计 / 订阅 CPU (%) | 编码器回调 p50 / p99 / 最大 (ms) | Base / Platform 回调 p99 (ms) | 融合 / 总发布 / RMW 发布 p99 (ms) |
|---|---:|---:|---:|---:|
| 原版，常规 | 6.17 / 71.16 / 8.49 | 4.76 / 10.59 / 22.30 | 1.94 / 0.84 | 0.94 / 0.36 / 0.18 |
| 原版，四路负载 | 7.06 / 83.56 / 9.54 | 5.73 / 13.40 / 47.05 | 2.23 / 1.02 | 1.20 / 0.36 / 0.19 |
| 候选，常规 | 6.12 / 63.22 / 9.21 | 3.45 / 8.31 / 15.86 | 1.90 / 0.43 | 1.08 / 0.35 / 0.17 |
| 候选，四路负载 | 7.24 / 78.57 / 11.14 | 5.26 / 10.37 / 38.99 | 2.43 / 0.46 | 1.53 / 0.38 / 0.19 |
| 候选，绑核常规 | 4.58 / 58.06 / 6.67 | 3.31 / 5.93 / 14.88 | 1.80 / 0.46 | 1.16 / 0.39 / 0.16 |
| 候选，绑核四路负载 | 4.81 / 61.57 / 7.70 | 3.45 / 7.88 / 33.40 | 1.91 / 0.49 | 1.33 / 0.48 / 0.19 |

CPU 的 100% 表示占满一个逻辑 CPU。回调数据同时记录墙钟和线程 CPU 时间，另拆分几何、区间评分、可信度、融合、序列化和 RMW 发布。源记录计划、唤醒和发送时刻，订阅进程记录回调入口与解码耗时。原版与候选的计数窗长度不同，最大值只代表各自实测最差样本。

1. **原版发布节流造成持续速率损失。** 常规组收到全部 6,000 次 Base 回调，原来的到达间隔节流跳过 536 次，仅发布 5,464 包。节流按回调到达间隔判定，前一回调因排队延迟后，相邻两条有效 Base 帧容易集中执行。原版最长接收间隙 24.43 ms 与 22.30 ms 的编码器回调重叠，其中几何阶段 19.19 ms。原版负载最大间隙 59.82 ms 内仍各发送 12 条新 IMU，编码器回调最长 47.05 ms。
2. **候选优化了典型计算耗时。** 每条新接受的 Base 帧按照原状态生成路径请求发布，保留源去重、严格递增检查和失联回退。复用中点传播的 SO(3) 增量和叉乘矩阵，在标量轴拟合用与原算法等价的中心化加权解、保留原 Huber 迭代及病态数值回退。常规组编码器回调 p50 由 4.76 ms 降至 3.45 ms，p99 由 10.59 ms 降至 8.31 ms。区间评分 p50 约由 1.90 ms 降至 1.00 ms，几何 p50 约由 1.61 ms 降至 1.22 ms。融合 p99 此轮为 1.08 ms，原版为 0.94 ms，未观察到融合 p99 降低。节点 RMW 发布 p99 各组均约 0.16–0.19 ms。
3. **无负载失败发生在送达/调度尾部。** 候选常规组 21.28 ms 的最长间隙内，节点继续生成新状态，在前一个接收点后约 6.82、10.17、14.96、20.35 ms 执行了四次发布，订阅回调直到 21.28 ms 恢复。该组订阅解码 p99 约 0.16 ms，观察到最长约 20.83 ms 的解码墙钟区间。绑核常规最长间隙内也继续发布三次。记录把该类长尾定位到发布后的 DDS/订阅处理一侧，尚未区分 DDS 接收线程、Executor 唤醒和 OS 抢占各自的贡献。
4. **有负载时仍有编码器计算长尾。** 候选未绑核与绑核组的最长接收间隙中，编码器回调分别达 38.99 ms 和 33.40 ms，线程 CPU 时间分别可达 38.07 ms 和 32.21 ms。绑核负载回调墙钟减线程 CPU 的 p99 为 1.73 ms，发布至订阅入口 p99 为 1.74 ms。源仍按目标频率发送，估计器 Base/Platform 在未绑核负载实际处理 11,934/11,933 条，在绑核负载处理 11,919/11,918 条，低于每路发送的 12,000 条。源发送到 IMU 回调最大延迟在负载下达到约 26–31 ms，超过既有 25 ms IMU 新鲜度预算，因此回退输出失效是正确行为。绑核改善编码器回调 p99 和负载最长接收间隙，仍有超过 20 ms 的单线程计算长尾。
5. **源、订阅尾部可复查。** 候选常规三路源调度偏差 p99 分别为 0.24、0.28、0.22 ms，最大约 5.97、6.35、4.50 ms。绑核四路负载的源 p99 为 1.63、1.71、1.97 ms，订阅解码 p99 仍约 0.16 ms。可从 `source.jsonl`、`callbacks.jsonl`、`received.jsonl` 和 `process.jsonl` 对照长间隙前后的同一主机时刻。

优化均放在独立候选目录，融合公式、可信度权重算法、标定参数、失效阈值和 QoS 沿用原版。没有按定时器重复发布旧状态或调整验收统计口径。

## 故障恢复

每组依次注入 1 s Platform IMU 缺失、1 s 双 IMU 缺失、1 s 编码器缺失。退化以故障前最后发送时刻计，恢复以故障后第一条重新发送时刻至首次有效接收计，两种条件下均验证相应失效标志和权重回退。故障组单独考察退化和恢复，正常吞吐判据应用于上表的正常输入组。

| 故障 | 无注入负载退化 / 恢复 (ms) | 绑核四路负载退化 / 恢复 (ms) |
|---|---:|---:|
| Platform IMU | 27.08 / 1.78 | 27.05 / 3.02 |
| 双 IMU | 30.73 / 1.97 | 30.15 / 2.83 |
| 编码器 | 148.87 / 46.30 | 151.37 / 44.25 |

两组均通过故障专项，预设故障及恢复窗之外失效包均为 0。含故障窗平均实收均为 194.47 Hz，最大间隙 32.24 ms / 31.28 ms。这些间隙和失效包均保留在原始记录中。编码器仍按最旧轴龄判定 150 ms 超时，表中测量起点为整批最后发送时刻，且包含看门狗和 ROS 2 送达时间。

## 回归与交付文件

- 冻结核心 25/25。A01 10/10、A02 8/8、A03 3/3、A04 2/2、A05 2/2。2.1 既有组合反例 5/5 测试函数。现有测试与候选等价性测试在完整 ROS 2 环境合计 **50 passed，0 failed，0 skipped**。首次运行覆盖了 ROS Python 搜索路径而跳过一项，保留原日志，完整环境复跑后该项通过。
- A06 新增 `ccsv_online_v2_1_a06/ros2_a06.py`、`a06_metrics.py`、`plot_a06.py`。用于隔离启动、独立接收、计算统计和绘图。候选新增 `ccsv_online_v2_1_rt/ccsv_online_ros2_node_v2.py`、`online_estimator_v2.py`、`fast_line.py`、`test_equivalence.py`，同时复制原版 `bootstrap_v2.py`、`ccsv_verifier_v2.py`、`start_ccsv_online_v2_bypass.sh` 到候选目录。  
  [实验程序](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online_v2_1_a06/ros2_a06.py) · [候选节点](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online_v2_1_rt/ccsv_online_ros2_node_v2.py) · [候选等价性测试](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online_v2_1_rt/test_equivalence.py)
- 原始结果目录为 `/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/ccsv_online_2_1_a06_20261202.EtHg9P`。八个组各含独立订阅 `received.jsonl`、`received.csv`、源时间戳 `source.jsonl`、回调记录 `callbacks.jsonl`、进程采样 `process.jsonl`、计数窗 `window.json`、逐组 `report.json` 和节点运行日志。原版常规组首次分析在加载统计模块时失败，三个子进程正常退出，报告由同一批未修改的原始记录补算。
- 汇总为 `a06_summary.csv`、`a06_timing.csv`、`a06_delivery.png`、`a06_faults.png`。专项回归为 `regression.json`、`regression_ros_environment.log`。  
  [收包统计](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/ccsv_online_2_1_a06_20261202.EtHg9P/a06_summary.csv) · [耗时与 CPU](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/ccsv_online_2_1_a06_20261202.EtHg9P/a06_timing.csv) · [收包曲线](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/ccsv_online_2_1_a06_20261202.EtHg9P/a06_delivery.png) · [故障曲线](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/ccsv_online_2_1_a06_20261202.EtHg9P/a06_faults.png) · [完整环境回归](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/ccsv_online_2_1_a06_20261202.EtHg9P/regression_ros_environment.log)

复现候选绑核负载组时，在上述 NUC 的 ROS 2 工作环境下从仓库根目录执行，并将 `--out` 指向新目录。去掉 `--pin-runtime` 可复现默认调度，`--load 0` 为常规组，`--profile faults --seconds 30` 为故障组。原版组使用 `ccsv_online_v2_1` 作为候选参数，测量 30 s。

```bash
source /opt/ros/jazzy/setup.bash
source bone_ws/install/local_setup.bash
stage=agent_docs/stages/dual_imu_6pus_state_estimation
python3 "$stage/ccsv_online_v2_1_a06/ros2_a06.py" \
  --candidate "$stage/ccsv_online_v2_1_rt" \
  --out /tmp/ccsv-a06-repeat-pinned-load4 \
  --profile nominal --seconds 60 --warmup 5 --load 4 --pin-runtime
```


## Shadow 判定

**当前不具备进入 CCSV-Real-Shadow 的条件。** 本轮确认候选版能达到平均 200 Hz，且正常情况下状态内容有效，但常规实收最大间隙仍超 20 ms，负载下还会触发传感器超时。下一次性能迭代可针对两个已定位方向验证。先用同一计数方式分辨 DDS 接收、订阅 Executor 就绪到执行及 OS 调度的尾延迟，再压缩或隔离编码器回调的长尾，保留同一消费时刻的因果性。复验使用当前冻结判据和独立订阅实收。A07 的历史因果配对方案另列。
