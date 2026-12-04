# A/B/E Shadow 接入原 Force 50 Hz 六轴反馈

2026-12-04，北京时间，NUC13ANKi5。Shadow 默认入口已切换至原 Force Feedback Bridge，独立 overlay 已编译安装。本轮进行了 NUC13 的 ROS 2 DDS 时序验证和历史真机回归。实测时域 77 没有运行中的 Force bridge，未取得新的在线真机 Force 样本。硬件写入为 **0**。

## 调用关系

```text
原 Force UART Child → 现有反馈 IPC → 现有 MotionFeedbackBridge
                                          │
                       原 /pus6/joint_feedback/timed (TimedJointFeedback)
                                          │
                             A/B/E Shadow 同一个回调
                                          ↓
                             原算法 A、B、E 同时查询
```

`MotionFeedbackBridge` 复用既有 `Pus6FeedbackBridgeNode` 的发布逻辑。进入正常 Force 周期时，Bridge 用同一个 UART 子进程完成的反馈填充原码、逐轴接收戳、故障码和 `uart_cycle_sequence`。Shadow 从既有的 ROS 话题被动接收，不读取 UART、不接管 Bridge 的 IPC，也不改变 PID 实际消费时刻。三个估计器共用收到的编码器对象、时戳和查询，保留各自原有滤波及估计延迟。

默认只接受来自唯一已发现 Force Bridge 的现有话题。Shadow 固定已发现的发布器会话，避免将不同进程的序号接续。Jazzy Python 回调没有逐消息发布器 GID，本轮用 ROS 图中的唯一发布者和端点 GID 判别，并以同主机单一发布器为运行约定。显式模式用于复算旧 E0 独立诊断，原 10 Hz 启动链路不作为主数据源。

Shadow 保留各轴原码、位置字段、各自 CLOCK_MONOTONIC 回传完成时刻、扫描/批次原字段和故障码。某些响应可共享同一个接收完成戳，按原值透传。接口没有逐轴位置有效位；保留 `force_valid` 作为独立力通道标志，位置仍由原有新鲜度、逐轴时间前进和故障条件判定。现有 Bridge 的运输故障话题触发 A/B/E 同时失效并写入记录。没有修改 Force 的 PID、LADRC、参数、IK、UART Child 或 Bridge 实现。

[读取和来源选择](../../bone_ws/src/pus6_abe_shadow/pus6_abe_shadow/feedback_input.py) · [ROS 接入](../../bone_ws/src/pus6_abe_shadow/pus6_abe_shadow/node.py) · [启动命令](README.md)

## 构建、部署和回归

在 NUC13 使用现有 Jazzy 及 ROS 消息依赖，单包 `colcon` 构建成功，安装于独立 `bone_ws/install_abe_shadow`。3 项新增单元测试通过，覆盖唯一 Bridge 和 writer 换代判断、周期缺口与重复统计及 ROS 消息字段保持。默认域 77 上只启动 Shadow 做 4 秒订阅检查，200 查询全部等待数据，实际新的真机 Force 频率、DDS 丢包与在线共同有效率均无本轮样本。

对五份已记录的真机 Force 会话，用其原有可用时刻、同一校准与查询，将编码器反馈通过 `TimedJointFeedback` 接入，与冻结状态逐帧比较。**20,351 个查询全部共同有效**，A/B/E 的原码、锚点、相对/世界姿态、位置、速度及协方差最大输出差均为 0。该回归验证接入表示不改变算法结果。它沿用已经记录的历史消费时刻，不能代表本轮实际 DDS 到达延迟。

[构建记录](../../results/dual_imu_6pus_state_estimation/abe_force_feedback_20261204/build.log) · [单元测试](../../results/dual_imu_6pus_state_estimation/abe_force_feedback_20261204/unit_tests.log) · [历史回归 JSON](../../results/dual_imu_6pus_state_estimation/abe_force_feedback_20261204/history.json) · [域 77 探测](../../results/dual_imu_6pus_state_estimation/abe_force_feedback_20261204/existing_hardware_probe/health.json)

## 反馈频率、年龄和丢包

5 份历史真机 Force 的 UART Child 记录完整频率在 **49.9991–50.0006 Hz**，完成批次序号无缺口，扫描跨度 P95 **2.756–2.782 ms**。各自最后 300 条原 Bridge 实际 IPC 接收记录为 **49.9940–50.0034 Hz**，无批次缺口。桥接接收时最老轴年龄 P95 **6.09–6.47 ms**。这些是本轮从既存原始数据复算的真实历史时序，Bridge IPC 接收发生在 DDS 发送之前。

NUC13 使用保存的 B retry 六轴批次和双 IMU 实录通过未修改的 Bridge 代码复放。复放保留原有相对时距，整体平移到当前主机时间，DDS 端标记 Mock。旁路记录核对每个共同有效查询的三分支锚点和逐轴戳，并验证非 Force 发布者拒绝和故障通知。硬件未连接到此测试的任何进程。

| NUC13 DDS 实测口径 | 首次复放，与离线回归并行 | 独立重测 |
| --- | ---: | ---: |
| 原 Bridge 调用发布批次 | 600 | 600 |
| Shadow 接收批次 | 599 | 600 |
| Shadow 回调频率 | 49.9128 Hz | 49.9945 Hz |
| 批次序号缺口 | 1 | 0 |
| 收到时最老轴年龄 P95 | 9.88 ms | 8.27 ms |
| 六轴扫描跨度 P95 | 2.77 ms | 2.77 ms |
| 同输入共同有效率 | 555/598，92.8% | 588/599，98.2% |

重测中，原 Bridge 发布调用到 Shadow 回调的 P95 **3.13 ms**。共同有效查询的估计后验年龄 P95 **2.33 ms**，最老轴年龄 P95 **18.71 ms**，三分支相同。校验了全部 600 个收到的批次原码、逐轴戳、力有效标志与故障码逐项等于送入 Bridge 的值。

[独立重测 JSON](../../results/dual_imu_6pus_state_estimation/abe_force_feedback_20261204/dds_repeat/dds_timing.json) · [首轮 DDS 数据](../../results/dual_imu_6pus_state_estimation/abe_force_feedback_20261204/dds_timing.json) · [历史与 DDS 时序 CSV](../../results/dual_imu_6pus_state_estimation/abe_force_feedback_20261204/dds_repeat/timing_comparison.csv)

## 问题清单

1. **新在线真机样本待验证。** 当前域 77 无 Force Bridge 发布者。原 Force 启动涉及 Mode 3 交接，本轮未启动它。以后将 Shadow 附加到已有、经独立授权运行的 Force 会话，即可直接复核在线批次到达、失效原因和有效率。
2. **DDS 与 IMU 到达抖动仍可降低覆盖率。** 首轮丢一批并记录若干 IMU 时间窗失效，独立重测无编码器缺口，仍有启动或 IMU 时间失效。两次结果为 NUC13 软件复放，实际在线覆盖率未知。原有年龄阈值保持。
3. **相同反馈不代表相同消费时刻。** Force PID 通过原链路使用反馈，Shadow 通过 DDS 接收同一批原码并在自己的共同查询时刻使用。比较时应同时报告批次序号与逐轴年龄。
4. **发布者身份是单发布者图约定。** Jazzy 没有逐包可读的 GID。本路径要求独占该反馈话题的 Force Bridge 会话，发现不同发布者或收到终止故障时记录相应失效。Force 重启后，为新会话新开 Shadow 记录。

## 变更文件

- [feedback_input.py](../../bone_ws/src/pus6_abe_shadow/pus6_abe_shadow/feedback_input.py) 负责原反馈字段、DDS 来源和批次计数。
- [node.py](../../bone_ws/src/pus6_abe_shadow/pus6_abe_shadow/node.py) 与 [core.py](../../bone_ws/src/pus6_abe_shadow/pus6_abe_shadow/core.py) 接入来源选择和运输故障记录。A/B/E 算法部分保持原实现。
- [run_abe_force_shadow.sh](../../bone_ws/scripts/run_abe_force_shadow.sh) 附加到已有 Force Bridge；[run_abe_static_readonly.sh](../../bone_ws/scripts/run_abe_static_readonly.sh) 显式保留旧静态诊断入口。
- [单元测试](../../bone_ws/src/pus6_abe_shadow/test/test_feedback_input.py) 与 [回归、DDS 测试和统计](../../agent_docs/stages/dual_imu_6pus_state_estimation/abe_force_feedback_20261204/) 在独立目录。
