# CCSV-Online-2.1 A06.1 ROS 2 实时性优化

**2026-12-02 · A06.1 FAIL · NUC13 隔离软件验证**

独立编码器进程显著缩短了估计器回调阻塞，但未绑核四路负载组及两次绑核 60 秒压力复测均超过 20 ms 最大接收间隙，当前不具备进入 CCSV-Real-Shadow 的条件。

## 配置与独立计数

在同一 NUC i5-1340P、Ubuntu 24.04、ROS 2 Jazzy、Fast DDS 上运行已有实时性候选版，使用原 A06 的 Z/yaw 合成轨迹、编码器量化、两 IMU 200 Hz、编码器 50 Hz、异步相位、消息类型与 QoS。源、估计器和独立订阅进程使用专用 DDS 域与隔离话题。独立订阅者在解析前记录单调时钟，输出频率用固定窗口的实收包数计算。控制种子为 42，无随机传感器丢帧的常规试验源发送计划相同。矩阵每组 5 s 预热、30 s 完整计数。四路 CPU 压力每 20 ms 目标忙 15 ms。绑核矩阵在所有架构中保留同样的性能核，估计器、订阅者、源在逻辑 CPU 2、4、6，CPU 0 留给独立编码器进程，负载运行在 CPU 8–15。另保留原 A06 入口的 60 s 重跑、故障及长时复测。所有验收均使用冻结 A06 规则，最大间隙同时检查窗边界。

每组保存 `received.jsonl`、`received.csv`、`received_with_transport.csv`（带 RMW 与 Executor 原始时刻）、源发送 `source.jsonl`、回调 `callbacks.jsonl`、CPU/切换采样 `process.jsonl`、计时窗 `window.json`、冻结 `report.json` 和 `transport_report.json`。原始目录为 `/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/ccsv_online_2_1_a061_20261202`。  
[冻结判据](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_ccsv_online_2_acceptance_20261202.md) · [初次 A06](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_ccsv_online_2_1_a06_report_20261202.md)

## 时序剖析

- 源记录计划时刻与真实发送，匹配 IMU 原 ROS header 或编码器 UART 周期序号。RMW 的 source/received 时间戳拆分 DDS 发布至接收。Executor 探针记录公开就绪返回、取包起止、用户回调入口、共享状态锁获得时刻。几何、区间评分、可信度、融合、序列化、RMW 发布独立计时。独立订阅记录回调入口和解码。墙钟减线程 CPU 表示线程不在 CPU 上执行的区间，包含等待锁、线程未获 GIL 及 OS 调度，不能逐项拆分。
- LTTng 用户态另跑单线程四路负载，记录 `rcl_publish`、`rmw_publish`、`rcl_take`、`rmw_take`，以 RMW 源时间戳和收包线程连接本机探针。不将该跟踪组混入架构矩阵。内核 `sched_switch`、`sched_wakeup` 和 perf 软件事件在本轮账号权限下不可用，DDS 接收线程就绪至调度和真实 OS 抢占时间分别标为 **UNAVAILABLE**。未更改系统权限或内核配置。  
  [LTTng 配置及权限输出](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/ccsv_online_2_1_a061_20261202/lttng_load4/lttng.log) · [Native 原始事件](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/ccsv_online_2_1_a061_20261202/lttng_load4/trace_events.txt)
- 固定原单线程在 LTTng 四路负载组实收 198.27 Hz，最大间隙 43.62 ms，最低完整秒 147 包，35 个正常输入失效包。最长间隙内送入 9 条 Base 与 8 条 Platform，估计器只发 1 包，编码器回调占 32.93 ms，其中几何 14.02 ms、区间评分 9.06 ms、可信度 4.63 ms。该组入口处于 DDS 已接收、Executor 尚未接手的 p99 为 Base 4.31 ms、Platform 6.40 ms、编码器 15.26 ms。其 DDS 发布至接收的 p99 仅约 0.19–0.24 ms，显示主要滞后在估计进程的消费侧。
- 独立编码器进程的未绑核四路负载组，最长间隙 24.49 ms 内发了 4 个新状态。末包从 DDS 发布到接收 0.109 ms，DDS 接收到订阅者 Executor 就绪 19.470 ms，就绪至取包约 0.01 ms。编码器前端回调在该间隙内最长 0.17 ms，后台工作最长 6.47 ms。该次最大间隙与编码器前端阻塞可区分，发生在独立收包进程取得就绪任务前。该组另有两个 `base_imu_only` 失效包，Platform 的新数据尚未被估计回调消费，25 ms 新鲜度保护照常生效。  
  [未绑核四路负载原始接收 CSV](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/ccsv_online_2_1_a061_20261202/trial_process_load4/received_with_transport.csv) · [对应逐项时间](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/ccsv_online_2_1_a061_20261202/trial_process_load4/transport_report.json)

## 执行架构

| 方案 | 实现与因果约束 |
|---|---|
| 单线程 | 所有回调与估计共享一个 Executor，调用原有实时性候选的计算路径。 |
| 双线程 | 使用 ROS 2 `MultiThreadedExecutor(2)`，IMU 与编码器分别用互斥 Callback Group。估计器状态仍由一把锁串行保护，防止 IMU、编码器和看门狗并发改写锚点与历史。 |
| 独立进程 | 前端 ROS Executor 保持单线程，几何、区间评分与可信度由独立 Python 进程原样执行。进程拥有验证器与几何状态，前端拥有 IMU 传播及发布状态。 |

独立进程通过有界队列处理 **一个在算和最多一个待办**。只有旧待办被更新的完整批次替换，替换计数保留。编码器工作项只包含其回调之前的 IMU 可用前缀。每个结果关联原始批次，用实际出队后遇到的第一个回调提交。提交时保留原锚点时刻和最旧轴龄，从原锚点用有界 IMU 日志补推到当前前端时刻。补推不产生历史输出。新结果只影响随后生成的状态，过期结果不刷新锚点。主估计代码、融合方程、可信度、标定、25 ms IMU 新鲜度和 150 ms 最旧轴超时均沿用。由于几何是异步完成的，结果返回前个别正常输出仍基于此前已提交锚点，原始日志和提交延时分布可复核该时间差。

未绑核双线程常规组的最坏几何回调墙钟为 1,751.44 ms，线程 CPU 为 118.97 ms。并发看门狗等待状态锁约 1,848 ms，Base 就绪至取包 p99 约 1,118 ms。绑核双线程表现恢复，说明线程竞争、事件分派及运行位置有实测影响。GIL、回调共享锁、ROS 线程池调度和 OS 抢占的贡献没有仅凭这些观测按比例分解。保留两组未绑核失败和部分退出期的 rclpy Destroyable 提示，源、估计和订阅进程返回码均为 0。

## 结果

| 架构 | 负载 | 实收 Hz | 最大 / P99 间隙 (ms) | 最少包/完整秒 | 失效包 | 状态龄 P99 (ms) | 验收 |
|---|---|---:|---:|---:|---:|---:|---:|
| 单线程 | 常规 | 200.00 | 16.31 / 5.67 | 200 | 0 | 1.08 | PASS |
| 单线程 | 四路负载 | 199.77 | 36.79 / 9.33 | 193 | 12 | 1.54 | FAIL |
| 单线程 | 绑核常规 | 200.00 | 17.77 / 6.02 | 200 | 0 | 1.08 | PASS |
| 单线程 | 绑核四路负载 | 200.00 | 16.64 / 6.59 | 200 | 0 | 1.28 | PASS |
| 双线程 | 常规 | 20.97 | 1,849.61 / 1,034.80 | 0 | 377 | 3.55 | FAIL |
| 双线程 | 四路负载 | 39.97 | 971.92 / 501.67 | 3 | 662 | 6.66 | FAIL |
| 双线程 | 绑核常规 | 200.00 | 17.66 / 6.47 | 200 | 0 | 1.17 | PASS |
| 双线程 | 绑核四路负载 | 200.00 | 14.71 / 6.39 | 200 | 0 | 1.27 | PASS |
| 独立进程 | 常规 | 200.00 | 15.96 / 5.80 | 200 | 0 | 1.27 | PASS |
| 独立进程 | 四路负载 | 200.00 | 24.49 / 6.31 | 200 | 2 | 1.55 | FAIL |
| 独立进程 | 绑核常规 | 200.00 | 15.00 / 6.28 | 200 | 0 | 1.12 | PASS |
| 独立进程 | 绑核四路负载 | 200.00 | 16.50 / 6.35 | 200 | 0 | 1.34 | PASS |

全矩阵源频率均为双 IMU 200.00 Hz、编码器 50.00 Hz。状态时间戳严格递增，输出序号无重复和编号缺口。双线程失败组仍存在大量未从 DDS 入队触达算法的输入帧，状态编号连续主要反映已产出的序列。八组通过了各自的全部冻结正常输入判据。独立进程未绑核压力下，最大间隙较同条件单线程短 12.30 ms，失效包减少 10 个。压力下前端编码器回调 p99 从 7.43 ms 降至 0.23 ms，后台编码器工作 p99 7.81 ms，输入回调至提交 p99 13.68 ms。最坏长尾从估计器回调阻塞转移到了收包就绪前。该组全运行窗口观察到 11 次待办替换和 0 次过期提交拒绝。绑核四路负载窗口的编码器前端 p99 为 0.13 ms，后台 p99 3.85 ms，未观察到待办替换。

| 四路负载配置 | 源 CPU (%) | 估计前端 CPU (%) | 独立订阅 CPU (%) | 后台已测计算 CPU (%) |
|---|---:|---:|---:|---:|
| 单线程，未绑核 | 6.29 | 62.61 | 9.48 | — |
| 单线程，绑核 | 5.17 | 44.42 | 7.03 | — |
| 双线程，未绑核 | 5.37 | 106.90 | 1.96 | — |
| 双线程，绑核 | 4.76 | 47.86 | 6.97 | — |
| 独立进程，未绑核 | 5.50 | 49.87 | 9.93 | 28.81 |
| 独立进程，绑核 | 4.83 | 36.79 | 6.70 | 15.12 |

CPU 的 100% 指一个逻辑核，四个负载进程实测分别约占 74.6–74.7%。后台列按工作函数线程 CPU 累加，覆盖编码器处理，排除进程启动和 IPC 管理。各回调的 p50、p99、最大值、墙钟/线程 CPU、状态送达时间与上下文切换原值均随试验保存。  
[矩阵 CSV](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/ccsv_online_2_1_a061_20261202/final_summary/a061_matrix.csv) · [分段延迟 CSV](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/ccsv_online_2_1_a061_20261202/final_summary/a061_transport.csv) · [进程 CPU CSV](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/ccsv_online_2_1_a061_20261202/final_summary/a061_process_cpu.csv) · [最长间隙事件 CSV](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/ccsv_online_2_1_a061_20261202/final_summary/a061_tail_intervals.csv) · [执行架构对比](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/ccsv_online_2_1_a061_20261202/final_summary/a061_architecture_comparison.png) · [未绑核四路负载前后对照](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/ccsv_online_2_1_a061_20261202/final_summary/a061_load_delivery.png)

原 A06 入口的单线程 60 s 复测保留在 `single_*`。常规、绑核常规、绑核四路负载均通过，最大间隙分别为 19.11、18.31、17.90 ms。未绑核四路负载组为 198.90 Hz、最大间隙 65.80 ms、38 个失效包。它说明原始尾部有重复出现的条件及波动，架构间定量对照使用上面的同长度矩阵。

## 故障与持续运行

独立进程在绑核四路压力下依次注入 1 s Platform IMU、双 IMU、编码器断流。三类故障均依照原规则回退，故障及预定恢复窗之外失效包为 0。恢复时长由重新发送首帧到独立订阅首次有效包计算。

| 注入对象 | 退化时间 (ms) | 恢复时间 (ms) |
|---|---:|---:|
| Platform IMU | 26.90 | 6.60 |
| 双 IMU | 27.41 | 2.72 |
| 编码器 | 148.97 | 44.84 |

[故障注入逐次记录](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/ccsv_online_2_1_a061_20261202/process_pinned_faults/report.json)

独立进程固定订阅 CPU 4 的 60 s 负载复测实收 **199.97 Hz**，P99 **6.52 ms**，状态龄 P99 **1.39 ms**，完整秒最低 **198 包**，零失效包。最长间隙 **39.34 ms**，有两个递增序号缺口，整组 FAIL。间隙中估计器发布 7 个新状态，编码器前端最长 0.09 ms、后台最长 3.63 ms。恢复接收的第一包在 Fast DDS 接收后约 23.06 ms 才到 Executor 就绪，之后集中取走多包。两条缺失包的 DDS 接收记录在本试验不可见，不能进一步区分中间件丢包与队列覆盖。  
[60 秒复测冻结统计](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/ccsv_online_2_1_a061_20261202/process_pinned_load4_60s/report.json) · [60 秒独立接收原始 CSV](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/ccsv_online_2_1_a061_20261202/process_pinned_load4_60s/received_with_transport.csv)

将独立订阅者的亲和性从 CPU 4 扩到同一物理核的 CPU 4、5，其余进程与相同四路压力不变。60 s 实收 **199.95 Hz**，P99 **6.17 ms**，状态龄 P99 **1.11 ms**，完整秒最低 **197 包**，零失效包。最大间隙 **41.38 ms**，有三个序号缺口，整组 FAIL。最长间隙内估计器连续发布 8 个新状态，末包从 DDS 接收到 Executor 就绪仍等待约 21.68 ms。该实验未显示给订阅者增加同核 SMT 线程可以消除长尾。  
[双硬件线程订阅者的 60 秒统计](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/ccsv_online_2_1_a061_20261202/process_pinned_sink_smt_load4_60s/report.json) · [对应原始接收 CSV](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/ccsv_online_2_1_a061_20261202/process_pinned_sink_smt_load4_60s/received_with_transport.csv)

LTTng 的 RMW 源时间戳匹配了测量窗内的 19,304 条应用回调，包括 Base 5,931、Platform 5,931、编码器 1,494、独立订阅 5,948。Base、Platform、编码器 DDS 接收到 native take 的 p99 分别为 4.38、6.43、15.49 ms，独立订阅为 0.36 ms。它与应用层分段一致。另将未绑核双线程常规组的 CPython 线程切换间隔由默认 5 ms 改为 1 ms，结果为 22.07 Hz、最大间隙 2,065.39 ms、402 个失效包，单独缩短该间隔未解决问题。  
[原生事件对时报告](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/ccsv_online_2_1_a061_20261202/lttng_load4/native_take_join.json) · [双线程切换间隔诊断](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/ccsv_online_2_1_a061_20261202/multi_short_gil_nominal/report.json)

## 回归、修改文件与复现

冻结核心 25/25，A01 10/10、A02 8/8、A03 3/3、A04 2/2、A05 2/2。完整 ROS 2 环境回归 **52/52**，含两个新提交测试，分别验证异步重放后与同步状态一致、过期工作结果不能刷新轴龄。首轮提交测试采用的 Base 和 Platform 相隔 1 ms，碰到测试夹具的原有节流导致测试取不到包。调整测试输入时序后通过，运行候选与估计算法保留原样。首次绑定助手启动错误以及接收 CSV 对齐分析错误在实验中新产生日志内保留，已分别修复函数复用和按时刻连接计数窗与全原始流。修复分析步骤未改变实收样本或统计口径。全部本轮运行使用虚拟输入，硬件写入为 0。

| 独立工作包 | 新增文件 |
|---|---|
| A07 | `ccsv_online_v2_1_a07/replay_a07.py`、`score_a07.py`、A07 技术报告 |
| A06.1 | `ccsv_online_v2_1_a061/encoder_worker.py`、`runtime.py`、`run_a061.py`、`run_matrix.sh`、`run_lttng.sh`、`match_lttng.py`、`summarize_a061.py`、`test_encoder_commit.py`、本报告 |
| 交接 | `docs/ANTIGRAVITY_REVIEW_BRIEF.md` |

[冻结核心](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/ccsv_online_2_1_a061_20261202/frozen_core.json) · [回归终版日志](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/ccsv_online_2_1_a061_20261202/regression_verified.log) · [A07 报告](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_ccsv_online_2_1_a07_report_20261202.md) · [审查交接](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/ANTIGRAVITY_REVIEW_BRIEF.md)

```bash
stage=agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online_v2_1_a061
out=$(mktemp -d /tmp/ccsv-a061.XXXXXX)
bash "$stage/run_matrix.sh" "$out" 30
source /opt/ros/jazzy/setup.bash
source bone_ws/install/local_setup.bash
python3 "$stage/run_a061.py" --out "$out/60s" --mode process --seconds 60 --load 4 --pin-runtime
python3 "$stage/run_a061.py" --out "$out/sink-smt" --mode process --seconds 60 --load 4 --pin-runtime --sink-smt
python3 "$stage/run_a061.py" --out "$out/faults" --mode process --seconds 30 --load 4 --pin-runtime --profile faults
bash "$stage/run_lttng.sh" "$out/lttng"
python3 "$stage/match_lttng.py" "$out/lttng"
python3 "$stage/summarize_a061.py" --runs "$out" --out "$out/summary"
```

## 剩余问题与下一步

绑核单线程是 30 s 矩阵中最简单的已通过配置，未绑核压力下仍会被编码器回调阻塞。独立进程是本轮最能减少估计器前端阻塞的架构，但两次 60 s 记录均保留了明显的订阅消费长尾，暂不作为部署路径。不采用有共享状态锁的双线程候选。

下一步针对发布后链路，优先在获准的诊断环境同录 DDS 唤醒、订阅线程就绪与内核调度事件，验证长尾由 wait-set 唤醒、CPU 调度还是中间件队列贡献。复测仍用独立订阅实收和原冻结标准。历史 A07 补证重点为指定状态时刻的在线输出覆盖，并单独积累逐轴 RX 提前量大于 25 ms 的有效记录。在 A07 覆盖和 A06 长尾均解决前，Shadow 判定维持暂缓。
