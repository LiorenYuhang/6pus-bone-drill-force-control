# CCSV-Online-2.1 下一阶段验证

2026-12-02 · NUC13ANKi5 · ROS 2 Jazzy · Fast DDS

**A07.2 冻结配对通过，A06.2 名义压力通过，A07.3 真实链路按时覆盖不足。暂不进入 CCSV-Real-Shadow。**

## A07.2 算法与原冻结评分

Antigravity 对 A07 独立复核时查明，890 个缺失轴对应 260 个状态时刻，原始 Base 回调间隔小于 2.5 ms，但源身份仍合法。候选沿用每源身份去重、25 ms IMU 源龄限制及递增状态戳，对每条新接受的 Base 帧生成状态。证据是每个回放事件实际返回的包。10 ms Watchdog 在后续 ROS 节点实跑中保留。  
[Antigravity A07 独立审查](/home/lyapunov/.gemini/antigravity/brain/337f6df9-d37e-42e1-922a-9f04f47cbebb/.system_generated/logs/transcript_full.jsonl:106) · [原冻结验收](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_ccsv_online_2_acceptance_20261202.md)

实时输出的 `w_cv` 取原位移 SNR 权重与因果速度 SNR 权重中的较大者。速度 SNR 由同一尾随 Huber 轴拟合已有的斜率、斜率方差和量化噪声底构成。这样在短预测跨度内仍能利用已测得的真实斜率，静止或未得到显著斜率时仍可收缩。可信度求解器及 `w_trans` 的闭链门控保持原样。在线与离线参考都使用相同训练批次、逐轴评分时间及 25 ms 源龄，当前目标反馈从后续锚点才可进入权重历史。离线参考仍用单独的遗留可信度实现。

**原冻结 A07 PASS，10/10 会话达到 99%。** 共同有效为 **43,440 / 43,444（99.99%）**，890 个节流缺失轴全部恢复。另 4 个轴在同一个时刻合法触发 Platform IMU 过龄。所有通过的输出继续满足闭链权重、位姿和六轴 IK 重算。使用原版实际发布的同一组 42,550 个轴复算，新旧十会话等权 RMSE 为 **21.763 vs 21.925 µm**。按新共同样本看，候选比仅移除节流的对照低 **0.163 µm**，动态参考段低 **0.259 µm**，静止参考段高 **0.122 µm**。候选对静止参考段仍优于固定双陀螺。新共同样本上，动态与静止参考段的平均 `w_cv` 分别为 0.832 和 0.177。仅移除节流的预测在 42,550 个旧样本上与原包预测的最大数值差小于 2.1×10⁻¹⁶ m。

| 方法 | 43,440 同样本，十会话等权 RMSE (µm) |
|---|---:|
| Encoder CV | 24.159 |
| Dual gyro | 22.071 |
| Dual inertial | 21.892 |
| 固定加计 0.25 / 0.50 / 0.75 | 21.972 / 21.909 / 21.882 |
| Legacy accel | 21.811 |
| 仅移除节流，原权重 | 21.949 |
| 候选，固定 `w_cv=1` | 21.830 |
| 候选，关闭 `w_trans` / 固定 `w_trans=1` | 22.042 / 21.861 |
| 同训练计划的离线 CCSV | 21.786 |
| **A07.2 在线候选** | **21.786** |

RMSE 评价留出六轴编码器预测。会话等权统计用于全域及有足够会话支持的参考运动分层。逐轴 RX 提前量与完整批次间隔分别分箱，CSV 保留轴数及不同批次数，稀疏长箱只展示支持量。实际逐轴提前量无 25 ms 以上观测，不能外推加计长预测收益。  
[冻结合格明细](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/ccsv_online_2_1_next_20261202/a072/frozen_a07.json) · [同旧样本对照](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/ccsv_online_2_1_next_20261202/a072/same_rows_old_vs_new.csv) · [消融及比较](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/ccsv_online_2_1_next_20261202/a072/session_weighted.csv) · [分轴和分层原值](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/ccsv_online_2_1_next_20261202/a072/metrics.csv) · [两类时间的样本支持图](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/ccsv_online_2_1_next_20261202/a072/a072_support_by_timing.png)

## A06.2 绑核单线程与独立接收

估计器、独立订阅、发送端固定在 CPU 2、4、6，四路 CPU 负载使用隔离的 E-core 集合。采用相同 ROS 时间、QoS、200/200/50 Hz 虚拟输入和冻结计数，5 s 预热、60 s 测量。接收端在回调入口记原始时间戳，使用有界分块写出完整报文，解析和校验在接收试验后执行。诊断槽溢出会使试验失败。估计器节点保留原单线程 Executor 和同步锚点提交，有界化节点耗时统计的历史。观测 GC、RMW 收包、wait-set 起止、Executor 就绪、take 及订阅回调，零超时阈值改动。

| 绑核、四路负载、60 s | 实收 Hz | 最大 / P99 间隙 (ms) | 最少包/完整秒 | 失效包 | 状态龄 P99 (ms) | 冻结判定 |
|---|---:|---:|---:|---:|---:|---|
| 前版估计器与流式独立订阅 | 200.00 | 14.01 / 6.17 | 200 | 0 | 1.20 | PASS |
| 新估计器与累积独立订阅 | 199.95 | 44.17 / 5.96 | 197 | 0 | 1.10 | FAIL |
| **新估计器与流式独立订阅** | **200.00** | **15.12 / 6.42** | **200** | **0** | **1.27** | **PASS** |

累积组的最长间隙与 Gen-2 GC 重叠 **43.89 ms**，前一回调线程 CPU **43.81 ms**，中途仍发布 8 个新状态，独立订阅缺 3 个序号。下一包在 DDS 收到后约 **22.84 ms** 才回到 wait-set 返回点，随后至 Executor 就绪仅 **0.03 ms**。流式组没有这类 Gen-2 停顿，最大 GC 约 **0.77 ms**，其最长间隙附近 DDS 到 wait-set 返回 **0.05 ms**。A06.1 历史对照中，未绑核共享锁双线程在四路负载下为 39.97 Hz、971.92 ms。独立编码器进程在绑核四路负载的 60 s 试验中有 39.34 和 41.38 ms 收包间隙，两次皆受同类订阅记录器停顿影响。原判定保留。本轮以绑核单线程完成直接复测，未引入这两种架构。未取得内核调度轨迹，无法定量分离剩余 OS 抢占成分。

另一次 60 s 四路负载故障组中，Platform IMU、双 IMU、编码器停流的恢复分别为 **2.16、2.11、44.45 ms**，三项注入恢复判据通过。该次测量在预设故障及恢复窗之外出现 **5 个 IMU 过龄失效包**，故障组整体 FAIL。该 75 ms 区段源最大发送偏移约 2.61 ms，节点收到样本至 Executor 就绪最长约 23.83 ms，并叠加了约 12.92 ms 的一次编码器回调。保留失效和原始证据，25 ms 龄限照常生效。  
[Antigravity A06.1 独立审查](/home/lyapunov/.gemini/antigravity/brain/337f6df9-d37e-42e1-922a-9f04f47cbebb/.system_generated/logs/transcript_full.jsonl:154) · [A06.2 采样组](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/ccsv_online_2_1_next_20261202/a062/new_stream/report.json) · [实际收包原始时间戳及 CSV](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/ccsv_online_2_1_next_20261202/a062/new_stream/received_with_transport.csv) · [含窗外过龄的专项](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/ccsv_online_2_1_next_20261202/a062/new_faults/report.json)

## A07.3 真实 ROS 2 历史回放

把十组历史 IMU 与六轴轴反馈在隔离 DDS 话题按原始间隔发送。时间仅整体平移到本次主机时钟，保留原 ROS 发布时间戳身份、逐轴 RX 先后及批次可用关系。使用相同实际 ROS 节点、单线程 Executor、原消息与 QoS、10 ms Watchdog 和独立订阅。按历史指定 Base 状态身份、原锚点批次和逐轴截止时刻连接实际订阅样本。每个预测同时检查实际发布早于轴 RX/整批边界，以及使用的 Platform 源在原固定 Base 状态时刻已到达。预测子集与按时交付子集分别计算各自相同样本的 ROS 与离线 RMSE。原 A07 评分器保持冻结，A07.2 仍按原回放时钟评分。这里另列 ROS 调度后的实收与该目标截止前输出的覆盖。

| 会话 | 截止前发布 / 收到 / 计划轴 | 实收 Hz | 最大间隙 (ms) | 失效包 |
|---|---:|---:|---:|---:|
| m1 | 16,037 / 15,181 / 18,982 | 199.97 | 27.11 | 7 |
| quiet | 1,630 / 1,618 / 1,992 | 199.80 | 35.05 | 4 |
| shadow | 694 / 614 / 702 | 200.00 | 9.66 | 0 |
| stage_d2 | 3,280 / 3,182 / 3,300 | 200.00 | 18.69 | 0 |
| stage_e1_2 | 3,274 / 3,262 / 3,282 | 199.36 | 33.60 | 8 |
| stage_g1 | 3,075 / 2,958 / 3,300 | 199.98 | 17.45 | 1 |
| stage_g21 | 2,491 / 2,355 / 3,294 | 200.00 | 17.21 | 0 |
| stage_g22_active | 2,745 / 2,607 / 3,294 | 200.01 | 16.31 | 0 |
| stage_g22_real | 2,405 / 2,183 / 3,300 | 200.02 | 27.86 | 2 |
| y_active | 1,374 / 1,336 / 1,998 | 200.15 | 12.91 | 0 |

截止前发布、实际独立订阅且满足预定来源与锚点的共同预测轴为 **37,005 / 43,444（85.18%）**，同样本会话等权 RMSE 为 **21.427 µm 对 21.538 µm**（ROS 2 对 A07.2 离线）。截止前收到的更严格子集为 **35,296（81.24%）**，同样本会话等权 RMSE 为 **21.340 对 21.458 µm**。两套 RMSE 分别使用各自的共同有效集合。数值略低仅描述该批匹配样本。十组中 2 组发布率达到 99%，1 组按时接收率达到 99%。

发布匹配的缺失 6,439 个轴中，6,429 个已出现对应包但发布超过轴截止，6 个消费了原冻结 Base 时刻之后的 Platform 数据，4 个合法源龄失效。按时发布的包中还有 1,709 个在截止之后才被订阅端收到。固定计划已有 **8,109** 个轴从选定 Base 状态到轴 RX 只留不足或等于 1 ms，最短 1.25 µs。保留实际发布/收到时刻解释覆盖差异，发布后等到目标的样本不补入评分。

状态龄 P99 各组为 **1.02–1.19 ms**，实收频率 **199.36–200.15 Hz**，状态时间戳严格递增，实收序号无重或缺号。共观察到 **22 个失效包**。Quiet、M1 的最大间隙没有出现 GC 长停顿，间隙内无 Base 或 Platform 发送事件，Watchdog 随后按原规则发出无效状态。另在 Quiet 历史回放中各注入 1 s Platform、双 IMU 和编码器缺失，三项产生预期失效状态和权重，独立接收恢复分别为 **5.77、6.67、45.62 ms**。  
[十组实收及配对 CSV](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/ccsv_online_2_1_next_20261202/a073_summary.csv) · [M1 原始接收 CSV](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/ccsv_online_2_1_next_20261202/a073/m1/received_timing.csv) · [M1 逐轴因果配对记录](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/ccsv_online_2_1_next_20261202/a073/m1/paired_ros.csv) · [真实日志注入恢复](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/ccsv_online_2_1_next_20261202/a073_fault/quiet/report.json)

## 推荐配置、回归和复现

**下一轮软件验证使用 A07.2 的速度 SNR 门控与闭链 `w_trans`，架构沿用绑核单线程。** Shadow 维持暂缓。主要剩余问题是历史回放的按时发布/交付覆盖，以及源断档和调度尾部下的有效状态可用性。名义压力试验结果和历史输入下的失效记录均应保留。下一步在不改变冻结样本的情况下，针对小于 1 ms 截止余量的键测量具体发送、计算、发布和接收的分项时间，并复验长间隙和过龄恢复。

冻结核心 **25/25**。完整 ROS 2 回归 **52/52**。初次 pytest 误从旧目录导入估计器，且真实日志的辅助标记依赖测试夹具未提供的属性。重跑显式加载候选，把回放标记移到试验夹具，并将浮点零斜率按数值精度验证，候选运算、验收阈值与原评分器无变动。全程 `hardware_write_count=0`，只读原始日志和本机模拟 ROS 拓扑。

算法、因果回放、统计和单元测试在 `ccsv_online_v2_1_a072/`，实际 ROS 接收、历史发送及汇总在 `ccsv_online_v2_1_a062/`。原有 v2.1、A07、A06.1 及历史结果保留。  
[候选估计器](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online_v2_1_a072/online_estimator_v2.py) · [历史 DDS 入口](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online_v2_1_a062/replay_ros.py) · [A06.2 明细 CSV](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/ccsv_online_2_1_next_20261202/a062_summary.csv) · [冻结核心](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/ccsv_online_2_1_next_20261202/frozen_core.json) · [完整回归日志](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/ccsv_online_2_1_next_20261202/regression_final.log)

```bash
s=agent_docs/stages/dual_imu_6pus_state_estimation
out=$(mktemp -d /tmp/ccsv-next.XXXXXX)
python3 "$s/ccsv_online_v2_1_a072/replay_a072.py" --out "$out/a072"
python3 "$s/ccsv_online_v2_1_a072/score_a072.py" "$out/a072"
source /opt/ros/jazzy/setup.bash
source bone_ws/install/local_setup.bash
python3 "$s/ccsv_online_v2_1_a062/run_a062.py" --out "$out/a062/new_stream" --seconds 60 --pin-runtime --load 4
python3 "$s/ccsv_online_v2_1_a062/replay_ros.py" --out "$out/a073" --offline "$out/a072"
python3 "$s/ccsv_online_v2_1_a062/replay_ros.py" --out "$out/a073_fault" --offline "$out/a072" --runs quiet --faults
python3 "$s/ccsv_online_v2_1_a062/summarize_next.py" "$out"
```
