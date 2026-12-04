# CCSV-Online-1 独立技术审查

2026-12-02 · NUC13。范围包括在线核心、ROS 旁路、十组历史真机日志回放和已有五组 SIL 记录。上一轮数学合同见[CCSV-DIF / SE3 审查](paper1/ccsv_dif_se3_theory_audit_20261201/INDEPENDENT_AUDIT_CN.md)。本轮未启动 ROS、未连接真机，硬件写入为 0。复现证据在[异常用例](../results/dual_imu_6pus_state_estimation/ccsv_online_1_independent_audit_20261202/edge_cases.json)和[十组逐样本配对](../results/dual_imu_6pus_state_estimation/ccsv_online_1_independent_audit_20261202/paired_results.json)。

**结论：暂不具备真机只读 Shadow 部署条件。** 节点代码只读订阅并发布独立状态话题，仓内未找到执行链订阅这个话题。隔离设计成立。阻塞点是两种可复现的旁路行为：缺一路 IMU 的启动可中断 ROS 发布，编码器失效后会把长时间外推的旧状态继续发布。时钟异常还能污染估计与历史权重，已有 SIL 平均输出频率仅 159.39–187.94 Hz。当前可保留为离线回放与隔离 SIL 版本。这里的判定针对旁路输出的可靠性和可解释性，没有证据表明它直接下发过任何运动命令。[节点 I/O](../agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online/ccsv_online_ros2_node.py#L56)

## 1. CV 门控的锚点信息

**位置与判定。** 发布端 `_emit_state` 用已建锚点的姿态、速度和当前输出时刻推演 CV，再对固定六轴做逆解和 RMS。这部分不依赖下一批编码器的实测值、RX 或有效掩码。权重可随当前查询时距变化，这不构成使用未来数据。历史评分 `_verify_interval` 会按下一批实际 RX 和 120 ms 门筛选目标轴，再用这批轴的共同 RMS 重算 CV 权重。它仅继承锚点的角、平移权重；这个共同 CV 门控在锚点时不可知，一个轴的评分还可能间接依赖其他轴后来到达的时刻。在线递推按当时状态形成的预测与该批结束后重建的预测是两条路径。[实时门控](../agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online/online_estimator.py#L125) · [历史评分](../agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online/online_estimator.py#L204)

**复现与影响。** 在同一锚点、相同的第 1 轴 20 ms RX 和同一编码器标签下，把另外五轴的目标时刻从 20 ms 改到 40 ms。第 1 轴的评分预测增量从 **2.826 µm** 变成 **5.252 µm**。这是后续目标时刻依赖的反例，不是测量值提前泄漏。再把其他五轴推过 120 ms 排除门，只有第 1 轴评分，真实有效轴 RMS 为 **2.826 µm**，日志仍除以 6 得 **1.154 µm**，因此部分样本会把监控残差压低。[目标门](../agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online/online_estimator.py#L216) · [评分与 RMS](../agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online/online_estimator.py#L245)

**建议。** 发布与评价共用同一门控函数与明确的时刻合同。面向某个已知查询时刻，固定六轴计算一次；面向锚点时固定名义预测步长，下一批只提供标签。留存预测产生时的锚点、状态时刻、源时刻和实际权重，回放优先评分此前真正生成的预测。部分轴只对有效轴统计 RMS，同时保存掩码与分母。

## 2. 未来、乱序、重复和异常时戳

**位置与判定。** 同侧严格更老的 IMU 被拒绝，`_fresh_pair` 会拒绝负龄和超过 25 ms 的配对。正常按主机回调时刻、全局有序进入核心时，这些检查有效。核心仍允许同侧相等时戳覆盖，未校验外部时戳是否远超当前到达时刻。跨侧回退事件可在不推进游标时改写 `_live_raw`。编码器路径没有以全局 ready、UART 周期号、逐轴 RX 拒绝重复或旧批次，仍把回调年龄交给旧 verifier。ROS 包装给 IMU 重新记回调时刻，未保留原发布时刻做重复和源龄诊断；编码器周期号虽传入，核心未用。常规单执行线程的回调到达时刻应单调，不能据此保证上游采样顺序。SIL 抖动在各路独立修正时戳，还可产生跨路逆序。[IMU 接入与推进](../agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online/online_estimator.py#L109) · [编码器接入](../agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online/online_estimator.py#L264) · [ROS 时间戳](../agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online/ccsv_online_ros2_node.py#L76)

**复现与影响。**

- 同侧同一时戳重送另一有限陀螺值，计入接受数并覆盖旧值。先输入 Platform 170 ms，再送 Base 165 ms，这个 Base 包会输出过期分支，实时游标仍在 170 ms，`_live_raw` 被改空。该用例中有效配对环仍有序；没有观测到旧回调直接输出未来惯性位姿。
- 把已用过、各轴 RX 都为 158 ms 的同周期反馈在 170 ms 重新送一次，仍建立 170 ms 新锚点；再次送同一个包又增添一个锚点。逐轴拟合器拒绝重复采样，外层没有检查该拒绝结果，旧测量于是能刷新锚点年龄。
- 在已有较新历史后直接送一个 50 ms 的旧编码器回调。窗内有 **36 个较该时刻更晚**的历史标量，verifier 将负龄截为 0，得到有效样本 36。未来时戳的 Platform 包也可污染最新槽，使随后正常 Base 包落入失配。以上是接口级反例；未声称十组顺序回放出现同样的乱序泄漏。[旧 verifier 年龄](../agent_docs/stages/dual_imu_6pus_state_estimation/state_feedback_research/ccsv_fusion.py#L135) · [逐轴拟合拒绝](../agent_docs/stages/dual_imu_6pus_state_estimation/stage_c/estimation.py#L12)

**建议。** 分离单调接收时刻、源采样代理、处理和发布时刻。在进入状态前进行单源身份/周期和时间检查，以明确策略拒绝重复、过远未来、旧批以及跨源晚到事件。不允许旧事件修改实时游标或输入持有状态。调用 verifier 前显式筛尽未来历史，避免用年龄钳位代替拒绝。收到新的可用编码器轴后才刷新相应轴龄；若驱动重启需明确切分会话。异机或不同域的采样时间须经过已知时钟映射。

## 3. 重复亚步量化残差与平移准入

**位置与判定。** 在线复用未改的 `ClosedChainSubspaceVerifier`。评分将每轴残差逐项送入，未对同一量化格内的重复信息去相关，也未增加平移独立激励判据。[历史输入](../agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online/online_estimator.py#L250) · [原分数与准入](../agent_docs/stages/dual_imu_6pus_state_estimation/state_feedback_research/ccsv_fusion.py#L90)

**复现与影响。** 通过在线对象持有的 verifier 重做上轮反例。以量化格中心为零，编码器始终读 0，保持、CV、陀螺候选为 −4 µm，惯性候选为 −2 µm。重复 12 批、每批六行，全部落在同一 25 µm 格。结果 `f_trans_orth=21.830`、`w_trans=1`。这是算法可以把同一个格内的偏差当成积累证据的反例。没有独立的亚步真值可据此判定真实日志中发生了哪次假触发。

**建议。** 对平移正交分量加入独立于行数的有效激励条件，合并同一来源、同一量化格内的重复证据。标记长时间无代码跨格及低运动段，避免它们使平移权重上升。用固定方差下界以外的区间似然或批级统计作离线对照，覆盖静止、亚步往复、跨格和已知真实平移。保留可复现反例做回归。

## 4. NaN、Inf、失联和部分编码器故障

**位置与判定。** 非有限 IMU 向量和不合规的整批编码器能被拒绝。IMU 拒绝后仍会短时持有旧有效样本。编码器链的错误会清除 `GeometryStream.latest`，但不清除在线对象的旧锚点。输出只标 IMU 过期，缺少编码器锚点有效性和超龄回退；120 ms 限制只适用于评分。最终 IK 和严格 JSON 发布缺少每事件异常隔离。[输入与输出](../agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online/online_estimator.py#L125) · [编码器回调](../agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online/online_estimator.py#L264) · [发布](../agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online/ccsv_online_ros2_node.py#L91)

**复现与影响。**

- 编码器已经建锚，Platform 从未到达时，Base 回调生成三权重全零、`imu_stale=true`、`imu_age_ms=Inf` 的输出。严格 JSON 序列化抛出 `ValueError`，ROS 主循环只在 finally 做退出清理。后台写器会转换非有限值，所以存在日志可能取得这一行、ROS 话题却未成功发布的情况。
- 分别给 Platform 输入 NaN 和 Inf 均被拒绝，下一 Base 输出仍用 5 ms 前的旧 Platform 样本，标志为非 stale。只丢 Base 时，Platform 连续输入不出任何包，当前没有看门心跳；订阅者无法从这一话题即时收到降级状态。
- 在无 Platform 的旧锚点上恢复新鲜双 IMU，年龄 3 ms 时仍标 stale，直至收到下一有效几何锚点。原因是重新初始化反复在旧锚点查询较晚才出现的传感器时戳。已有状态时，失联路径跳过积分但没有把状态标为不可继续传播；重连与间断需作为明确状态转换处理。
- 单轴故障码、非有限计数、未来轴时戳和不足六轴的四批错误均被拒绝，但在双 IMU 正常时，**编码器年龄 505 ms 仍发布**。单独把同一旧锚点的外推速度设得很大，工作区 IK 异常穿透回调。这一强制输入证明异常路径，未声称真实短时失联必然达到该工作区边界。[初始化重连](../agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online/online_estimator.py#L100)

**建议。** 对下游只发布有限数或显式空值，带逐路有效性、逐轴年龄和回退原因。先验证数据再接纳锚点。锚点过期或断轴时，在可解释的短时限内保留已验证的几何保持，否则输出无效状态；从当前可用时刻重置重连状态。单条消息/IK/JSON 异常需要隔离和计数。用单路缺失、双路失联、恢复和坏编码器的可重复用例验证发布连续性或明确的失效通知。

## 5. 三权重、预热以及实际使用状态

**位置与判定。** `on_joint_feedback` 始终以 `cur_d_cv_rms=None` 更新历史判据。输出再用当前时刻重算 `w_cv`，复制历史的角/平移权重及 mode。预热时历史 CV=1、角=1、平移=0，即使有效历史数为 0，标签也可以是 `dual_gyro_verified`。反过来，`encoder_hold` 并不将所有惯性权重置零。输出也没有独立的权重来源锚点和验证级别。[预热和标签](../agent_docs/stages/dual_imu_6pus_state_estimation/state_feedback_research/ccsv_fusion.py#L142) · [输出合成和 twist](../agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online/online_estimator.py#L136)

**复现与影响。** 空历史直接进入在线对象 verifier 得到角 1、平移 0、有效数 0 和 verified 标签。既有 SIL/历史日志也可直接用 mode 联查有效权重。权重不是传感器有效位。另一个相关问题是发布的 twist 由经验混合计算，未对位姿合成里的时变权重求导。纯 Z 匀速、`w_cv≈0.5` 的独立例中，发布速度 **0.500 mm/s**，发布位姿的中心差分约 **1.000 mm/s**。按 TWIST 接口消费时，这种不一致会产生错误的速度反馈。

**建议。** 拆出 input-valid、warmup/prior、verified、requested weight 与 applied weight，按实际权重及来源生成输出模式；发布实际使用的权重时间和通道年龄。在正式给控制用之前，定义并验证 twist 与位姿的关系，明确换锚点、权重跳变和滤波的处理；若保留混合速度代理，应明确命名并评估。

## 6. 联合 MAP、Schur 补和退化处理

**位置与判定。** 主要数学实现沿用旧 verifier。加权投影和 Schur 代数成立。正向残差分数仍是工程门，当前不能当作具有已校准显著性的经典偏 F。联合分支仍是解析无约束解、逐坐标 clip 后以历史关节代理 RSS 比较。触边时一般不等于盒约束 MAP；退化时的绝对阈值、零列可分度默认值和非有限防护也未改变。[统计求解](../agent_docs/stages/dual_imu_6pus_state_estimation/state_feedback_research/ccsv_fusion.py#L165) · [联合分支](../agent_docs/stages/dual_imu_6pus_state_estimation/state_feedback_research/ccsv_fusion.py#L185)

**复现与影响。** 两列严格共线的正控制中，可分度 0、平移权重 0。两列均为零时却返回可分度 1、角权重 1，不能用这些量宣称独立信息已证实。盒约束反例中，Hessian 为 `[[2,1],[1,2]]`，无约束解 `(1.4,0.4)`，逐坐标 clip 给 `(1,0.4)`，独立约束求解给 `(1,0.6)`。这会影响触界时的权重和降级解释，暂无证据量化十组历史日志受此影响的大小。

**建议。** 保留加权投影并显式报告两列能量和可辨识状态。对联合问题用尺度归一或稳定分解，精确求二维盒内/边界极小，随后独立比较一致的残差目标。近退化、非有限和低能量应按显式状态退出。把“偏 F、MAP”的论文与告警措辞限定到实际模型和实现。

## 7. 200 Hz、计算耗时与运行隔离

**位置与判定。** 输出由 Base IMU 回调触发，2.5 ms 仅为最短输出间距。闭链验证与状态发布在同一 `spin_once` 循环中。包内 `compute_ns` 只测 `_emit_state` 的内部耗时，漏掉此前的配对和惯性传播、序列化、写队列和 DDS 发布。计数发生于 publish 之前，也未测订阅者接收。档案回放的频率取 0–50 ms 间隔的中位数倒数；不能作为持续 200 Hz 的实测速率。[发布触发与计时](../agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online/online_estimator.py#L125) · [ROS 执行和统计](../agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online/ccsv_online_ros2_node.py#L91) · [历史回放频率](../agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online/replay_10_real_logs.py#L98)

**复现与影响。** 从已有五组 SIL 的实际状态日志按 \((N-1)/(t_{\rm last}-t_{\rm first})\) 独立复算如下。属于带 ROS 和虚拟执行链的档案，未连接真机或重新启动 SIL。由回调状态记录可知已达不到持续 200 Hz，话题端到端送达率和对原 Force 的并行负载影响仍未知。

| SIL 场景 | 源端状态日志速率，Hz | 输出间隔 p95 / 最大，ms | 发包函数内部 p99，ms | 闭链回调 p95 / 最大，ms |
|---|---:|---:|---:|---:|
| 标称六自由度 | 184.95 | 9.431 / 16.476 | 0.621 | 9.340 / 11.509 |
| 静止到启动 | 166.51 | 8.870 / 14.084 | 0.565 | 5.771 / 10.560 |
| 抖动、延迟、丢批 | 179.90 | 9.499 / 23.461 | 0.648 | 9.135 / 12.008 |
| 陀螺偏置 | 187.94 | 8.307 / 14.931 | 0.614 | 9.004 / 10.349 |
| 加计偏置 | 159.39 | 9.850 / 18.034 | 0.568 | 9.448 / 11.084 |

既有 SIL 脚本的完成路径汇总驱动退出、输出频率和耗时后返回，没有按 200 Hz 或最大间隔将场景判失败。因此“5 组流程完成”不能作为实时通过。对当前原回放入口 replay_one 的额外抽查也显示，Quiet 的归档/本次输出数为 3,688 / 3,986，频率 198.21 / 197.25 Hz；D2 为 6,280 / 6,597 和 175.41 / 197.62 Hz。二者对应的逐轴评分完全一致。这里能确认输出统计未随现代码复现，归档差异原因未能由现有元数据定位。对新十组主机时戳回放按完整窗口估算的生成速率约 195.34–199.92 Hz，最大间隔约 148.876 ms，仍不代表 DDS 到达节拍。[SIL 完成条件](../agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online/run_sil_validation.py#L125) · [原入口抽查](../results/dual_imu_6pus_state_estimation/ccsv_online_1_independent_audit_20261202/upstream_replay_spotcheck.json)

目前也不具备严格的全进程有界内存论证。输入环有最大长度，但输出时戳及两类计时列表持续追加，几何拒绝列表也能增长。短时 SIL 的 RSS 不能外推到长跑。[统计容器与健康采集](../agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online/ccsv_online_ros2_node.py#L47) · [几何拒绝列表](../agent_docs/stages/dual_imu_6pus_state_estimation/stage_c/estimation.py#L33)

**建议。** 先用独立接收者检查 seq 缺口、实际到达间隔、输出有效时龄和完整回调耗时，分别报告同负载下有/无旁路时原控制的节拍。若 200 Hz 是目标，确认输入确有 200 Hz，并将 50 Hz 验证改成受预算、互不争用状态的路径，可用不可变快照、时间戳保护和有界队列。不能只加线程并共享现有缓存。统计容器改为有界窗口或在线累计。若允许明确的降级输出率，应公开规格并和有效性约定一并验收。[ROS 2 executor](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Concepts/Intermediate/About-Executors.rst) · [ROS 2 QoS](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Concepts/Intermediate/About-Quality-of-Service-Settings.rst)

## 8. 在线与离线的时间锚点和有效样本

**位置与判定。** 已有报告中同一次在线回放内部，各方法使用相同评分行。这些行来自收到编码器后重建的 `q_ccsv`，不是 ROS 已经发出的 200 Hz `q_pred_m`。在线原汇总直接拿 stride=1 的 RMSE 减去离线 stride=3 的归档指标，两个均值的样本集合、历史反馈节奏和 CV 门控不一致。线上同锚点对固定双陀螺的比较可以复核；跨在线/离线的原差值不能归因于逐帧验证更及时。[评分记录与时间窗](../agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online/replay_10_real_logs.py#L80) · [直接跨表相减](../agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online/replay_10_real_logs.py#L117)

**复现与影响。** 独立脚本从原始十组日志重建线上评分行和冻结的离线 h1 行，使用 `(anchor_ns,target_rx_ns,ready_ns,axis)` 精确联接，并检查双方原始标签完全相同。配对结果如下；数值为配对后的两种重建评分，单位 µm。

| 运行 | 在线全部评分轴行 | 离线 h1 / 交集轴行 | 在线 / 离线交集 RMSE | 配对差 |
|---|---:|---:|---:|---:|
| shadow | 2,100 | 702 / 702 | 19.852 / 19.806 | +0.046 |
| quiet | 5,988 | 1,992 / 1,992 | 5.721 / 5.721 | −0.0005 |
| y_active | 6,000 | 1,998 / 1,998 | 17.413 / 17.475 | −0.062 |
| m1 | 56,982 | 18,990 / 18,990 | 30.670 / 31.002 | −0.332 |
| stage_d2 | 9,900 | 3,300 / 3,300 | 25.734 / 25.880 | −0.145 |
| stage_e1_2 | 9,852 | 3,282 / 3,282 | 24.573 / 24.818 | −0.246 |
| stage_g1 | 9,906 | 3,300 / 3,300 | 25.065 / 25.743 | −0.678 |
| stage_g21 | 9,894 | 3,294 / 3,294 | 15.832 / 15.878 | −0.045 |
| stage_g22_active | 9,894 | 3,294 / 3,294 | 23.455 / 23.704 | −0.249 |
| stage_g22_real | 9,900 | 3,300 / 3,300 | 18.796 / 19.080 | −0.284 |

总计在线 130,416 行，离线 43,452 行，交集 43,452 行。十组在线评分值、离线主评分值和样本计数均可复现归档。交集中两边保持、CV、双陀螺的数值候选逐行相同，完整惯性候选最大差约 \(4.2\times10^{-11}\) µm。Shadow 原归档中跨集合差 +1.025 µm 在配对后变为 +0.046 µm，D2 从正差变为负差。配对后仍可看到不同的 CCSV 预测，历史反馈频率、历史选择与 CV 合成合同仍混在一起。小于 1 µm 的聚合差不能直接当作物理准确性或统计显著性。Quiet 的纯回放窗口中，3,986 包里有 3,985 包标签为 encoder_hold 同时至少一个权重超过 0.1。这是公开字段语义矛盾，未由标签推断真实运动。

**建议。** 固化共同键、评价窗、有效轴和对照历史节奏，分别比较“同样历史、同样位姿合成”的算法差异和“仅改变更新节奏”的收益。保留交集外覆盖率、分块误差和状态有效期。若要声称在线状态精度，必须从真正输出的状态在已定义的因果时刻评分，不用收到目标批次后的重建替代。

## 修复清单与 Shadow 判据

| 顺序 | 修复 | 验收 |
|---|---|---|
| P0-1，输入与时序 | 在在线入口实现可核对的单调时间、同源去重和跨源迟到策略，明确区分观察可用时刻与物理采样代理 | 重复帧不建新锚，旧批不会改变历史权重，未来异常不污染两端配对。原有单侧过期检查保留。 |
| P0-2，故障发布 | 缺包的数值采用有限或空值，输出显式有效性和年龄。增加编码器锚点有效期和可执行的失效分支，隔离 IK/序列化异常，处理重连 | 缺一路启动可以持续发出定义清楚的诊断或等待行为。NaN、Inf、断轴、超龄及恢复不崩溃。旧锚点过期后不再冒充有效预测。 |
| P0-3，实时预算 | 将 50 Hz 验证与 200 Hz 输出的长回调隔离或缩短。记录各级耗时、独立订阅到达及 seq 缺口，使用有界统计 | 在隔离 SIL 先确认拟部署负载下满足约定频率及尾部间隔。在只读运行中也可证明不会把时间开销悄悄转嫁到 Force 链。 |
| P1-1，状态可信度 | 用实际权重、预热与输入状态驱动标签，区分可信状态与代理 twist。对重复量化格和低激励平移保守处理 | 旧反例不因重复样本触发平移，冷启动不冒称已验证，速度合同明确。需要时先在 Shadow 输出中将未验证平移标为 provisional。 |
| P1-2，数学和论文证据 | 联合盒解与 Schur 退化明确化。实时/评分用相同时间合同，对真机日志统一键和评价窗 | 拿出按实际发布状态评分的可复核结果，明确误差、覆盖率、历史和样本的差异；保留旧版历史结果用于比较。 |

P0 修复前，不建议把此版本与运动中的真机控制链并行联跑。P0 后先在隔离 SIL 复核，并将未完成的统计通道显式标记；只读 Shadow 的目的随后是检验真实负载与数据质量，不能在 Shadow 前预先宣称已达 200 Hz 或已改善闭环。

## 复现入口

两段脚本只导入原纯数学/回放模块，读取现存数据。输出应使用新的文件名。

~~~bash
base=agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online_audit
out=results/dual_imu_6pus_state_estimation/ccsv_online_1_independent_audit_20261202
PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  python3 "$base/edge_cases.py" --out "$out/edge_cases_NEW.json"
PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  python3 "$base/paired_replay.py" --workers 3 --out "$out/paired_results_NEW.json"
~~~

[异常用例脚本](../agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online_audit/edge_cases.py) · [配对回放和 SIL 复算脚本](../agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online_audit/paired_replay.py)
