# NUC13 双 IMU 与 6PUS A/B/E 静态只读实录

2026-12-04，北京时间 14:11，NUC13ANKi5。**三路真实数据已接通，完成 95.00 秒只读采集。** A/B/E 共有 **4,727 / 4,750** 次配对有效查询，排除开头 5 秒后的静态指标使用 **4,477 帧、89.78 秒**。寄存器写入计数在关闭前后均为 **0**。

## 真实发布入口与隔离

启动前，默认 ROS 域和历史域 77 均只看到标准 ROS 话题，三个持久串口存在且空闲，没有运行中的传感器发布节点。历史 Force 脚本在域 77 中按会话启动双 H30；六轴话题由其 UART 所有者在运行期间发布。旧 Shadow 部署只订阅，因而单独运行时图中没有源。此次在同一域启动独立传感器入口后，三个话题各有一个发布者和一个 Shadow 订阅者，确认了可用的 DDS 和 QoS 配置。

| 数据源 | 实际运行入口 | Topic | 实收 |
| --- | --- | --- | --- |
| Base H30 | `h30_imu/h30_imu_node`，USB ID `5B32028000`，`ttyACM0`，460800 baud | `/pus6/imu_base/data` | 18,995，199.94 Hz |
| Platform H30 | 同一驱动，USB ID `5B0B029000`，`ttyACM1`，460800 baud | `/pus6/imu_platform/data` | 18,995，199.94 Hz |
| 六轴状态 | `pus6_state_estimation/read_only_feedback`，`ttyUSB0`，921600 baud，E0 已安装的 10 Hz 全状态扫描 | `/pus6/joint_feedback/timed` | 950 批，10.00 Hz，全部 `SOURCE_HARDWARE` |
| Shadow | `pus6_abe_shadow/shadow`，共用回调和查询戳 | `/pus6/abe_shadow/state` | 50 Hz 同时计算 A/B/E |

实录均在 `ROS_DOMAIN_ID=77` 和本机发现范围下运行。三个输入的实测 QoS 为 Best Effort / Volatile。H30 用 `O_RDONLY` 打开端口，设置主机串口参数后读取设备主动推送帧。编码器路径单独使用 `read_only`，写调度 0 Hz、自动配置关闭、J7 Servo 关闭。全程 UART 仅发出 **6,300 个 0x30 全状态读取请求**，重试、超时、协议和寄存器写入均为 0。驱动正常关闭后它和两路 H30 均退出，串口释放。这里的 0x30 是串口上的读请求。

原 Force Mode 3 入口在启动后会将保持力交接给电机并切换模式，因而本次未使用。只读反馈消息的历史 `force_mode_confirmed` 字段也不作为物理模式证据。本轮从未启动主动稳定、发送电机控制命令或切换模式。A 为 V5.1，B 为端点位姿候选，E 为运动加权对照，算法源与原 Force 链路均保留。新的记录字段只用于保存 IMU frame ID、编码器 ROS header、扫描起止及原回传位置。

[启动命令](README.md) · [实际 DDS 图](../../results/dual_imu_6pus_state_estimation/abe_static_readonly_20261204_141127/ros_topics.txt) · [驱动读写审计](../../results/dual_imu_6pus_state_estimation/abe_static_readonly_20261204_141127/driver/driver_report.json) · [执行环境](../../results/dual_imu_6pus_state_estimation/abe_static_readonly_20261204_141127/environment.txt)

## 时间戳与数据有效性

- **H30。** 驱动在串口读出、解析后调用 ROS `now()` 填 `Imu.header.stamp`。A/B/E 用回调的 ROS 时间减 Header，再从本机回调 CLOCK_MONOTONIC 时间扣除相同差值。该值把驱动主机的发布时刻映射到估计器单调时钟。H30 parser 读到帧 `tid`，ROS 消息没有发布该字段或独立的设备采样时间。Base/Platform 的发布到回调年龄 P95 为 **2.19/2.96 ms**。
- **编码器。** 驱动按 ID1 到 ID6 顺序读取。每个 `per_axis_rx_done_monotonic_ns` 在对应状态响应读取返回后取得。扫描起止、逐轴返回和 Shadow 回调在同一主机 CLOCK_MONOTONIC 上，950 批均满足顺序关系。扫描跨度中位数 **13.71 ms**，P95 **14.48 ms**。扫描结束到回调 P95 **2.38 ms**。批次 ROS header 是驱动发布时刻。未取得六轴设备采样戳。
- **跨传感器对应。** 每轴回传时刻与最近一条映射后的 H30 主机发布时刻，绝对差 P95 在 Base 各轴 **2.51–2.85 ms**、Platform 各轴 **2.30–2.88 ms**。此比较用于检查主机时间覆盖，无法测量两端设备时钟或真实采样相位。
- **状态时效。** 静态统计中惯性后验年龄 P95 **3.81 ms**，FK 锚点年龄 P95 **98.14 ms**，最老轴在查询处 P95 **112.80 ms**。这是 200 Hz IMU、10 Hz 编码器和 50 Hz 查询共存的结果。查询数反映 Shadow 输出周期。
- **共同掩码。** 23 个查询全部为三分支同步失效，其中 10 个在启动等待 FK，13 个在三个瞬时时序窗口。约 61.54 s 的一个 Base IMU 包从 Header 到接收耗时 **25.29 ms**，越过 25 ms 有效窗。950 批编码器序号连续，故障码全零。两端陀螺静态角速率范数 P95 **0.165/0.206°/s**，六轴反馈峰峰值为 **[0, 3, 0, 1, 1, 1] 步**。

[原始消息与配对状态](../../results/dual_imu_6pus_state_estimation/abe_static_readonly_20261204_141127/run/) · [时序与差值统计 JSON](../../results/dual_imu_6pus_state_estimation/abe_static_readonly_20261204_141127/static/static_summary.json) · [失效查询与比力权重](../../results/dual_imu_6pus_state_estimation/abe_static_readonly_20261204_141127/query_diagnostics.json)

## 静态漂移、速度与协方差

三个分支以本统计窗首 5 秒的同分支均值为参考。首末变化比较同一窗的前后各 5 秒；分轴趋势用逐秒中位数拟合。

| 分支 | 相对姿态波动 P95 | 相对平移波动 P95 | 速度 RMS | 相对姿态首末变化 | 相对平移首末变化 |
| --- | ---: | ---: | ---: | ---: | ---: |
| A | 0.03722° | 0.12245 mm | 0.57185 mm/s | 0.00503° | 0.00801 mm |
| B | 0.03721° | 0.12247 mm | 0.57190 mm/s | 0.00503° | 0.00801 mm |
| E | 0.03721° | 0.12247 mm | 0.57190 mm/s | 0.00503° | 0.00801 mm |

以 B 为例，速度分轴标准差 **[0.356, 0.438, 0.091] mm/s**，速度长期平均 **[−0.0012, +0.0155, −0.0025] mm/s**。Base 系相对旋转的 z 切向趋势约 **−0.00648°/min**，组合世界系旋转对应趋势 **−0.02176°/min**，涉及原生 Base 姿态参考。相对平移 X/Y/Z 趋势 **[0.00039, 0.00280, 0.00024] mm/min**。这些量均为估计输出的重复稳定性，记录缺少独立绝对位姿或速度真值。

三分支的有效后验协方差最小特征值约 **2.78×10⁻¹⁰**，固定关节误差标准差首末均为每轴 1 步。静态窗 B 的 FK 位置创新分轴 RMS 为 **[0.050, 0.064, 0.009] mm**，小转角三分量为 **[0.014, 0.013, 0.083]°**，共 894 个独立锚点更新。位置后验标准差 P50 约 **[0.484, 0.484, 0.464] mm**，姿态约 **[0.110, 0.110, 0.259]°**。协方差可用且数值稳定；无法用短时静态波动校准其对真实物理误差的覆盖率。

**本次实录验证了真实数据闭环到只读估计的接线和静态稳定性，分不出 A/B/E 的性能排名。** E 在全部 4,727 个共同有效查询上均使用基础比力权重 0.35，B 和 E 输出几乎重合。编码器仅少数档位变化，二次端点的信息增量很小。此前冻结的 B 主候选和 E 并行对照分工继续适用。

[自动摘要](STATIC_METRICS.md) · [静态分轴 CSV](../../results/dual_imu_6pus_state_estimation/abe_static_readonly_20261204_141127/static/static_metrics.csv) · [姿态、平移与速度图](../../results/dual_imu_6pus_state_estimation/abe_static_readonly_20261204_141127/static/static_drift.png) · [协方差与年龄图](../../results/dual_imu_6pus_state_estimation/abe_static_readonly_20261204_141127/static/static_covariance_and_age.png) · [创新与配对一致性](../../results/dual_imu_6pus_state_estimation/abe_static_readonly_20261204_141127/paired_analysis/)

## 下一步

在下一次已获授权的只读运动记录中，安排可重复的低速与换向轨迹，让 B 的二次端点和 E 的比力权重实际进入不同分支，再用同一原始事件评价。关注编码器顺次扫描产生的龄差、换向速度 P95 和两端时钟相位；若仍使用当前 E0 的 10 Hz 编码器，保留它作为独立只读基准。若要辨识设备级同步，应先确认现有 H30 帧序号和下位机是否可以提供可追溯的设备采样戳。本次 95 秒台架结果仅支持当前静态工作点与当前反馈频率。
