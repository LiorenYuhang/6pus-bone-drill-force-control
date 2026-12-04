# 双 IMU + 6PUS 动态实验

**有效基准为两路 IMU 各 200 Hz、完整六轴原生力控/反馈 50 Hz。** 用户已确认原“60 Hz”为记忆误差，以本工程原生代码为准。E0-Pilot-01 的 10 Hz 仅是当时只读采集配置。不要为追求 60 Hz 修改原生周期、PID、UART 或保护参数。

**最新真机结果（2026-11-27）：B-X/B-Y/B-Z 各 60 秒轨迹全部执行；最终静止保持超时，M1 整体未通过。** 本次 Parent 最大发布间隔 45.789 ms，无 stale IMU；未重启或执行 M2。报告见 [M1 回归结果](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/agent_docs/stages/dual_imu_6pus_state_estimation/dynamic_experiments/M1_REGRESSION_REAL_RESULTS_20261127.md)。数据目录为 `/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/M1_regression_20261127_123150/`，最终汇总为其中 `regression_analysis_v2/`。

准备阶段记录保留如下。2026-11-26 已接入正式 Parent 并实际运行：M1-A 三轴完成，M1-B X 完成、Y 部分、Z 未执行；原生 Child IMU 过期保护退出后未重启。真实结果见 [M1_REAL_RESULTS_20261126.md](M1_REAL_RESULTS_20261126.md)，数据位于项目 results/dual_imu_6pus_state_estimation/M1_real_20261126_200236/。

## 文件与结果

- `timing_evidence.py`：真实历史 tracking 日志逐轴/整组/控制时序统计；`outputs/timing_v2/` 为本次结果。
- `trajectories.py`：M1–M5 离线轨迹、IK、逐轴位置/速度/加速度、行程、局部无量纲 Jacobian 预测。没有 ROS publisher、串口或运动功能。
- `collect_dynamic.py`：复用已有 Collector，读取两个 IMU 和 TimedJointFeedback，同时只读跟踪已有 Bridge 的 tracking.jsonl。
- `tracking_tail.py`：有界文件尾读，保留半行、检测截断/换文件、完整保存原始控制行和采集延迟。
- `analyze_dynamic.py`：复用基线逐轴对齐/FK/双 IMU 姿态，增加离线局部多项式速度/加速度和 SO(3) 角速度/角加速度；不积分加速度当位置真值。
- `analyze_m1_regression.py`：真实 B-X 修复前后对照、三方向稳态/全窗跟踪、P50/P95/P99 性能、事务缺口和最终保持条件分析；不访问硬件。
- `mock_dynamic.py`：隔离 DDS 软件验证，仅发布模拟传感数据，不发布命令或接触硬件。
- `read_state_once.py`：明确调用才执行的一次只读寄存器查询，复用现有白名单诊断接口，禁止非 0x31 命令。规划器和采集器不导入它。
- `M1_EXECUTION.md`：等待用户确认的完整参数、流程与数据量。
- `FINDINGS.md`：频率、时序、安全状态、同步及实现边界。
- `outputs/plans_measured_start_v2/`：**本次采用的计划**，起点来自当前只读查询；`plans_v1/` 只是此前名义 HOME 的离线计算，对比保留。

## 环境与复现

复用现有 ROS 2 Jazzy 和本工程已构建的消息/运动学/采集器，无接口变更，无需重建原生控制。代码源目录由脚本显式加入 import 路径。

```bash
cd /home/lyapunov/6pus_bone_drill_force_control_state_estimation
source /opt/ros/jazzy/setup.bash
source bone_ws/install/setup.bash
DYN="$PWD/agent_docs/stages/dual_imu_6pus_state_estimation/dynamic_experiments"
python3 -m pytest "$DYN/tests" -q -o cache_dir="$DYN/.pytest_cache"
# 仅离线预测；不读取设备、不 HOME；新输出目录必须不存在。
python3 "$DYN/trajectories.py" \
  --initial-snapshot "$DYN/outputs/current_readonly_snapshot.json" \
  --out "$DYN/outputs/plans_NEW"
# 已保存的真实 E0，10 Hz 数据需要显式放宽到 150 ms，不能用此窗口掩盖动态丢包。
python3 "$DYN/analyze_dynamic.py" \
  "$PWD/results/dual_imu_6pus_state_estimation/e0_20261126_140308_600495" \
  "$DYN/outputs/e0_analysis_NEW" --max-age-ms 150
```

默认动态对齐上限 50 ms，使用每轴原始 RX 和 ROS 可用时间。分析默认离线双侧插值，**非因果**；原始逐轴事件/扫描中心/200 Hz 因果 ZOH 和非因果插值继续由基线 `SixAxisAsynchronousAligner` 提供。不要从重复保持的 FK 差分中声称获得独立速度测量。

## 动态采集启动（仅订阅，不启动任何控制）

先由后续获批的**唯一**控制进程确定专属输出目录，将其实际 Bridge `tracking.jsonl` 绝对路径填入 `CONTROL_TRACKING`。现有 Mode3 **没有任务参考 ROS 话题**，且有意不发布代表 0x29 的 `/pus6/joint_command/timed`；因此只靠三路话题不足以取得目标轨迹/控制周期。这里只读既有异步日志，不修改 Parent/UART Child/Bridge，不打开其 IPC socket。

```bash
# 在已 source 的终端；此命令本身不会启动 IMU、电机或运动。
# CONTROL_TRACKING 必须是本次实验唯一的新控制输出路径，不可指向旧实验。
CONTROL_TRACKING=/absolute/path/to/approved_control_run/tracking.jsonl
python3 "$DYN/collect_dynamic.py" --ros-args \
  -p experiment:=M1_x_initial -p duration_s:=70.0 \
  -p data_source:=hardware \
  -p output_root:="$DYN/outputs/recordings" \
  -p tracking_path:="$CONTROL_TRACKING" -p tracking_from_start:=true
```

上例路径是**操作者替换占位符**，不是当前存在的控制入口。本轮不提供任何真实运动启动命令。采集先启动，控制后启动，结束运动后再停止采集；每条流都有自己的局部 sequence、回调 monotonic、wall、ROS header；控制文件另保留原始 cycle/TX/RX/reference 时间和 sequence，尾读的本地接收时间只表示文件可见时刻。原始 gyro-only/accel-only 均保存，不用上一帧填补。原采集器有界异步队列继续承担写盘；尾读每次最多 256 KiB，行缓冲上限 4 MB，缺行/异常计入 summary。

`tracking_from_start:=true` 仅用于本次新建的专属文件，防止尾读建立时跳过前几帧。默认 false 只接收订阅建立后新增行，适用于接入已有流，但会明确舍弃旧行；不能把旧文件从头读的数据当成新实验。每次记录自动创建新目录，保持源控制日志不变。`dynamic_recording_complete` 要求三路传感器和控制 tracking 同时存在且无转换/队列异常；不保证驱动硬件写次数，采集器本身硬件写入为 0。

## 验证结果

- 6 项针对性测试通过，含已知 Z 轨迹导数、名义工作空间拒绝、60 Hz 时间语义、半行读取/截断、已知平移和旋转导数/缺失分段。
- 隔离 ROS_DOMAIN_ID=231 的 200/200/50 Hz Mock：6 s 收到 Base 1202、Platform 1201、六轴 300、tracking 299；异步写入全部一致，队列丢失 0，dynamic_recording_complete=true，返回 0。tracking 少首行来自默认“从尾开始”策略；正式新会话使用上面的 from_start=true，完整源文件也保留在 Mock 输出内。
- 另做 200/200/60 Hz 兼容测试：1205、1204、361、358 条；返回 0。它只是软件容量验证，不是实测电机频率。
- 原 E0（输入只读、明确 150 ms 适配）12005 个 Base 时间点：11977 个有效 FK、11952 个有效平移加速度估计。此为静态历史数据软件验证，不能证明动态精度。
- 所有 38 组候选的名义几何行程与拟定速度/加速度预算通过；M1、M3 和高频关键构型另用 1 ms 网格核对，结果在 `outputs/dense_prediction_check.json`。
- 第一次 Mock 因模拟程序 JSON 编码 numpy int32 失败，修复为 Python int 后通过；失败记录保留在 mock_60hz_v1，不当成成功结果。

## 本次正式接入与运行结果

`m1_native.py` 通过原生 Parent 新增的可选 plan_factory 接入 M1Plan；没有绕过 Parent 或直接下发 CSV。PID/UART/保护参数保留。`analyze_m1_run.py` 按执行编号分离原始事件并复用离线基线，输出图和 CSV；`--suffix _new` 可重复分析而不覆盖既有结果。

历史 2026-11-26 会话在 B-Y 触发既有 100 ms 过期保护，B-Z 未执行；2026-11-27 回归则在三方向执行完后的 final_hold 超时。两次均已退出 Mode3/关闭串口，不应自动重启或混淆故障原因。完整边界和后续处理分别见对应日期报告。
