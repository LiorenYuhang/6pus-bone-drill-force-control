# A08.2 真机 Force 周期同步 Shadow

**本轮完成了候选接入、只读环境核查和软件验证。真机 Force 采集停在原 Real‑1 现场安全确认边界。**

## NUC13 本轮状态

主机 `lyapunov-NUC13ANKi5`。ROS 2 Jazzy，DDS Domain 0，Fast DDS，SUBNET 发现范围。原 Stage Real‑0 只读预检 7 项通过，失败 0、警告 0。三个 USB 串口在本机可见且空闲。本轮检查时，两路 H30、六轴反馈和 CCSV Shadow 话题均无发布者，也没有正在运行的 Force 控制进程。软件预检没有打开串口，也无法核实机械行程居中与急停就绪。

候选复用 Real‑1 Step 1 实机启动，保留实机授权和交互式确认。原流程通过检查并获得现场确认后，才会跨过 Mode 0 进入 Mode 3 并启用保持力。按本轮要求，未代填现场确认、未启动该物理控制流程。新的真实 Force 周期日志、OFF/ON/OFF 实测、Force 评分 CSV 和对应曲线因此未生成。历史 A08.1 日志只用于离线复核。[只读预检](../results/dual_imu_6pus_state_estimation/ccsv_a082_readiness_20261203_001228_hr8BvC/read_only_preflight.json) · [DDS 图](../results/dual_imu_6pus_state_estimation/ccsv_a082_readiness_20261203_001228_hr8BvC/ros_graph.json) · [原物理确认](../agent_docs/stages/dual_imu_6pus_state_estimation/stage_real1/run_real1_step1.py#L129)

## 接入与计量

候选适配器只包裹原 UART Child 的 `JointPositionServoCore.cycle()`。周期入口取主机单调时刻，并读取同主机共享槽中已提交的一份 DDS 快照。原周期函数以相同参数执行，返回原结果。DDS 订阅和六轴输入观测继续使用独立 A08.1 观察器。控制周期内没有 ROS 回调、等包、文件写入或控制量修改。异步日志记录 CCSV 旁路字段，占用自己的轻量队列。旧的 Force、A08、A08.1 和 CCSV 算法文件保持原样。

- `force/control/a082_force_cycles.jsonl` 保存 Force 周期序号、周期入口时间、原周期入口时间、包裹函数执行结束时间、最近一次 PID 六轴反馈接收时间，以及本周期读到的完整 Shadow 快照、状态龄和有效性。原快照含姿态、平移、角速度、平移速度、公开权重，保留两路 IMU 时间和六轴闭链来源时间。
- 入口计量与原 `child_perf_cycles.jsonl` 按周期序号、原周期入口戳核对。周期执行耗时从包裹入口量到准备好异步日志之前，周期间隔用相邻实际入口计算。OFF 两段也使用同一计时路径。
- 仅接收提交时刻不晚于周期入口的快照。共享槽在写入中、没有快照或新快照在周期入口之后才提交时，均记录具体原因。有效性沿用原 25 ms IMU 与 150 ms 编码器规则。评分仍要求同一上一批编码器锚点、严格早于目标轴接收时刻，并在三种算法上使用同一观察值和有效轴集合。
- `analyze_a082.py` 报告实收频率、周期工作耗时、抖动、连续无效周期、状态龄分位数和覆盖率。独立观察器按自身 50 Hz 周期单列，同时核查在真实 Force 入口时点，两路记录是否指向同一快照。只画实际记录，不用计划时间补点。

## 原启动流程内的静止测量

候选使用原 5 秒基线和 30 秒观察配置，等原基线过渡后测量。默认安排 OFF 至少 4 秒、Shadow 预热 4 秒、ON 12 秒、关闭 Shadow 后 OFF 至少 4 秒。仅对 `stabilize` 内记录进行对照，启动和退出过渡不纳入比较。先停 Shadow，Force 按 Real‑1 原有无 HOME 收尾，并记录 Mode 0 确认。未改原运行时长上限。

现场授权和确认具备时，使用已有 Real‑1 授权方式启动候选。保留控制器终端里的原物理确认，候选提示全程静止。

```bash
cd /home/lyapunov/6pus_bone_drill_force_control_state_estimation
bone_ws/scripts/start_ccsv_a082_force_shadow.sh \
  --operator-ack CONFIRM_REAL1_STEP1_SHADOW_NO_HOME \
  --out "results/dual_imu_6pus_state_estimation/ccsv_a082_live_$(date +%Y%m%d_%H%M%S)"
```

以新目录复算已完成的 A08.2 采集。

```bash
PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 python3 \
  agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online_v2_2_a082/analyze_a082.py \
  /本次新采集目录 --out /本次新采集目录/reanalysis
```

分析输出为 `summary.json`、`force_off_on_off.csv`、`paired_force_cycle_start.csv`、`paired_independent_50hz.csv`、`force_timing_and_age.png`、`paired_rmse.png`。已有运行原样留存。

## 新增文件

| 文件 | 用途 |
|---|---|
| `bone_ws/scripts/start_ccsv_a082_force_shadow.sh` | 使用现有 ROS 环境的入口 |
| `run_a082.py`、`force_entry.py` | 安排 OFF/ON/OFF，保留 Real‑1 物理确认和原控制流程 |
| `a082_slot.py`、`capture_a082.py`、`overlay/pus6_force_control/{__init__,mode3_process_child}.py` | 共享槽、原数据观察器转发和实际周期入口适配 |
| `analyze_a082.py`、`check_graph.py`、`test_a082.py` | 评分、DDS 检查和定向回归 |
| 本报告 | 执行结果、证据边界和复现入口 |

除入口脚本和报告外，上述文件均位于 `agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online_v2_2_a082/`。

## 已取得的证据与结论

10 项定向软件检查通过，包括共享槽时序、未完成提交拒绝、原 Force 子进程入口的加载路径、原调用参数与返回结果保留、OFF/ON/OFF 窗选择及逐轴因果评分回归。本轮没有打开物理串口，硬件写入为 0。[定向回归结果](../results/dual_imu_6pus_state_estimation/ccsv_a082_readiness_20261203_001228_hr8BvC/targeted_tests.log)

重算前一轮真实硬件 **10 Hz** 反馈的 A08.1 原始数据，独立 50 Hz 仍有 2,998 / 3,000 个有效周期及 3,600 个共同因果预测轴。三种方法 RMSE 仍为 13.310 / 12.287 / 10.938 µm。其分轴、MAE、Bias 和 P95 在存档里可复查。该收益对应 A08.1 静止姿态和独立观察时钟。A08.2 的真实 Force 50 Hz 消费可用性、实际预测收益和 Shadow 开关影响均未测得，当前证据不足以推进真实动态验证或主动补偿。[历史数据复算](../results/dual_imu_6pus_state_estimation/ccsv_a082_readiness_20261203_001228_hr8BvC/historical_A081_recheck/summary.json)
