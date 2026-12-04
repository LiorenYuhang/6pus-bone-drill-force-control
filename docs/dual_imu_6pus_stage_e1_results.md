# Stage E1 实时链路修复与真机结果

日期：2026-11-28。分支：`research/dual-imu-6pus-state-estimation`。

**本次已执行一次真机实验，但未完成25秒扰动和最终收尾。** 原84 ms长帧与IMU过期未复现；新出现的Child→Bridge报文容量问题导致安全停止。该容量问题已在停机后修复并完成软件回归，按“不自动重试硬件”的要求没有再次启动真机。

## 本次修改

保留Stage E控制器、原生姿态分支、XYZ前馈/PD、姿态优先、IK前共同任务空间推进和原有速度/加速度/行程约束。没有修改PID、UART协议、100 ms IMU保护、机械保护或标定文件。

1. 协调求解保留解析雅可比，增加8 ms工程计算预算；预算达到时仅可采用**本周期已通过精确IK及原约束的候选位姿**。无可行候选则报错退出，不重新标记旧参考时间。此预算不能中断操作系统调度或正在执行的C函数，不是硬实时保证。
2. 直接使用协调器已接受并计算过IK的任务位姿，移除Parent里重复的参考FK求解。反馈实际FK仍独立计算和记录。
3. 原增量平移参考的矩阵指数改为等价闭式表达，测试与原表达在0～100秒范围一致至约1e-14；控制参数不变。
4. 六轴0.12秒因果二次拟合仅在逐轴RX集合更新后重新计算，查询时继续更新数据年龄。只选取RX≤查询时间的样本，超过原150 ms状态有效期仍返回不可用，不用未来数据补齐。
5. 观测器和IMU仍200 Hz；控制ROS报文省去控制器未使用的协方差矩阵，完整矩阵继续保存于`estimator_state.jsonl`。操作者提示的tracking解析移至独立只读进程，避免与Parent争用GIL。
6. Parent采用可选绝对50 Hz周期调度；原入口默认行为保留。
7. Child分别记录最新监测姿态`latest_imu`和参考生成时的原始`imu`时间。**原有参考输入100 ms检查仍执行**，最新传感器时间不能“挽救”过期参考。Child内环只做关节PID，姿态控制仍由Parent完成。

## 真机实测

数据：`results/dual_imu_6pus_state_estimation/Stage_E1_real_20261128_01/`。

| 指标 | 上轮Stage E | 本轮E1 |
|---|---:|---:|
| Parent参考计算最大值 | 84.359 ms | **14.780 ms** |
| Parent参考计算P50/P95/P99 | 12.183/27.693/45.521 ms | **2.340/7.741/11.857 ms** |
| Parent总工作最大值 | 85.980 ms | **16.683 ms** |
| Parent实际周期频率 | 45.462 Hz | **49.999 Hz** |
| Parent工作超过20 ms次数 | 144 | **0/578** |
| Child实际频率 | 49.999 Hz | **50.000 Hz** |
| Child参考输入IMU最大年龄：Base/Platform | 故障时99.492/102.258 ms | **29.530/33.437 ms** |

本轮Parent发布间隔P50/P95/P99/最大为19.999/22.568/26.704/30.617 ms；>20 ms为287次，>40和>100 ms均为0。周期开始时钟和发布时钟应分开：计算耗时满足本次20 ms周期预算，发布仍有抖动，不能宣称无抖动硬实时或所有派发时序约束均已验证。

两路IMU实测200.366/200.321 Hz，保存2609/2608条；ROS六轴反馈50.178 Hz，保存555条。Child完成558个PID周期。姿态基线保存400帧，约7.981秒；六自由度窗口仅约2.121秒，含XYZ渐入，未覆盖完整人工XYZ、三轴旋转和组合扰动。

| 短时六自由度窗口指标 | X/Roll | Y/Pitch | Z/Yaw |
|---|---:|---:|---:|
| 实际FK相对位置跟踪RMS，mm | 0.274 | 0.260 | 0.115 |
| 实际FK姿态跟踪RMS，° | 0.060 | 0.048 | 0.332 |
| 实际相对XYZ峰峰值，mm | 1.381 | 1.330 | 0.238 |
| Base IMU旋转向量RMS，° | 0.013 | 0.011 | 0.005 |
| Platform IMU旋转向量RMS，° | 0.067 | 0.040 | 0.320 |

本窗口基座姿态激励很小，Platform特别是Yaw响应大于Base，**不能认定姿态稳定效果改善**。XYZ相对位移与基座有限频带估计有响应，但有限频带世界误差是模型内推断，不是独立位置真值，不能据此证明真实世界XYZ扰动衰减。未完成25秒及runout/final_hold真机验证。

![实际六自由度跟踪](../results/dual_imu_6pus_state_estimation/Stage_E1_analysis_20261128_01_v2/tracking.png)

![实际实时性与输入年龄](../results/dual_imu_6pus_state_estimation/Stage_E1_analysis_20261128_01_v2/realtime.png)

## 新停止原因及停机后修复

故障为`child_exception: OSError: [Errno 90] Message too long`，时间194111166751577 ns。Child已完成控制及UART执行，在向Feedback Bridge发送完整motion包时失败。本轮新增监测及诊断字段扩大了反馈报文，这是本轮软件改动引入的问题，不应归因为IMU或电机故障。

本机现有socket的实际SO_SNDBUF为16384字节；软件`PACKET_MAX`也为16384，但实测单报文16352字节可发送，16353字节即被内核拒绝。利用原生`_packet()`、故障快照最后motion和最近记录温度重建的报文为**16379字节**，复现相同Errno 90；该长度通过了原软件上限，却超过socket实际容量。

修复没有扩大socket缓冲区或协议上限：完整Parent诊断保存到异步`control/parent_reference_details.jsonl`，通过`command_seq`关联；控制IPC仅保留时间、新鲜度、模式、参考导数与必要协调字段。PID、六轴原始反馈、力、电流、温度、故障及UART记录仍保留。相同重建报文精简后为**7349字节**，可正常通过原有socket。

原生退出成功：六轴均Mode0，锚定及连续观测全部确认，`MODE0_ANCHORED_OBSERVED`，串口关闭。实际寄存器写入**3366次**，无HOME、无自动硬件重试。

Parent随后报告六轴因果状态不可用，是Child停止反馈后的后续现象。本轮未伪造新RX时间，也未用未来数据将停止的数据源标记成连续有效。

## 软件验证与证据边界

- 相关测试：**35项通过，0失败，6.95秒**。之后扩展报文语料以包含故障快照最后一帧，该容量测试单独再次通过（0.52秒）。包含闭式表达等价性、缓存因果性、过期/未来IMU、优化约束以及真实报文socket回放。
- Stage D真实请求回放：1623条，完成。Roll/Pitch/Yaw参考偏差RMS约0.582/0.485/0.080°，保留Stage E效果。计算P99为7.242 ms，最大仍为59.028 ms；该离线整日志运行有长尾，未对其全部内部耗时作确定归因，不能用其宣称最坏时延有硬上界。
- 完整ROS链Mock包含两路200 Hz软件IMU、原生三进程、50 Hz反馈、观测器与采集器。
- 第一次Mock给固定编码器FakeBus施加合成姿态输入，终点误差2.03 steps，原2 steps保持条件正确使其超时；未放宽条件。FakeBus不具备动态执行器响应，不能把它当闭环机构模型。
- 第二次采用与固定FakeBus一致的静态输入，463个PID周期，正常完成收尾与4.080秒final_hold。
- **IPC修复后的最新Mock**：462个PID周期，runout 0.160秒、final_hold 4.060秒且settled=true；Mode0及串口关闭确认。Parent参考计算最大19.101 ms。完整诊断463条，覆盖全部462条tracking对应参考，无异步记录丢失。
- 所有软件测试、回放和Mock：`hardware_write_count=0`。IPC修复后的代码**未再次真机验证**。

真实原始tracking为556条；最后未送达Bridge的周期557可从故障快照恢复原始反馈，分析器据此离线计算FK并明确标记，派生统计共557条。UART周期3仍无tracking记录，未用插值冒充这一条真实记录；原始UART与性能日志保留。队列dropped=0不等于端到端绝无遗漏。

## 代码、数据与命令

新代码：`agent_docs/stages/dual_imu_6pus_state_estimation/stage_e1/`中的`adapter.py`、`optimizations.py`、`estimator.py`、`operator_prompts.py`、`run_stage_e1.py`、`mock_imus.py`、`mock_chain.py`、`replay_e1.py`、`analyze_e1.py`、`test_e1.py`。

新增正式辅助模块：`bone_ws/src/pus6_force_control/pus6_force_control/reference_diagnostics.py`；新增启动脚本：`bone_ws/scripts/run_stage_e1.sh`。

最小适配涉及Stage D `run_real.py`、Stage E `reference.py`及`run_stage_e.py`，以及原生`mode3_process_runtime.py`和`mode3_process_child.py`的可选调度、诊断和时间检查。PID运算未改。旧入口默认不启用E1紧凑报文和绝对周期选项。

主要输出：

- `Stage_E1_real_20261128_01/`：本次原始硬件数据、UART、启动/退出及性能记录。
- `Stage_E1_analysis_20261128_01_v2/`：summary.json、timeline.csv、timing.csv、tracking.png、imu_fk_response.png、imu_raw_response.png、realtime.png。
- `Stage_E1_analysis_20261128_01/ipc_reproduction.json`：报文容量复现结果。
- `Stage_E1_replay_20261128_01/`：真实请求回放CSV/JSON及图表。
- `Stage_E1_mock_20261128_03/`：IPC修复后的完整Mock与异步Parent诊断。

沿用现有ROS环境，无新增依赖或消息类型，不需要重新构建工作空间。软件命令应先加载ROS、工作空间及启动脚本中的同一源码PYTHONPATH，再运行：

```bash
python3 -m pytest -q agent_docs/stages/dual_imu_6pus_state_estimation/stage_e1/test_e1.py
ROS_DOMAIN_ID=224 python3 agent_docs/stages/dual_imu_6pus_state_estimation/stage_e1/mock_chain.py \
  --out results/dual_imu_6pus_state_estimation/Stage_E1_mock_new
python3 agent_docs/stages/dual_imu_6pus_state_estimation/stage_e1/analyze_e1.py \
  --session results/dual_imu_6pus_state_estimation/Stage_E1_real_20261128_01 \
  --out results/dual_imu_6pus_state_estimation/Stage_E1_analysis_new
```

下一次单次真机验证入口如下；**本轮未执行此重试命令**：

```bash
cd /home/lyapunov/6pus_bone_drill_force_control_state_estimation
bash bone_ws/scripts/run_stage_e1.sh --hardware \
  --out "$PWD/results/dual_imu_6pus_state_estimation/Stage_E1_real_20261128_02" \
  --duration 25 --baseline-seconds 8
```

下一步先完成这次尚缺的25秒扰动、协调收尾和原生保持退出，继续同时检查计算时间、发布间隔和两类IMU年龄。完成真实组合扰动数据后再判断XYZ及姿态稳定效果，不依据短窗口指标调PID或标定。历史结果未覆盖，未commit、未push。
