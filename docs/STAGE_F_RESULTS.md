# Stage F 随机六自由度扰动真机结果

日期：2026-11-28。数据批次：[Stage_F_20261128_183914](../results/dual_imu_6pus_state_estimation/Stage_F_20261128_183914/experiment_index.json)。

**F1 完整通过；F2 在六自由度窗口运行约22.14秒后因协调参考约束无可行解退出；F3 未执行。两次运行均确认六轴 Mode0、锚定、终态观察及串口关闭。没有自动重试，没有为了完成三组而放宽约束。**

操作者在开始前明确修正为“正常随机扰动”，不采用4秒往返的固定节奏。因此原计划0.25/0.5/1.0 Hz只保留为最初设计信息，不能充当实际扰动频率。当前交付是两组真实随机输入结果及第三组未执行记录，不是完整三频率验证。

## 1. 实际执行与安全终态

直接使用 `bone_ws/scripts/run_stage_e1.sh --hardware --duration 25 --baseline-seconds 8`，没有开发新控制器，没有生成电机主动扰动。真实电机写入用于原有主动补偿及启动/退出流程。

| 项目 | F1 | F2 | F3 |
|---|---:|---:|---|
| 静态姿态基线 | 约8秒 | 约8秒 | 未执行 |
| 已记录六自由度窗口 | 25.00秒，1251帧 | 22.14秒，1108帧 | 未执行 |
| 原生PID周期数 | 2360 | 1560 | 无 |
| 原生终态 | `motion_complete` | `fault` | 无运行 |
| final_hold | 12.76秒后通过 | 未进入 | 无 |
| 六轴最终Mode0/锚定/串口关闭 | 全部确认 | 全部确认 | 无连接 |
| 实验硬件寄存器写入 | 14172 | 9378 | 0 |

两组总硬件寄存器写入 **23550** 次；之后的离线分析写入为0。没有HOME，没有改软件零位，没有重试硬件。F1、F2的PID配置、保持配置及双IMU标定内容，与Stage E1第二轮保存的配置逐项相等。UART、保护阈值和实时控制源码未修改。

F1在保持后8.681–12.741秒连续满足全部判据，独立逐帧复算得到 **4.060秒**，最后各轴电流均为0。原有4秒连续保持和20秒超时均保留。一次通过不代表此前保持超时问题已由软件修复；本轮控制器没有作相应修改。

E1保留1秒XYZ接入和提前3秒停止提示：25秒是六自由度控制窗口，提示后的计划手持区间约为21秒。频谱分析固定采用稳定阶段时间 **9–30秒** 与实际有效记录的交集；中断组不随故障时间任意向前裁去3秒。完整RMS仍使用全部六自由度窗口，没有删除异常末段或移动时间轴降低误差。

## 2. 双IMU姿态响应

两端四元数按固定标定映射到同一初始世界表达，使用旋转增量的SO(3)旋转向量分量。RMS相对初始参考计算；衰减率为 `100 × (1 − Platform RMS / Base RMS)`。它是同一次有控制输入/输出的描述，不是匹配的开环/闭环对照实验。

| 组别 | 轴 | Base RMS（°） | Platform RMS（°） | RMS衰减 |
|---|---|---:|---:|---:|
| F1 | Roll | 0.898 | 0.452 | 49.6% |
| F1 | Pitch | 0.856 | 0.293 | 65.8% |
| F1 | Yaw | 0.971 | 0.601 | 38.1% |
| F2，中断前 | Roll | 8.785 | 2.984 | 66.0% |
| F2，中断前 | Pitch | 1.883 | 0.824 | 56.2% |
| F2，中断前 | Yaw | 2.551 | 0.668 | 73.8% |

实测姿态RMS有衰减，但F2基座Roll RMS约为F1的9.8倍，幅度并不相近。不能把两组差别解释成单纯频率效应，也不能用中断前统计证明F2完整通过。

F1静态基线仍有Platform姿态变化，Yaw RMS约0.368°，Base对应约0.008°；FK世界姿态Yaw RMS约0.279°。这部分不能归为明显的外部基座扰动，本轮未进一步辨识其物理或估计来源。

## 3. XYZ响应与真实跟踪

XYZ没有独立视觉/位移真值。为比较补偿，使用相同有限频带基座估计计算：

- 假设机构保持启用时相对构型的被动点扰动：`p_B + R_WB p_BP_enable − p_world_target`。
- 实际编码器FK对应的模型世界残差：`p_B + R_WB p_BP_actual − p_world_target`。

后者使用实际六轴反馈，不以期望轨迹代替实际运动；但两者共享IMU平移模型，**不属于独立世界位置测量**。状态仍明确标记 `world_translation_valid=false`。

| 组别 | XYZ被动点预测RMS（mm） | XYZ实际FK模型残差RMS（mm） | XYZ模型RMS变化 |
|---|---|---|---|
| F1 | 4.204 / 4.437 / 1.740 | 2.727 / 4.773 / 1.941 | 减少35.1% / 增加7.6% / 增加11.5% |
| F2，中断前 | 6.577 / 15.959 / 6.895 | 5.559 / 18.024 / 9.363 | 减少15.5% / 增加12.9% / 增加35.8% |

因此本轮不能宣称XYZ全部改善，更不能宣称已获得六自由度全频段稳定精度。

实际FK相对**已经协调约束的下发参考**的跟踪误差：

| 组别 | XYZ RMS（mm） | 姿态SO(3)误差RMS（°） | 最大关节误差 |
|---|---|---|---:|
| F1 | 0.857 / 1.842 / 0.403 | 0.304 / 0.225 / 0.567 | 69.04 steps，1.726 mm |
| F2 | 0.583 / 0.944 / 0.403 | 0.659 / 0.401 / 0.494 | 74.04 steps，1.851 mm |

![F1响应](../results/dual_imu_6pus_state_estimation/Stage_F_20261128_183914/comparison_v2/F1_response.png)

## 4. 实测频谱与表观幅相

Base原始陀螺按现有标定映射到B系，用不规则主机接收时间进行Lomb–Scargle频谱分析，未假设固定200Hz时间间隔。在0.1–2.5Hz分析带内，三轴功率和的峰值为：

- F1：**0.286 Hz**；三轴分别约0.286/1.715/0.286 Hz。
- F2：**0.143 Hz**；三轴分别约0.143/0.191/0.143 Hz。
- F3：未采集，1Hz较快扰动能力未验证。

这说明实际输入没有形成原定频率顺序。主峰也不是把随机扰动压缩成单一频率的充分依据。

姿态位移频谱及相同频率正余弦拟合得到以下**表观**量：

| 组别 | 轴 | 输入姿态峰值频率（Hz） | 幅值比Platform/Base | 相位：输出−输入（°） |
|---|---|---:|---:|---:|
| F1 | Roll | 0.143 | 0.118 | +87.7 |
| F1 | Pitch | 0.286 | 0.447 | +68.2 |
| F1 | Yaw | 0.190 | 2.366 | +94.8 |
| F2 | Roll | 0.143 | 0.543 | +89.1 |
| F2 | Pitch | 0.143 | 0.262 | +83.7 |
| F2 | Yaw | 0.143 | 0.887 | +112.1 |

完整XYZ及姿态幅相比保存在CSV中，保留了大于1的结果。F1 Yaw的某一频率表观幅值放大与全窗口RMS下降并不矛盾，二者使用的统计量和窗口不同。记录只有约21秒提示区间，低频处仅约3–6个等效周期，输入又相关且非平稳，不能将这些点当成独立辨识的SISO传递函数或正式带宽结论。正相位是表观超前；CSV内由主值相位换算的带符号等效时间不是纯控制延迟，也不是预测能力证据。

![Base陀螺频谱](../results/dual_imu_6pus_state_estimation/Stage_F_20261128_183914/comparison_v2/base_gyro_spectra.png)

[六方向表观幅频图](../results/dual_imu_6pus_state_estimation/Stage_F_20261128_183914/comparison_v2/frequency_response.png) · [相位图](../results/dual_imu_6pus_state_estimation/Stage_F_20261128_183914/comparison_v2/phase_response.png) · [F1频谱](../results/dual_imu_6pus_state_estimation/Stage_F_20261128_183914/comparison_v2/F1_spectra.png) · [F2频谱](../results/dual_imu_6pus_state_estimation/Stage_F_20261128_183914/comparison_v2/F2_spectra.png)。

## 5. F2约束冲突

准确停止消息为 `ValueError: no coordinated reference velocity within existing workspace/acceleration limits`，来自 `stage_e/reference.py` 的 `_bounds()`，即某轴速度可行区间的下界大于上界。不是UART通信错误，也没有stale IMU或电机fault。

停止前最后成功参考的原始请求经IK得到ID4约 **2003.48 steps**，超出原有1800 steps工作范围；协调器接受并下发的ID4参考约 **1775.90 steps**，仍在范围内。最后完整控制反馈ID4为1779 steps，最终Mode0锚点为1781 steps。**没有证据表明撞到硬限位；实际是在接近软件工作区上边界时提前退出。**

使用最后成功参考速度及故障前四个已记录估计包重算相同上边界公式：ID4上边界预测约1786.0–1786.5 steps；参考加速度约束给出的下一步速度下界约3.702 mm/s，而工作区制动速度上界约3.273–3.339 mm/s，区间为空，四个候选包均只在ID4复现此冲突。

这一复算使用 `parent_fault` 记录时刻作为失败调用时刻的近似，实际失败调用中的精确时刻及选中包未单独记录，不能把近似数值冒充精确内部快照。原始故障分支、邻近真实状态及重算结果共同支持“ID4接近上边界时，现有预测工作区与参考加速度约束发生冲突”的结论。[重算证据](../results/dual_imu_6pus_state_estimation/Stage_F_20261128_183914/F2_constraint_evidence.json)保留了候选包和不确定性说明。

本轮没有修改协调器去绕过无解条件，没有增加行程或制动能力假设，也没有重启F2。原生退出确认完成后停止整个序列，F3仅在索引/CSV中标记未执行，不伪造零值实验。

## 6. 执行器与实时性

| 指标 | F1 | F2 |
|---|---:|---:|
| 最大观测电流 | 285 mA | 235 mA |
| 电机fault帧 | 0 | 0 |
| 最大规划参考速度 | 6.283 mm/s | 6.283 mm/s |
| 最大规划参考加速度 | 19.928 mm/s² | 19.928 mm/s² |
| 原生PID实际速度估计最大 | 8.917 mm/s | 8.774 mm/s |
| 因果局部拟合加速度估计最大 | 95.98 mm/s² | 91.99 mm/s² |
| Parent / Child频率 | 约50 / 50 Hz | 约50 / 50 Hz |
| Parent参考计算P95 / 最大 | 11.126 / 14.533 ms | 11.148 / 18.406 ms |
| Parent总工作耗时最大 | 16.760 ms | 21.677 ms |
| Parent记录deadline miss | 0 | 3 |
| Parent发布间隔最大 | 30.502 ms | 32.527 ms |
| Child工作耗时最大 | 14.117 ms | 13.072 ms |
| Child使用的Base / Platform IMU年龄最大 | 34.913 / 37.620 ms | 33.742 / 30.860 ms |

参考规划满足原有速度/加速度数值容差。实际速度是原生PID估计，加速度是0.12秒窗口的因果拟合估计，受编码器量化影响，不能作为独立连续速度/加速度真值；参考限速也不保证实际速度没有动态超调。逐轴完整数值见[电机对比CSV](../results/dual_imu_6pus_state_estimation/Stage_F_20261128_183914/comparison_v2/motor_comparison.csv)。

F2仍有3次总工作耗时超过20ms，不能宣称严格实时性完全通过；其停止错误明确为约束无解。两组参考发布均没有超过40ms间隔，IMU年龄均未接近100ms保护。

## 7. 数据索引、代码与复现

| 数据 | F1 | F2 |
|---|---:|---:|
| Base IMU原始消息 | 9857 | 6617 |
| Platform IMU原始消息 | 9858 | 6617 |
| 原始六轴ROS反馈 | 2358 | 1560 |
| 原生tracking帧 | 2359 | 1560 |
| 状态输出 | 9506 | 6385 |

两路IMU实测约200Hz、完整六轴反馈约50Hz。所有异步写盘器均记录零队列丢失；F1 tracking缺少启动周期3，F2无周期缺口。ROS接收计数与原生控制周期不是同一统计口径，不能把零写盘丢失解释成所有接口绝对无缺测。逐轴RX时间保留主机接收/批次完成语义，不冒充设备采样时间。

- [F1原始数据与原生报告](../results/dual_imu_6pus_state_estimation/Stage_F_20261128_183914/F1_random_20261128_184455/experiment_report.json)：同目录包含`raw/`、`control/`、`estimator/`及驱动日志。
- [F2原始数据与原生报告](../results/dual_imu_6pus_state_estimation/Stage_F_20261128_183914/F2_random_20261128_184614/experiment_report.json)：包含中断前全部原始数据和故障快照。
- [组别/时间戳/运行状态索引](../results/dual_imu_6pus_state_estimation/Stage_F_20261128_183914/experiment_index.json)。
- [三组对比CSV](../results/dual_imu_6pus_state_estimation/Stage_F_20261128_183914/comparison_v2/comparison.csv)：F3六方向明确标记未执行，数值留空。
- [机器结果JSON](../results/dual_imu_6pus_state_estimation/Stage_F_20261128_183914/comparison_v2/summary.json)。
- [F1保持逐帧复算](../results/dual_imu_6pus_state_estimation/Stage_F_20261128_183914/F1_hold_review_v2/hold_criteria.csv)。
- F1/F2各自`*_analysis/`下保存实际FK、原始IMU响应、实时性曲线及时间轴CSV；同批次`F1_console.log`、`F2_console.log`保留操作提示和控制台输出。

新增代码仅为离线比较程序 `agent_docs/stages/dual_imu_6pus_state_estimation/stage_f/analyze_f.py`。另对已有离线 `stage_e1/review_run02.py` 增加正常完成时没有故障时间戳的兼容处理；未改控制器、启动入口、参数或硬件链路。没有commit/push。

复现比较（只读原始数据，输出目录必须不存在；已保存的逐组E1分析作为输入）：

```bash
cd /home/lyapunov/6pus_bone_drill_force_control_state_estimation
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 \
  agent_docs/stages/dual_imu_6pus_state_estimation/stage_f/analyze_f.py \
  --index results/dual_imu_6pus_state_estimation/Stage_F_20261128_183914/experiment_index.json \
  --out results/dual_imu_6pus_state_estimation/Stage_F_20261128_183914/comparison_repeat
```

## 8. 下一步建议

本轮实测支持姿态扰动RMS衰减及F1正常全流程退出；不支持“三频率全部通过”或“XYZ三个方向均有效抑振”。

后续继续实验时，先限制六自由度组合的实际幅度，避免大角度与XYZ叠加使某一支链逼近工作区边界；保持原行程、速度、加速度约束。若继续随机扰动，应按实际频谱及幅度分布描述结果，不把组名当作频率。当前F2幅度与F1差异过大，不适合作频率单因素对照。

进一步算法优化应针对参考推进滞后、边界附近共同制动可行性和Y/Z平移残差；这些属于后续任务，本轮没有通过改算法制造通过。XYZ效果需要现有视觉参考或其他独立位移测量作评价。F3需要后续明确继续实验后再安排，本轮不自动启动。
