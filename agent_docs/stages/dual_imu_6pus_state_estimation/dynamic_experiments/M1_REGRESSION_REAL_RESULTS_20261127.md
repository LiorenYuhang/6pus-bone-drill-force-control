# M1 真机回归：三方向轨迹完成，最终保持超时，整体未通过

日期：2026-11-27，Asia/Shanghai。**B-X、B-Y、B-Z 各 60 秒真实动态数据均已取得；最终 final_hold 未在原有 20 秒内满足连续收敛条件，原生流程故障退出。因此 M1 整体未通过，未执行 M2、未重新启动运动。** 本次没有 stale IMU、100 ms 发布间隔、通信故障或非零电机故障码的记录。停止后确认六轴退出 Mode 3、串口关闭；软件确认不替代外部静止测量。

## 实验与数据入口

工程根目录：`/home/lyapunov/6pus_bone_drill_force_control_state_estimation`。

本次主会话：

`/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/M1_regression_20261127_123150/`

- `raw/M1_suite_*/`：连续 Base/Platform IMU、六轴 timed feedback、原生 control_tracking，含原始字段、header/monotonic/wall 时间和实验配置。
- `control/`：Parent/Child 性能、GC 栈、逐轴 UART TX/RX、原生 tracking、配置及退出报告。
- `trials/M1-B-X`、`M1-B-Y`、`M1-B-Z`：三组数据的事件副本，含左右各 0.5 秒 padding；metadata 声明区间和主会话来源。
- `analysis/summary.json`、`trials/*/analysis/`：每方向六轴 steps、位置跟踪、双 IMU gyro/accel、相对姿态、FK 位姿/速度/加速度/角速度/角加速度及 IMU/FK 对照图。
- **`regression_analysis_v2/` 为本次汇总入口**：summary.json、session_integrity.json、performance.csv（含 P50/P95/P99/最大值及 >20/40/100 ms 计数）、tracking_comparison.csv、bx_before_after.png、realtime.png。早期 regression_analysis 是派生分析的初版，最终采用 v2，不影响任何原始日志。

连续调用已有入口：

```bash
python3 agent_docs/stages/dual_imu_6pus_state_estimation/dynamic_experiments/m1_native.py \
  --hardware --perf --trials M1-B-X M1-B-Y M1-B-Z \
  --out /home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/M1_regression_20261127_123150
```

这是**已执行命令的记录，不应再次使用同一输出目录启动**。同一 Parent/Child/Bridge 会话内按 X→静止 5 s→Y→静止 5 s→Z 执行，全程采集。每段 0.5 Hz，X/Y ±5 mm，Z ±2 mm，首尾 5 s 五次平滑窗。遇到原生异常会终止整个会话，不会进入后续方向。

启动前未发现其他控制/驱动进程或串口 owner；启动的是唯一原生电机 Child 和两路唯一 IMU 驱动。当前实际 raw_steps 为 `[979,1004,999,999,1006,976]`，由本次读取的 FK 起点为 `[-0.173196,2.227056,132.427146] mm`，初始 RPY 约 `[-0.02255,0.04965,0.34610]°`。从该点生成轨迹，不 HOME。IK 参考预计算范围约 896–1086 steps，保持现有各轴 200–1800 steps 约束；实测全部运动约 881–1098 steps，没有修改限位。

路径仍是 Parent→现有 IK/PID/力控/保护→唯一 UART Child→Feedback Bridge。此次未修改运行路径、PID、UART、100 ms 新鲜度、电机保护或机构几何参数。Git commit 仍为 `22184a949e93fe757c9b0a05c4fc8ac0927fe7c2`，研究分支含前期未提交修复和研究文件；metadata 保留当时 dirty 状态。没有 commit/push。

## 跟踪结果与修复前 B-X 对比

所有 RMSE 均保留原时间轴，比较 **Child 实际接受的 Parent 参考** 和该行六轴反馈的 FK；没有优化移轴或把 IMU 加速度积分当位置真值。稳态窗为 trial elapsed 5–55 s，幅相来自带常数/线性趋势的 0.5 Hz 正余弦最小二乘拟合。

|数据|正常 tracking 点数|全窗 RMSE mm|稳态 RMSE mm|稳态幅值比|稳态衰减 %|稳态相位滞后 °|等效滞后 ms|主轴 FK 峰峰 mm|
|---|---:|---:|---:|---:|---:|---:|---:|---:|
|2026-11-26 原 B-X|3000|2.931857|3.087923|0.954645|4.5355|52.7900|293.278|见原始分析|
|本次 B-X|3000|2.917234|3.061342|0.972131|2.7869|51.7166|287.314|10.279051|
|本次 B-Y|3001|3.350121|3.520900|1.092811|-9.2811|56.4416|313.564|10.443410|
|本次 B-Z|3001|1.045312|1.099252|1.191218|-19.1218|40.2821|223.789|4.623176|

负衰减表示 0.5 Hz 基波放大，不表示误差为负。拟合幅值受谐波和渐入渐出影响，不要求其两倍严格等于时域峰峰值。互相关诊断的稳态偏移 X/Y/Z 分别约 285/315/225 ms，只作为诊断，不用于修改 RMSE。旧/新 B-X 的跟踪滞后接近；此次内存修复主要影响长帧，不能据小幅 RMSE 变化声称改善了控制器性能，起点/温度等实验条件也非完全相同。

当前是 CAD 名义几何下的运动学一致性结果，没有独立视觉/位移真值，不能将 FK 重建和低闭链残差当实际绝对精度。轴间有明显耦合：X 试验的 XYZ 峰峰约 `[10.279,2.026,0.257] mm`，Y 为 `[1.382,10.443,0.272] mm`，Z 为 `[1.094,2.657,4.623] mm`。固定的是其他自由度的**期望**，实际并非完全不动。

## 真机实时性

下表单位 ms；20 ms 为调度基准。>20/40/100 为严格阈值计数，分母随 Parent/Child 周期不同。完整细项（含参考生成、CPU、IPC、两路 IMU 年龄）见 performance.csv。

|方向/指标|P50|P95|P99|最大|>20|>40|>100|
|---|---:|---:|---:|---:|---:|---:|---:|
|X Parent 发布间隔|20.220|22.253|23.823|45.789|1923|1|0|
|Y Parent 发布间隔|20.198|22.128|23.810|28.064|1917|0|0|
|Z Parent 发布间隔|20.213|22.289|23.904|26.382|1887|0|0|
|X Parent 周期含 sleep|20.116|20.911|21.630|45.795|2958|1|0|
|Y Parent 周期含 sleep|20.116|20.879|21.743|26.736|2960|0|0|
|Z Parent 周期含 sleep|20.119|20.888|21.761|23.269|2958|0|0|
|X Parent 工作段|2.904|6.106|7.924|11.904|0|0|0|
|Y Parent 工作段|2.738|6.195|8.306|13.896|0|0|0|
|Z Parent 工作段|2.925|6.245|8.135|11.887|0|0|0|
|X Child 启动间隔|20.000|20.238|20.408|20.875|1491|0|0|
|Y Child 启动间隔|19.999|20.244|20.442|20.903|1457|0|0|
|Z Child 启动间隔|19.998|20.242|20.450|20.802|1463|0|0|
|X Child 工作段|9.170|12.666|14.035|16.704|0|0|0|
|Y Child 工作段|9.070|12.751|14.219|17.579|0|0|0|
|Z Child 工作段|9.079|12.880|14.370|19.052|0|0|0|

Parent 发布平均间隔 X/Y/Z 为 20.295/20.282/20.294 ms，约 **49.27/49.30/49.27 Hz**；原生 Child 实际周期均约 **50.00 Hz**。不能因配置为 50 Hz 就把 Parent 实测写成精确 50 Hz。原 relative sleep、Linux 调度和记录代码的间隙都会令严格 >20 ms 常见，不等于每次都丢一个控制周期。三方向 Parent/Child 工作段 >20 ms 均为 0，但工作段计数不包含 sleep 后恢复延迟，不能单靠 deadline counter 宣布硬实时达标。

|方向|Child Base 年龄 P50/P95/P99/max ms|Child Platform 年龄 P50/P95/P99/max ms|写盘队列最大 Parent/Child|
|---|---|---|---|
|X|15.126 / 25.266 / 25.579 / 49.086|14.706 / 25.040 / 25.285 / 50.724|1 / 13|
|Y|13.357 / 23.458 / 29.213 / 29.778|14.977 / 25.185 / 25.374 / 29.258|0 / 29|
|Z|13.299 / 23.465 / 27.325 / 33.108|14.932 / 25.200 / 25.373 / 29.442|0 / 17|

Parent/Child 异步记录及 Bridge writer 均 dropped=0、error=null、closed=true。IPC 真实队列长度没有接口，保留 null，不把它写成 0；队列最大值是写盘队列快照。CPU 为原始进程/线程累计和周期增量，不能当成整机 CPU 利用率。Child callback_duration_ms 是 UART 主控制工作段，Child 不运行 ROS callback。

**残余长帧证据**：本次唯一二代 GC 在 MotionQuality 的 json.raw_decode 工作线程触发，`88107465868558→88107492199970`，26.331 ms；它落在 Parent 前一周期 work_end 之后、下一参考发布之前，跨越睡眠/恢复时间。对应参考 seq315→316 发布间隔为 45.789 ms，前一 Parent 周期含 sleep 达 45.795 ms，而主线程 CPU 仅约 4.093 ms。故本次短于历史的 GC/GIL 停顿仍存在，但没有随整个会话增长到百毫秒。此处有直接 GC 记录，不能描述为“所有长帧已消失”。

全会话 IMU 年龄最大 Base/Platform 为 49.086/50.724 ms；最终故障快照年龄为 22.992/22.600 ms，没有过期。**本次长帧没有触发 IMU stale；最终故障与 IMU 新鲜度无关。** 历史 127.505 ms 故障位于旧 B-Y，不能伪装成旧 B-X 的完整实时指标作同窗对比。旧 B-X 缺完整函数级性能记录，本次用全程 --perf 保存。

## 双 IMU 与 FK 动态响应

Base、Platform 原始 gyro/accel/quaternion/covariance 全部保存。200 Hz 原始 IMU 每条消息独立记录，本次记录中的三个通道有效计数均等于消息数。厂家融合四元数只用于传感器相对姿态，不替代原始 gyro/accel。

|方向|传感器相对姿态变化峰峰 deg，Log 分量|FK 姿态变化峰峰 deg，Log 分量|
|---|---|---|
|X|[1.099, 0.514, 5.006]|[0.587, 1.206, 4.704]|
|Y|[1.008, 0.648, 2.815]|[0.530, 0.583, 2.560]|
|Z|[0.532, 0.797, 2.726]|[0.876, 0.624, 2.630]|

两类分量处于各自初始相对坐标基准，尚无 IMU 安装旋转及厂家共同 world/heading 标定，不可逐列当作机械 Roll/Pitch/Yaw 误差。相对旋转及各原始 IMU/运动学姿态曲线已经生成。平移试验仍有明显姿态耦合，尤其 X 的第三旋转分量约 5°；不能把“期望姿态固定”写成“实际姿态固定”。

|方向|FK 主轴加速度 0.5 Hz 幅值 m/s²|Platform 原始 accel 各轴 0.5 Hz 幅值 m/s²|Platform 原始 gyro 各轴 0.5 Hz 幅值 rad/s|
|---|---:|---|---|
|X|0.04257|[0.00934, 0.07699, 0.00105]|[0.01294, 0.00122, 0.09345]|
|Y|0.04821|[0.06964, 0.04441, 0.00234]|[0.01536, 0.00835, 0.04318]|
|Z|0.02112|[0.03539, 0.02263, 0.02091]|[0.00591, 0.01412, 0.03422]|

这是带 padding 的全窗谐波诊断，非纯稳态幅值。Base 同频加速度分量均不超过约 0.00035 m/s²，gyro 不超过约 0.000074 rad/s；Platform 有明显运动同步响应。原时间轴上，Z 试验 Platform z 加速度与 FK z 加速度相关系数约 0.633；X/Y 存在轴向交换、符号及重力投影影响，相关矩阵保留在 summary.json，不能拟合一个旋转或时间偏移后宣称标定完成。

FK 导数复用 offline_kinematic_baseline：逐轴接收时间保留、非因果双侧插值、150 ms 局部三次拟合；其使用未来样本和抑制高频噪声的性质均写入 CSV。原始 IMU 未做未经标定的重力扣除。安装外参、杠杆臂、六轴串行 RX、厂家融合姿态漂移和编码器量化会共同影响对照；没有独立真值，不能给出绝对位置/姿态精度结论。

## 数据完整性与电机状态

全会话 Base 42749 条、Platform 42748 条、六轴 ROS feedback 10549 条、独立采集的 control_tracking 10549 条。按主机回调实测分别约 199.983、199.974、50.008 Hz。每方向（含左右各 0.5 s padding）的 raw 数据约 12192–12200 条/IMU、3049–3050 组六轴；真正运动 tracking 为 X 3000、Y/Z 各 3001 条，覆盖约 60 s。

三方向内部 UART cycle sequence 缺口/重复均为 0，全部反馈含 raw_steps、逐轴 RX、位置、力、电流、温度、故障码、有效性，SOURCE_HARDWARE=2；force_valid 均有效、故障码全为 0。逐轴 RX 扫描跨度平均 X/Y/Z 为 2.335/2.330/2.333 ms，最大 3.414/6.615/2.948 ms，不假定同一时刻采样。RX 表示主机串行接收/排空完成，不是设备采样时钟。

**全程并非端到端零缺失**：原生 Child 正常周期 10551 个，Bridge tracking/ROS 记录缺 UART sequence 3、4 两组，均在启动初始保持、X 运动开始之前。写盘 dropped=0 不能排除上游/IPC 丢失；此缺口原因本轮未定位，完整序号比对在 session_integrity.json。它没有影响三组动态窗口的反馈连续性。

IMU 全会话回调最大间隔为 50.824/53.508 ms，原 ROS header 最大间隔约 29.981/30.000 ms，无 header 时间回退；Y 窗口存在短时集中到达/间隔异常。没有设备 TID/采样时间，不能据平均 200 Hz 或本地 sequence 连续证明设备端完全无丢样。原消息保留，不用前一帧填补。

记录中电流最高 279 mA，温度最高 40°C，没有非零故障码或原生电流保护触发。力保留 `forces_g_raw` 原字段，未冒充独立标定的任务空间力。原生电机写入计数为 **63324**，这是用户授权的真实控制写入；采集器自身 `motor_register_write_count=0` 仅指订阅程序，不能拿它代表整个实验零硬件写入。

## 最终保持故障与停止

Parent 记录的异常为 `RuntimeError: final_hold did not settle/hold within timeout`，进程返回 2。final_hold 记录 999 点、19.961 s，原有条件来自 z_position_motion.hold_sample_settled：所有轴位置误差 ≤2 steps（仅容许浮点舍入）、所有关节速度 ≤5e-5 m/s、Z 误差 ≤1e-4 m，并需连续维持 settle_seconds 1 s + hold_seconds 3 s。

- 位置条件满足 170 点，速度条件满足 142 点，Z 条件满足 999 点。
- 三条件同时满足仅 17 点，最长连续 **0.042659 s**，远少于原有 4 s。
- 最后一条 tracking 的关节误差约 `[-4,-2,1,-1,-1,-8] steps`；未放宽位置或速度条件，未通过延长超时来完成实验。
- 原生 terminal recovery 确认 all_mode0_exit_confirmed=true、serial_closed=true；Child/Bridge 均已退出，fuser 未发现这次启动的串口 owner 遗留。没有自动 HOME、额外恢复轨迹或再次启动实验。

这是已记录的直接退出原因，不能据此猜测电机故障、具体摩擦参数或 PID 根因。当前数据支持另行定位末端保持的小误差/速度估计/六轴耦合问题；本任务明确不改控制参数，因此本轮没有尝试修复它。

## 复现、变更与下一步

此次新增离线 `analyze_m1_regression.py` 和 `tests/test_m1_regression_analysis.py`，未改运行控制源码。新增分析的三个针对性测试通过（3 passed，0.16 s），覆盖严格阈值与 P50、已知幅相且不移轴降低 RMSE、六轴字段及事务缺口。真实运行不以软件测试代替。

离线复现（新输出目录，不连接设备）：

```bash
cd /home/lyapunov/6pus_bone_drill_force_control_state_estimation
source /opt/ros/jazzy/setup.bash
source bone_ws/install/setup.bash
python3 agent_docs/stages/dual_imu_6pus_state_estimation/dynamic_experiments/analyze_m1_regression.py \
  results/dual_imu_6pus_state_estimation/M1_regression_20261127_123150 \
  --original results/dual_imu_6pus_state_estimation/M1_real_20261126_200236 \
  --out results/dual_imu_6pus_state_estimation/M1_regression_20261127_123150/regression_analysis_recompute
```

已有 analysis/trials 由 analyze_m1_run.py 产生；重跑它应使用新的 --suffix，并按对应目录调整派生分析入口，不能覆盖原始文件。当前上述命令复用已生成的 analysis/trials，重新计算汇总、完整性、性能和对比图。

**M1 状态：三组动态采集完成；本次未复现百毫秒 Parent 长帧/stale 故障；静止保持退出失败，所以整体未通过，也不是严格硬实时认证。** M2 暂不执行。下一步先针对这次 20 s final_hold 的六轴误差、实际 PID 输出/应用力、速度估计和姿态耦合定位原因，不自动改 PID 或放宽条件；解决后做短回归确认正常保持退出。随后 M2 可先 Roll/Pitch/Yaw 各 ±1°、0.5 Hz、10 s、首尾 2 s 平滑窗，逐轴执行，前提是按届时实际起点计算 IK 工作空间和腿速/加速度，不能直接套用当前位置或跳到全角度。视觉外部参考、IMU 外参和实物几何标定仍是独立精度评价的缺口。
