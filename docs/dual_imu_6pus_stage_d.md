# Stage D 真机六自由度主动稳定入口

本入口实际写电机，不是 Shadow/Mock。沿用原生 Parent→UART Child→Feedback Bridge、PID、Mode3及退出保护；不HOME、不改变零位、不自动重启。

修复版外层复用 Stage C 的 geometry_gyro 和 XYZ 前馈/PD，三轴姿态始终使用同一个原 PositionLadrcAttitude 实例。两部分合成同一个六自由度参考，通过现有IK和考虑制动距离的参考约束下发；速度6.283mm/s、加速度19.928mm/s²及行程限制不变。Stage C TaskPD 姿态分支仅记录为 shadow，不再在8秒处替换原姿态环。独立只读估计进程订阅双IMU与原生六轴反馈，200Hz发布状态，Parent约50Hz生成正式参考。没有第二个UART owner。

世界参考是初始机械基座方向；Base IMU四元数变化通过已测安装旋转映射，初始40帧有效加速度初始化本次局部静态比力参考，保留实测模长，固定bias/外参文件不重标。它含当前残余偏置，不宣称重新标定物理重力或加速度计。旧Stage B初始校正比力模长约9.7155m/s²，若强行归一至9.80665，会把约0.09m/s²常量当扰动而产生厘米量级启动偏移；本入口明确避免该初始化错误，全部原始输入仍记录。旋转与残余偏置的耦合仍然存在。XYZ使用Stage C有限频带扰动，**不是绝对世界位置锁定**。当前没有独立外部XYZ真值，不能用估计误差自证实际绝对精度。

单次执行包含：原生1秒初始保持→8秒原三轴姿态控制静态段→25秒姿态+XYZ补偿（包含1秒平滑接入）→保持最后下发目标并按原生流程退出。前两段保持基座静止，听到接入完成提示后才扰动。初始保持采集本次静态加速度参考；启用XYZ时捕获当前实际机械位置，利用滤波器状态的同源参考解去除启用前历史和静态DC输入，保持原始估计单独记录。没有循环强制零速度或修改标定文件；后续动态加速度仍通过原有限频带传递。姿态环、PID和参考速度状态不重置。

该版本的软件与Mock验证已完成，**尚未重新真机验证**。2026-11-28首轮故障的时间线、修复边界和图表见 [异常分析与修复](dual_imu_6pus_stage_d_failure_fix.md)。静态输入的软件结果不能证明真实静止传感器不存在变化偏差，也不能替代真实闭环稳定性验证。

```bash
cd /home/lyapunov/6pus_bone_drill_force_control_state_estimation
bash bone_ws/scripts/run_stage_d.sh --hardware \
  --out "$PWD/results/dual_imu_6pus_state_estimation/Stage_D_real_NEW" \
  --duration 25 --baseline-seconds 8
```

目标目录必须不存在。程序检查端口独占和已有publisher，只启动缺失且端口空闲的IMU驱动；检测已有电机publisher/串口owner时退出，不另开控制器。数据收集与估计就绪后才创建原生电机进程。启动前应确认机构内部没有锁定相对运动的夹具、线缆有余量、操作者和急停就绪。

原生真实PID/TX反馈行进入Bridge日志后才发出接管提示。静态段不施加扰动，XYZ接入1秒完成后显示：

> 六自由度主动稳定已启动，请开始手持基座扰动。

剩余约24秒内依次施加短程XYZ、三轴旋转及组合扰动，避免甩动。若静态段已出现明显自主运动，使用原生安全退出，不继续扰动。出现结束提示立即停止扰动并保持，等待六轴Mode0及锚定确认。按Ctrl+C或在本会话control目录创建已有原生 `stop_request.json` 可请求安全退出；不要杀UART Child。异常不自动重试。

保存内容：

- `raw/*/`：原有独立采集器的两路IMU、完整六轴原始字段、逐轴RX、异步tracking事件。
- `estimator/`：逐帧状态、基座有限频带扰动、输入年龄、条件协方差、计算时间和异步写盘统计。
- `control/`：原生tracking、PID/力/电流/fault、目标与实际编码器、Parent/Child性能、原始serial_bytes/rx_frames、启动与退出记录。`attitude.base_raw`保留原估计，`attitude.base`为本次控制使用的局部增量；另存初始保持DC参考、XYZ接入偏移、TaskPD原始位置和未下发的姿态shadow。
- `request.json`：原样双IMU标定及路径、实验时长；`experiment_report.json`：真实终态与实际写次数。

分析命令（新输出目录）：

```bash
source /opt/ros/jazzy/setup.bash
source bone_ws/install/setup.bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 \
  agent_docs/stages/dual_imu_6pus_state_estimation/stage_d/analyze_real.py \
  --session results/dual_imu_6pus_state_estimation/Stage_D_real_NEW \
  --out results/dual_imu_6pus_state_estimation/Stage_D_analysis_NEW
```

输出六自由度响应、参考与实际FK、六轴执行曲线以及JSON统计。世界XYZ曲线明确标记有限频带估计；姿态同时检查Platform IMU四元数增量与FK，记录原时间轴跟踪误差，相关时差只作诊断，不用于移轴美化RMSE。

部署代码位于 `agent_docs/stages/dual_imu_6pus_state_estimation/stage_d/`。针对性适配测试不启动ROS节点或串口；真实实验结论须以后续本次实际运行报告为准。
