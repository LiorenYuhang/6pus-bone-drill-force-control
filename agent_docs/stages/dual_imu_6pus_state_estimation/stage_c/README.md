# Stage C 工作入口

用户技术报告、数学推导、结果和复现命令统一见 [Stage C 报告](../../../../docs/dual_imu_6pus_stage_c.md)。本目录为独立离线研究实现，不能作为真机运行入口。

- `replay_c.py`：复用原始 E0/M1/A/B，运行 geometry_gyro 和 dual_inertial 两个分支；默认参数一致，未来输入不得使用。
- `estimation.py`：机械坐标 p/v 连续观测器，避免21维 pose注入轨迹导数与速度混淆；并未宣称替换后的协方差是Kalman后验。
- `control.py`：完整六自由度运动学前馈、任务空间PD参考、IK/参考约束；传统内环PID不改。
- `native_mock.py`：仅MockFakeBus接正式Parent输入，没有硬件选项。它验证适配，不验证真实控制性能。
- `simulation.py` / `validate_c.py`：六轴耦合、传感器/时序/量化、真实M1幅相及独立目录结果。
- `base_disturbance.py`：需要既有世界姿态输入，输出有限频带平移扰动；不冒充绝对位置。
- `visual_bridge.py` / `time_alignment.py`：独立有效机械视觉参考、显式固定状态延迟选样；默认主回放未混入视觉或悄悄应用有效host时差。

本阶段决定：优先将 geometry_gyro 作为保守研究反馈，完整加速度辅助保留消融。该选择用过Stage B开发数据；M1/A预测残差恶化、约6%幅值放大仍须保留并改进。未重做Stage A，未改旧算法、实时控制、UART、原始数据或历史结果。

正式结果为 `results/dual_imu_6pus_state_estimation/stage_c_replay_20261128_03/`；其他独立输出目录及失败开发运行均在用户报告列出。所有结果的物理硬件写次数为0。
