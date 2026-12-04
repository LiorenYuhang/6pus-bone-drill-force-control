# 版本化输入与原始记录

本次版本化包含 A/B/E Shadow、M 及六自由度 Force 仿真程序、相应测试与报告。原 Force 实现沿用当前分支的父提交。

复算中的三项小型固定输入随代码提供。它们分别是冻结的双 IMU 标定、原 Force 仿真参数所引用的历史配置及历史保持力来源。

- `results/dual_imu_6pus_state_estimation/extrinsic_calibration/dual_imu_extrinsics_20261128_01.json`
- `results/dual_imu_6pus_state_estimation/mode3_force_ab_20261203_212041_571564408/B_retry_20261203T134353Z/motion_parent_configuration.json`
- 同目录的 `motion_child_report.json`

历史原始消息、在线状态 JSONL、闭环轨迹、视频、构建产物仍使用本地实验归档。某些报告中的 `results/` 链接指向该归档。合成工况和原 Force 数值仿真可从版本化输入重新生成。复算真实静态 A/B/E 或历史扰动重放需补充相应会话的原始归档，且必须保留其原始目录和时间戳。真机只读采集用独立输入路径，不会复用离线轨迹冒充传感器数据。
