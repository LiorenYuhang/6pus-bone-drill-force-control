# 双 IMU + 6PUS 状态估计研究仓库 Markdown 文档清理记录

日期：2026-11-26（Asia/Shanghai）  
分支：`research/dual-imu-6pus-state-estimation`  
基线提交：`22184a949e93fe757c9b0a05c4fc8ac0927fe7c2`

## 1. 清理背景与原则

为使本工程全面聚焦于**双 IMU + 6PUS 六自由度状态估计**课题研究，对原有力控工程中的过时、冗余、环形重定向存根进行精确清理。

严格遵循以下清理与保留原则：
1. **保留核心研究资产**：
   - 根目录 `AGENTS.md`；
   - 根目录及子目录必要 `README.md`（更新为状态估计专用说明）；
   - `docs/paper1/` 下全部研究报告（PDF、Docx、Markdown）、核心公式推导、真机实验方案、仿真代码、仿真结果及文献库；
   - `agent_docs/stages/dual_imu_6pus_state_estimation/source_data_link_audit_20261126.md` 源码链路审计；
   - 运动学、传感器、通信协议与硬件安全操作规程文档；
   - 本阶段实现的只读数据采集器、E0 静态实验数据及测试资产。
2. **安全删除**：
   - 仅删除无技术正文的环形重定向存根（Stub）；
   - 仅删除已废弃且在 `docs/paper1/双IMU_闭链运动学融合_平移状态估计研究报告/资料/github当前源码/` 及 Git 历史基线中拥有完整独立备份的力控旧阶段报告及历史控制分支预研；
   - 严禁批量通配删除，不删除任何无法确认备份的技术资料。

---

## 2. 删除文件清单（共 36 项）

所有删除文件均已确认在 `docs/paper1/双IMU_闭链运动学融合_平移状态估计研究报告/资料/github当前源码/` 及基线提交 `22184a9` 中具备永久可追溯备份。

### 2.1 环形与空重定向存根（10 项）
这些文件内容仅为 2~8 行指向其他路径的空跳转说明，甚至存在两两互相指向的环形链接，无独立技术价值：
1. `docs/J14_DEMO_ENTRYPOINTS.md`
2. `docs/J14_PRODUCTION_DRIVER.md`
3. `docs/j11/J11_FINAL_CONTROL_COMPARISON.md`
4. `docs/j14/J14_DEMO_ENTRYPOINTS.md`
5. `docs/j14/J14_PRODUCTION_DRIVER.md`
6. `docs/archive/position_reference/J14_DEMO_ENTRYPOINTS.md`
7. `docs/archive/position_reference/J14_PRODUCTION_DRIVER.md`
8. `docs/archive/position_reference/j11/J11_FINAL_CONTROL_COMPARISON.md`
9. `up/motor/uart_multi/M2-CAL位置校准方案.md`
10. `up/motor/uart_multi/UART六电机编号与测试方案.md`
11. `up/motor/uart_multi/UART实机运行记录.md`

### 2.2 废弃的历史力控阶段过程文档（17 项）
属于此前力控开发阶段的临时过程报告，与状态估计无直接关联，已完整归档：
12. `docs/archive/force_stages/force_control_stage1.md`
13. `docs/archive/force_stages/force_control_stage2.md`
14. `docs/archive/force_stages/force_control_stage2_1.md`
15. `docs/archive/force_stages/force_control_stage3a.md`
16. `docs/archive/force_stages/force_control_stage3b1_preparation.md`
17. `docs/archive/force_stages/force_control_stage3b1_1_safety_handover.md`
18. `docs/archive/force_stages/force_control_stage3b1_2_handover_recovery.md`
19. `docs/archive/force_stages/force_control_stage3b3_six_axis_tare.md`
20. `docs/archive/force_stages/force_control_stage3c_z_force_tracking.md`
21. `docs/archive/force_stages/force_control_stage3c1_force_response.md`
22. `docs/archive/force_stages/force_control_stage3c2_force_handover.md`
23. `docs/archive/force_stages/force_control_stage3c3_z_force_response.md`
24. `docs/archive/force_stages/force_control_stage3c4_control_chain_analysis.md`
25. `docs/archive/force_stages/force_control_stage4_active_stabilization.md`
26. `docs/archive/force_stages/force_control_stage4_chain_analysis.md`
27. `docs/archive/force_stages/force_control_stage5_joint_position_force.md`
28. `docs/archive/force_stages/force_control_stage5_v2_position_tracking.md`

### 2.3 废弃历史 Route A 方案文档（2 项）
旧力控辅助位置控制路径文档：
29. `docs/archive/route_a/README.md`
30. `docs/archive/route_a/README_CN.md`

### 2.4 废弃离线 SCTDE / 力矩控制推演（6 项）
旧滑动模态与时间延迟估计研究报告，与双 IMU+6PUS 运动学融合不符：
31. `docs/archive/research/6PUS_DS_SCTDE_OFFLINE_RESEARCH.md`
32. `docs/archive/research/6PUS_DS_SCTDE_PARAMETER_AND_SIGNAL_INVENTORY.md`
33. `docs/archive/research/6PUS_DS_SCTDE_REALISTIC_MODEL_AND_TDE_FEASIBILITY.md`
34. `docs/archive/research/6PUS_JOINT_TORQUE_PID_RESEARCH.md`
35. `docs/archive/research/6PUS_TDE_CLOSED_LOOP_RESEARCH.md`
36. `docs/archive/research/6PUS_TORQUE_FF_PID_STATUS.md`

### 2.5 废弃旧版实机操作指南存根（1 项）
37. `docs/archive/inherited/archive/6PUS_REAL_HARDWARE_OPERATION_GUIDE_LEGACY.md`

---

## 3. 核心保留文件清单

1. **研究报告与方案（权威输入）**：
   - `docs/paper1/双IMU_闭链运动学融合_平移状态估计研究报告/双IMU与6PUS闭链运动学融合的六自由度状态估计研究报告.pdf`
   - `docs/paper1/双IMU_闭链运动学融合_平移状态估计研究报告/核心数学公式推导.md`
   - `docs/paper1/双IMU_闭链运动学融合_平移状态估计研究报告/真机实验方案.md`
   - `docs/paper1/双IMU_闭链运动学融合_平移状态估计研究报告/研究报告.md`
   - `docs/paper1/双IMU_闭链运动学融合_平移状态估计研究报告/参考文献.bib`
   - `agent_docs/stages/dual_imu_6pus_state_estimation/source_data_link_audit_20261126.md`
2. **运动学与机构几何**：
   - `bone_ws/src/pus6_kinematics/config/6pus_geometry.yaml`
   - `docs/technical_guide/README_CN.md`
   - `docs/archive/research/6PUS_FORCE_POSITION_HARDWARE.md`
   - `docs/archive/research/6PUS_OFFLINE_POSE_TRAJECTORIES.md`
3. **传感器与通信协议**：
   - `hardware/功能模块/WHEELTEC_H30惯导产品资料/...`
   - `docs/archive/hardware_reference/因时电机ModbusRTU多电机控制方案.md`
   - `docs/archive/hardware_reference/ModbusRTU入门教程-从USB-TTL到RS485多电机控制.md`
   - `docs/archive/uart_history/` 下真实协议与校准文件（`ID4-OFFSET固定零偏表征方案.md`、`ID4上电恢复初始化方案.md`、`M2-CAL位置校准方案.md`、`UART六电机编号与测试方案.md`、`UART力基线核对.md`、`UART实机运行记录.md`）
   - `docs/hardware/native_force.md`
4. **安全运行与基线**：
   - `docs/operations/home.md`
   - `docs/operations/force_shutdown_history.md`
   - `docs/operations/manual_recovery.md`
   - `docs/operations/long_running.md`
   - `docs/control/dual_imu_position_force.md`
   - `docs/control/native_capacity.md`
   - `docs/architecture/three_process.md`
   - `docs/development/build.md`
   - `docs/experiments/` 下各实验分析报告。
5. **状态估计新增软件包与实机数据**：
   - `bone_ws/src/pus6_state_estimation/`
   - `results/dual_imu_6pus_state_estimation/`
