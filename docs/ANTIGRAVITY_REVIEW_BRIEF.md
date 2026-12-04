# Antigravity 独立审查交接

**范围**为 CCSV-Online-2.1 A07 历史真机日志只读配对和 A06.1 NUC 隔离 ROS 2 验证。审查重跑仅限离线及 MOCK。历史日志、冻结评分器、原版估计和已有 SIL 记录保持只读。

## A07 因果边界和权重一致性

1. 从清单任选 `stage_g22_real`（低覆盖）与 `quiet`（完整覆盖），核对原日志的 ROS header、回调单调时刻、逐轴 RX、整批可用时刻。抽查只在目标 RX 后才出现的 IMU 或直到目标批次才出现的编码器值，对已冻结预测应当无影响。  
   [冻结标签计划](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/ccsv_online_2_1_a07_20261202/../ccsv_online_2_acceptance_20261202/a07_historical_plan/manifest.json) · [回放和输出捕获](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online_v2_1_a07/replay_a07.py)
2. 核对该时刻没有在线包的键，特别关注 2.5 ms 到达节流、IMU 有效性及状态时刻的精确连接。对照 `capture_seq` 和捕获记录，核对三权重乘在实际发布包的平移和 SO(3) 旋转增量上，并重算 IK。  
   [冻结评分器](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online_v2_acceptance/paired_acceptance.py) · [时序与权重审计](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/ccsv_online_2_1_a07_20261202/replay/audit.json) · [A07 冻结评分](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/ccsv_online_2_1_a07_20261202/score/frozen_grade.json)
3. 核对离线参考用的锚点名义 CV 门、原闭链验证器和旧加计单权重，确认反馈只在到达后入历史。检查两个 CCSV 的合成空间与固定加计关节空间混合的定义。重点复算九种方法都有效的 42,550 个轴，然后按十个会话等权比较。复核 ≥20 ms 逐轴提前量、≥35 ms 整批间隔与参考运动标签的解释边界。  
   [公式推导](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/paper1/ccsv_dif_se3_theory_audit_20261201/MATHEMATICAL_DERIVATION_CN.md) · [离线历史基准](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/agent_docs/stages/dual_imu_6pus_state_estimation/state_feedback_research/ccsv_benchmark.py) · [指标脚本](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online_v2_1_a07/score_a07.py) · [A07 报告](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_ccsv_online_2_1_a07_report_20261202.md)

## A06.1 事件时间、进程分离和吞吐

1. 单线程、双线程候选和独立编码器进程沿用冻结 QoS、话题消息、有效性与 A06 端到端计数。核对测量窗、原始订阅 `receive_ns`、完全秒计数及窗边界；对照工作负载、亲和性、源发送数、状态序号和源输入去重。独立重点复算未绑核四路负载中仍超过 20 ms 的试验。  
   [原验收计数代码](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online_v2_1_a06/a06_metrics.py) · [ROS 2 试验入口](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online_v2_1_a061/run_a061.py) · [比较矩阵脚本](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online_v2_1_a061/run_matrix.sh)
2. 复查进程方案下的工作提交、允许一件待办和结果提交。编码器处理只获得当批回调前已可用的惯性数据。核对待办被替换时有计数、旧批不刷新编码器年龄、提交时只对后续输出应用新锚点、短期 IMU 补推不生成旧包。检查延后提交前后 A01–A05 的失败注入、原分支几何和权重数值。  
   [进程队列与重放](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online_v2_1_a061/encoder_worker.py) · [在线节点和 Executor 钩子](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online_v2_1_a061/runtime.py) · [提交测试](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online_v2_1_a061/test_encoder_commit.py)
3. 用独立记录复查最长间隙内的发布数。以 Fast DDS 源时间戳和本机接收时间戳区分 DDS 送达与 Executor 等待，用 LTTng `rmw_publish`、`rmw_take` 交叉验证。内核调度事件在本轮权限下不可用。把 GIL、队列与 OS 抢占等推断和已测时间段分开。  
   [LTTng 试验](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online_v2_1_a061/run_lttng.sh) · [Native trace 匹配](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online_v2_1_a061/match_lttng.py) · [原始 LTTng 数据](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/results/dual_imu_6pus_state_estimation/ccsv_online_2_1_a061_20261202/lttng_load4) · [冻结实时性规则](/home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_ccsv_online_2_acceptance_20261202.md)

两份主报告列出复现命令、持续测试范围、失败样本及当前 Shadow 判定。无需改写评分器、调标定或调整 25 ms 新鲜度来复现。
