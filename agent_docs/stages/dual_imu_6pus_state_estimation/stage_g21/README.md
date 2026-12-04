# Stage G2.1

独立外层动态协调实验版本。原 G/G1/G2、原生 LADRC/PID/UART、标定和硬件保护不变。当前结果**没有证明三轴 XYZ 全面改善**，不能按性能通过版本直接替换 G2。

用户结果入口：[`docs/dual_imu_6pus_stage_g21_results.md`](../../../../docs/dual_imu_6pus_stage_g21_results.md)。数学与参数见本目录 `MODEL.md`。

代码：

- `execution_model.py`：正增益一阶闭环执行模型；按时间连续前缀训练、后段验证。
- `coordinator.py`：完整机械原点位移预算，姿态优先种子，固定种子姿态下联合 XYZ 精确 IK 优化，有限预测/制动。
- `phase_match.py`：可选因果 XY 相位匹配；Z 继续使用原有补偿。默认关闭。
- `return_path.py`：共同制动后可选返回捕获的机械相对起点；不执行 HOME。默认关闭。
- `adapter21.py`、`run21.py`、`estimator.py`：接入原三进程外层及原双 IMU 估计器。
- `replay21.py`：八组因果回放消融；`simulation21.py`：原联合传感器反馈仿真。
- `evaluate_completion.py`、`summarize21.py`：收尾、ID6 和结果汇总。
- `mock21.py`、`tests/test_g21.py`：纯软件 Mock/测试。
- `rejected_sixd_candidate.py`：已排除的全六维预测原型，仅用于负面结果复现，运行入口不使用。

离线运行（均需新输出目录）：

```bash
cd /home/lyapunov/6pus_bone_drill_force_control_state_estimation
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python -m pytest -q agent_docs/stages/dual_imu_6pus_state_estimation/stage_g21/tests agent_docs/stages/dual_imu_6pus_state_estimation/stage_g2/tests
python agent_docs/stages/dual_imu_6pus_state_estimation/stage_g21/replay21.py --out results/dual_imu_6pus_state_estimation/G21_replay_$(date +%Y%m%d_%H%M%S)
python agent_docs/stages/dual_imu_6pus_state_estimation/stage_g21/simulation21.py --out results/dual_imu_6pus_state_estimation/G21_sim_$(date +%Y%m%d_%H%M%S)
```

三进程软件验证使用原 ROS 环境、独立 ROS_DOMAIN_ID，**只启用软件 IMU 和 FakeBus**：

```bash
source /opt/ros/jazzy/setup.bash
source bone_ws/install/setup.bash
export ROS_DOMAIN_ID=186 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python agent_docs/stages/dual_imu_6pus_state_estimation/stage_g21/mock21.py \
  --out results/dual_imu_6pus_state_estimation/G21_mock_$(date +%Y%m%d_%H%M%S) --return-to-start
```

未来真机入口为 `bone_ws/scripts/run_stage_g21.sh`，本轮未执行。`--return-to-start` 与 `--phase-match` 都是独立选项；未提供时保留制动终点退出，不改变旧实验默认行为。详细测试操作及限制见用户报告。

真实回放只评估另一参考会怎样生成；原 FK/IMU 不随之变成新控制器的实测结果。模型回放与联合仿真均不是新真机证据。真实共同世界 DC 位移仍无独立真值。

