# Stage G2

独立的 XYZ 任务空间优化实验分支；保留 G/G1、原 Force、标定与全部原始数据。
人读结果、数学和局限见工程 `docs/dual_imu_6pus_stage_g2_results.md`。
当前为**局部改善的实验版本**，不是所有 XYZ/姿态工况全面通过的替代版本。

- `g2_reference.py`：保留 G1 姿态优先种子；可执行频带幅值预算；固定当前种子旋转的三维 XYZ 优化；精确 IK 和原六轴约束；一编码器格的局部修正信赖域。
- `g2_stop.py`：G1 非单调共同路径制动，向量化 IK 查询、64 节点已验算候选；原生精确 IK 接受，保留原算法后备。
- `g2_translation.py`：分离极点和阻尼候选及匹配几何滤波，均因负结果未设为运行默认。默认继续使用 G1 0.08 Hz 估计。
- `parameters.json`、`g2_adapter.py`：默认参数和原生 Parent 适配，不修改 LADRC/PID/UART。
- `estimator.py`：复用 G1 双 IMU/因果六轴状态，只新增完整 core.step 耗时字段。
- `replay_g2.py`、`static_filters.py`、`simulate_g2.py`：因果历史回放、固定 Base 反例、同输入模型仿真；不会生成新的真机响应。
- `benchmark_stop.py`、`tests/`、`mock_g2.py`、`verify_g2.py`：针对性数学、约束、生命周期验证。
- `summarize_g2.py`：CSV、图与数据来源；灰色历史 FK 从不当作新算法实际响应。

核心结果根：`results/dual_imu_6pus_state_estimation/Stage_G2_offline_20261129_03/`；同输入制动计时在 `Stage_G2_offline_20261129_01/stop/`，主结果索引明确引用。开发负结果目录 01/02、慢洗出和 Butterworth 候选全部保留。

软件复现（新目录，不覆盖数据）：

```bash
source /opt/ros/jazzy/setup.bash
source bone_ws/install/setup.bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
G2=agent_docs/stages/dual_imu_6pus_state_estimation/stage_g2
OUT="$PWD/results/dual_imu_6pus_state_estimation/Stage_G2_verify_$(date +%Y%m%d_%H%M%S)"
python3 -m pytest -q "$G2/tests" agent_docs/stages/dual_imu_6pus_state_estimation/stage_g/tests agent_docs/stages/dual_imu_6pus_state_estimation/stage_e1/test_e1.py
python3 "$G2/replay_g2.py" --out "$OUT/replay" --only g1 g e1 f3_01 f3_02 translation
python3 "$G2/replay_g2.py" --out "$OUT/runtime_replay" --only g1 translation --methods G1 G2 --runtime-budget-ms 8
python3 "$G2/static_filters.py" --out "$OUT/static_filters"
python3 "$G2/benchmark_stop.py" --out "$OUT/stop"
python3 "$G2/simulate_g2.py" --out "$OUT/simulation"
ROS_DOMAIN_ID=121 ROS_LOCALHOST_ONLY=1 python3 "$G2/mock_g2.py" --dynamic --out "$OUT/mock"
python3 "$G2/summarize_g2.py" --root "$OUT"
python3 "$G2/verify_g2.py" --root "$OUT"
```

Mock 是固定编码器 FakeBus 加微小四元数输入，不是辨识过的电机模型。一次 Mock 反馈链中断、另一次完成 4 秒保持；失败记录不删除，不修改原保护。若复现命令失败，应保留并读其真实报告，不循环运行直到通过。

`bone_ws/scripts/run_stage_g2.sh --help` 可查看未来真机入口；本阶段未执行硬件入口。下一次人工实验命令和具体比较方法见人读报告。
