# A08.7 真机验证实验方案与冻结配置说明

**日期：** 2026-12-03  
**目录：** `docs/dual_imu_6pus_antigravity_a087_20261203/`  
**状态：** 代码与参数已冻结并完成离线 Dry-Run 校验；等待操作员现场执行真机人工扰动与基座轻推采集。

---

## 一、为何未由 AI 自动执行真机运行

本轮 A08.7 明确要求 **3 轮多轴组合人工扰动 + 1 轮静止对照 + 1 轮轻推基座实验**。虽然 NUC13 物理串口（`/dev/ttyACM0`, `/dev/ttyACM1`, `/dev/ttyUSB0`）已连接，但人工扰动平台与轻推基座必须由现场实验员在安全限位下物理操作，且 AI 不应擅自驱动实机电机或脱离人工监护启动硬件运行。

---

## 二、冻结算法与对照组（禁止现场调参）

全部配置已冻结于 [a087_estimator.py](file:///home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_antigravity_a087_20261203/a087_estimator.py) 的 `A087FrozenConfig`：
1. **移除项**：已移除在线 `Bias Comp` 与固定 `+12 ms` 前视补偿；不引入视觉或其他传感器。
2. **四个同口径对照组**（统一在 `consume_ns` 严格因果 `state_age` 口径下评估，相同目标批次与轴样本）：
   - `encoder_cv`：编码器恒速外推基线。
   - `dual_gyro`：双陀螺中点法旋转传播（保留）。
   - `platform_acc`：单平台加速度计 + 基座静止重力先验。
   - `v32_adaptive`：高通滤波基座检测器 $\alpha_B \in [0, 1]$ 自适应切换 + 静止期（`w_cv < 0.2`）关闭 `state_age` 外推并保留 `w_cv / w_rot` 门控。
3. **新增 6-DOF 正运动学参考指标**：在 [a087_analyze.py](file:///home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_antigravity_a087_20261203/a087_analyze.py) 中同步输出相对未来编码器批次 `FK(q_meas)` 的 3D 位置（mm）与 3D 姿态（mrad）参考误差。**注意：该指标为运动学正解参考，不替代独立外部动捕真值。**

---

## 三、A08.7 现场采集规程（5 场只读 Shadow 试验）

沿用 A08.6 定时收尾入口（`OFF 4s / ON 24s / OFF 8s`，固定时间结束，不要求连续静止 4 秒，保持 Shadow 只读、不修改 PID/LADRC）：

1. **Run 1（静止对照，24s ON）**：全程不触碰平台与基座，用于验证静止 `w_cv < 0.2` 门控。
2. **Run 2–4（三轮多轴组合人工扰动，24s ON）**：听到桌面提示后施加持续 $\ge 15\text{ s}$ 的多轴旋转+平移组合人工扰动（保证 $N_{\text{eff}} \ge 10$ 个 1s 区块）。
3. **Run 5（轻推基座实验，24s ON）**：在安全限位内轻晃/轻推基座支架，用于验证高通检测器 $\alpha_B \to 1$ 响应与双端差分切换。

现场授权执行命令模板（需现场操作员确认安全后执行）：
```bash
cd /home/lyapunov/6pus_bone_drill_force_control_state_estimation
export OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
# 依次采集 5 场（static, dyn1, dyn2, dyn3, base_push）
PUS6_REAL1_STEP1_AUTH=REAL1_STEP1_SHADOW_AUTHORIZED python3 \
  agent_docs/stages/dual_imu_6pus_state_estimation/ccsv_online_v2_2_a086/run_a086.py \
  --out results/dual_imu_6pus_state_estimation/ccsv_a087_live_run1_static
```

采集完成后运行冻结离线分析脚本（自动输出每轮 RMSE、MAE、Bias、P95、平稳区块自助法 95% CI、$N_{\text{eff}}$ 与 6-DOF FK 参考误差）：
```bash
cd /home/lyapunov/6pus_bone_drill_force_control_state_estimation/docs/dual_imu_6pus_antigravity_a087_20261203
python3 a087_analyze.py --sessions <SESSION_IDS>
```
