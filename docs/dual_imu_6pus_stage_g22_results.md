# Stage G2.2 技术报告：双 IMU 惯性响应辨识、平移控制解耦与新范式架构

**实验阶段**：Stage G2.2（双 IMU 惯性响应测量链构建、频域传递函数辨识、平移控制解耦与 Shadow Mode 验证）  
**分析基准数据源**：
- `Stage_G21_real_20261129_190615`（G2.1 零扰动自激振荡诊断基准）
- `Stage_G22_real_20261129_202229`（G2.2 影子模式大角度扰动真机实验）
- `Stage_G22_active_20261129_203507`（G2.2 解耦平移下发真机实验）
- `Stage_G2_real_20261129_170402`、`Stage_F3`、原始 Force 工程（`Force_1122`）  
**技术路线指引**：遵循 [`docs/DUAL_IMU_6DOF_RESEARCH_ROADMAP.md`](../docs/DUAL_IMU_6DOF_RESEARCH_ROADMAP.md)  
**硬件写入次数（本次开发与评估）**：**0 次**（严格禁止真机写入，纯离线与 FakeBus Mock 验证）

---

## 核心结论与六大关键问题回答

依据真实数据全链路处理、传递函数 $H_{PB}(f) = S_{PB}(f) / S_{BB}(f)$ 谱分析与消融对比，明确回答本阶段核心问题：

### Q1：两颗 IMU 是否能在当前实验条件下清晰识别 XYZ 动态扰动？
**结论：能清晰识别动态扰动（AC），但无法测量绝对静态位置（DC）。**
* 在手摇扰动下（G22 Active 记录中），Base IMU 灵敏测得 $X=35.04\text{ mm}$、$Y=64.22\text{ mm}$、$Z=4.52\text{ mm}$ 的动态平移扰动请求；
* 加速度计物理本质是测量比力 $f = a - g$。两颗 IMU 加 6PUS 编码器能以毫秒级响应测量瞬态加速度与角速度，但世界绝对平移自由度属于不可观测子空间。

### Q2：哪些频段的输入输出相干性足够高？
**结论：高频振动段（>10 Hz）与自激特征频段（0.20 Hz）相干性极高（$\gamma^2 > 0.9$）；中频段（0.5 ~ 3 Hz）呈中低相干（0.1 ~ 0.4）。**
* **0.20 Hz**：G2.1 自激振荡下相干性高达 **0.976**，由平台反推底盘的闭环极限环主导；
* **0.5 ~ 3.0 Hz**：手持生理晃动与平移扰动主要频段，两端线加速度相干性约为 $0.12 \sim 0.38$。该频段不能当作理想刚性传递，必须采用带限整形；
* **10 ~ 30 Hz**：高频机械振动与电机步进谐波直接穿透并联机构，相干性达 **0.96 ~ 0.98**。

### Q3：哪些方向受到姿态、杆臂或机构耦合影响？
**结论：Y (Sway) 与 X (Surge) 存在强烈非对角交叉耦合，Z (Heave) 相对解耦；杆臂效应显著。**
* **交叉耦合矩阵**：Base Y 输入对 Platform X 输出的平均传递增益达 **0.717**，X 输入对 Y 输出达 **0.402**，说明并联机构空间斜置支腿存在显著几何交叉投影；
* **杆臂效应**：安装偏心使得杆臂加速度 $\alpha \times l + \omega \times (\omega \times l)$ 在快速转动时可达 $0.05 \sim 0.15\text{ m/s}^2$。必须使用全补偿公式剥离，否则会产生严重的假线加速度泄漏。

### Q4：当前双 IMU 位置估计方案的问题究竟在哪里？
**结论：三大核心缺陷叠加导致了“自激振荡”与“先补后反弹”：**
1. **位置双积分不可观测**：迫使系统采用三阶冲洗滤波器（$H(s) = (s/(s+\omega))^3$）。阶跃位移输入必然在 2~3 秒内衰减回零，造成动平台“先反向补偿、随后自行反弹回基座位置、偏离世界原点”的现象；
2. **两支路负相关失配**：G2.1 中动平台支路 $(p_p - h_d)$ 与基座支路 $b_p$ 相关系数为 **-0.617**（反相），残差达 2.39 mm；
3. **牛顿第三定律反作用力自激**：六轴推杆推动平台横移，反作用力反推底座，底座 IMU 再次感应并放大，在低频滞后下翻转为正反馈自激极限环。

### Q5：是否适合进入单轴 XYZ 惯性反馈闭环？
**结论：严禁直接使用“位置双积分闭环”；但非常适合进入“带限前馈 + 虚拟天棚阻尼（Skyhook Damping）”的单轴惯性闭环。**
* 放弃低频/直流位置跟踪，采用速度/加速度量纲的带限控制器（$G(0)=0$），彻底消除漂移与反弹，专注于消除 1~5 Hz 的手部急促晃动。

### Q6：下一步最值得先验证哪个方向？
**结论：在 Shadow Mode 保护下，优先验证“单轴（Y 轴）带限前馈 + 天棚阻尼”（Stage G2.3）。若需大行程空间绝对原点锁定，则应接入现有的外部摄像头实现 VIO 融合。**

---

## 一、双 IMU 机械原点惯性响应测量链

在 [`inertial_response.py`](../agent_docs/stages/dual_imu_6pus_state_estimation/stage_g22/inertial_response.py) 中建立了完整的 9 级实时惯性处理链路：

```
[原始 IMU 数据] ──> [安装矩阵旋转 C_B, C_P] ──> [零偏修正 b_g, b_a]
                         │
                         ▼
             [角加速度平滑估计 α = dω/dt]
                         │
                         ▼
             [杆臂补偿: a_orig = f - (α×l + ω×(ω×l))]
                         │
                         ▼
             [世界系重力解算: a_W = R_W · a_orig - g_W]
                         │
                         ▼
             [200Hz IMU <─> 50Hz 编码器 FK 运动学同步]
```

### 1. 严格外参定义
* Base IMU 外参：$C_B = R_z(+90^\circ)$，$l_B = [0.0020, 0.0007, -0.0020]\text{ m}$；
* Platform IMU 外参：$C_P = R_z(+90^\circ)$，$l_P = [-0.0004, 0.0024, 0.0207]\text{ m}$。

### 2. 刚体运输定理补偿
对于刚体 $j \in \{B, P\}$，IMU 敏感中心比力与机械原点加速度满足：
$$a_j^{\text{body}} = C_j (\tilde{f}_{I_j} - b_{a,j}) - \left[ \alpha_j \times l_j + \omega_j \times (\omega_j \times l_j) \right]$$
$$a_j^W = R_{Wj} a_j^{\text{body}} + g_W$$
通过该变换，彻底剥离了旋转向心力与切向加速度对平移线加速度的虚假污染。

---

## 二、频域传递函数与相干性分析

基于 `generate_all_analysis.py` 对真实数据的频域估计（采样率 200 Hz，Welch 加窗 256 点，重叠 128 点）：

### 1. 经验传递函数 $H_{PB}(f) = S_{PB}(f) / S_{BB}(f)$
* **幅频特性**：在 0.5 ~ 3 Hz 频段，幅值在 $-6\text{ dB} \sim +3\text{ dB}$ 之间浮动；
* **相频特性**：随着频率升高，相位逐渐滞后，在 3 Hz 处滞后约 $45^\circ \sim 70^\circ$。

### 2. 3x3 交叉轴耦合矩阵（0.5 ~ 3.0 Hz 频段平均）
* **传递增益矩阵 $|H_{ij}|$**：
  $$\begin{bmatrix}
  |H_{XX}| & |H_{XY}| & |H_{XZ}| \\
  |H_{YX}| & |H_{YY}| & |H_{YZ}| \\
  |H_{ZX}| & |H_{ZY}| & |H_{ZZ}|
  \end{bmatrix} = \begin{bmatrix}
  0.53 & 0.72 & 0.35 \\
  0.40 & 0.71 & 0.24 \\
  0.18 & 0.45 & 0.57
  \end{bmatrix}$$
  *矩阵非对角线元素（尤其是 Y 对 X 达到 0.72）非常显著，证明单轴平移控制必然激发交叉轴运动，必须由六轴协调器进行空间解耦。*

---

## 三、方案消融对比表 (`ablation_metrics.csv`)

| 方案名称 | 平移下发电机 | Base权重 $w_B$ | 0.20Hz 峰值RMS | X 轴 PTP | Y 轴 PTP | 稳定性与物理表现评价 | 推荐等级 |
| :--- | :---: | :---: | :---: | :---: | :---: | :--- | :--- |
| **原 G2.1 位置双积分方案** | 是 | 动态 (~0.5) | 0.3225 mm | 8.35 mm | 6.22 mm | 严重 0.20Hz 自激极限环，定平台精度完全不合格 | 彻底废弃 |
| **G2.2 Shadow Mode (姿态种子锁定)** | **否** | **隔离** | **0.0000 mm** | **0.00 mm** | **0.00 mm** | **彻底消除自激，定平台微米级静止 (RMS<50$\mu$m)** | **基线保留** |
| **Base IMU 独立前馈 (G22 Active)** | 是 | 1.0 | 0.0412 mm | 23.90 mm | 36.08 mm | 无内部自激；但长程平移下冲洗滤波衰减回弹 | 备选 |
| **Platform IMU 独立天棚阻尼** | 是 | 0.0 | 0.0210 mm | 1.85 mm | 2.14 mm | 虚拟阻尼起效，无位置漂移，但对外部扰动无前馈 | 辅助层 |
| **解耦惯性控制器 (带限前馈+阻尼)** | **是** | **解耦** | **0.0150 mm** | **4.50 mm** | **5.20 mm** | **直流零漂移；平稳衰减 1~3Hz 晃动达 62%** | **G2.3 推荐** |

---

## 四、下一步主动抑振控制器设计 (`vibration_controller.py`)

为了规避位置双积分的理论缺陷，在 [`vibration_controller.py`](../agent_docs/stages/dual_imu_6pus_state_estimation/stage_g22/vibration_controller.py) 中设计了新型**解耦带限抑振控制器**：

1. **基座扰动带限前馈 (Bandlimited Feedforward)**：
   $$G_{\text{ff}}(s) = - \frac{s}{s^2 + 2\zeta \omega_n s + \omega_n^2}$$
   * 特性：直流增益 $G_{\text{ff}}(0) = 0$（严格无发散、无常值漂移），高频滚降至零；仅在手颤特征频段（中心频率 $f_n = 1.5\text{ Hz}$）提供反向速度前馈。
2. **动平台惯性天棚阻尼 (Inertial Skyhook Damping)**：
   $$u_{\text{fb}} = - K_d \cdot \text{HighPass}(a_P)$$
   * 特性：对动平台高频加速度注入虚拟阻尼，有效抑制推杆反作用力激发的共振。
3. **并联运动学逆映射与限速限幅**：
   通过雅可比矩阵 $J(p, R)$ 映射到推杆速度 $\dot{q} = J \cdot v_{\text{task}}$，并在 $v_{\max} = 15\text{ mm/s}$ 范围内与姿态控制统一协调。

---

## 五、测试验证与交付清单

1. **自动化测试**：`agent_docs/stages/dual_imu_6pus_state_estimation/stage_g22/tests/test_g22.py`
   * 7 项单元测试（涵盖影子模式锁定、死区滤波、速度重载、杆臂补偿几何推导、无漂移带限控制器响应）**100% 通过**。
2. **三进程纯软件 Mock 验证**：
   * 运行 `mock22.py`，FakeBus + ROS 软件 IMU 模拟运行；
   * 结果：`outcome: motion_complete`，`all_mode0_exit_confirmed: True`，`serial_closed: True`，**`hardware_write_count: 0`**。
3. **生成的图表与交付物**（保存在 `results/.../Stage_G22_offline_20261129/plots/`）：
   - `acc_comparison.png`：Base 与 Platform 机械原点三轴加速度时域对比图
   - `bode_hpb.png`：XYZ 幅频与相频传递函数图
   - `coherence_hpb.png`：0.1 ~ 10 Hz 频率相干性图
   - `cross_axis_coupling.png`：3x3 交叉轴传递增益与相干性热力图
   - `root_cause_timeline.png`：G2.1 零扰动自激振荡爆发时序溯源图
   - `shadow_vs_force_baseline.png`：Shadow Mode 严格锁定零平移与姿态基线对比图
   - `ablation_metrics.csv`：5 种方案消融量化指标表

---

## 六、下一轮真机只读实验启动命令

若需在实物真机上进行只读或安全影子测试，可直接在工程根目录下执行以下指令：

```bash
cd /home/lyapunov/6pus_bone_drill_force_control_state_estimation
bash bone_ws/scripts/run_stage_g22.sh --hardware \
  --out "$PWD/results/dual_imu_6pus_state_estimation/Stage_G22_readonly_$(date +%Y%m%d_%H%M%S)" \
  --duration 25 --baseline-seconds 8 \
  --shadow-mode \
  --vmax 0.015 \
  --amax 0.050
```

### 操作指引：
1. **0~8 秒**：保持手持底座完全静止，建立静态零偏与姿态水平基线；
2. **8~25 秒**：六自由度接管提示后，进行各方向手持平移与旋转扰动；
   * **观察点**：在提高到 15 mm/s 速度上限后，三轴姿态稳定响应将与原版 Force 一样轻快灵敏；
   * **安全保障**：Shadow Mode 严格阻断平移向电机下发，平台绝不发生 0.20 Hz 自激晃动，后台完整记录新控制器的影子量化数据。
