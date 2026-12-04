# ESKF V1 数学模型与可实现边界

本阶段只处理离线日志。数学完整模型使用经过测量的外参；现有实物没有这些外参，因此真实结果不能标成完整惯性平移融合。`model.py` 的 21 维已标定模型与 `degraded.py` 的 12 维可辨识降级模型分别管理，不用单位阵/零杆臂填缺项。结果见 RESULTS.md，入口见 README.md。

## 1. 坐标、状态和测量

`T_AB` 把 B 坐标转换到 A，`R=R_BP` 把平台机械系 P 的向量转换到基座机械系 B；`p=p_BP` 是 P 原点在 B 的位置。世界系 W 只用于推导和合成真值，不是要估计的世界定位状态。

两颗 IMU 系为 IB、IP，安装旋转 `C_B=C_B_IB`、`C_P=C_P_IP`；敏感中心在各自机械系的位置为 `l_B,l_P`。C 和 l 为独立外参，不是厂家四元数。陀螺/加计原始偏置定义在各自传感器坐标系，单位 rad/s、m/s²：

```
Omega = C_B (g_B_meas - b_gB)
omega_P = C_P (g_P_meas - b_gP)
f_B = C_B (a_B_meas - b_aB)
f_P = C_P (a_P_meas - b_aP)
```

厂家融合 quaternion 不是独立 gyro/accel，也不作为本滤波器的额外姿态观测。未知安装旋转时，不能把 gyro/accel 分量直接放进机械 B/P。

为避免对嘈杂陀螺求角加速度，采用研究报告第 5 章与附录 A 的敏感中心端点参数化：

```
d = R_WB^T (p_WIP - p_WIB) = p + R l_P - l_B
w = R_WB^T (v_WIP - v_WIB)
x = (d,w,R,b_gB,b_gP,b_aB,b_aP)
delta_x = [delta_d,delta_w,delta_theta_B,delta_bgB,delta_bgP,delta_baB,delta_baP]  (21)
R_true = Exp(delta_theta_B^) R_hat
```

这里 `w` 是运输速度，**不是**机械原点的坐标导数 pdot。代码偏置块排列与原研究报告不同，以上顺序为程序权威顺序，所有 F/G/H/CSV 均遵循它。

## 2. 双 IMU 传播与重力/杆臂

刚体关系为 `a_WIj=a_Wj+R_Wj(alpha_j × l_j+omega_j ×(omega_j ×l_j))`。同一时刻比力关系 `R_Wj f_j=a_WIj-g_W`。对 d,w 求导并相减，**共同重力向量抵消**，得到：

```
d_dot = w - Omega × d
w_dot = R f_P - f_B - Omega × w
R_dot = -Omega^ R + R omega_P^
b_gj_dot = n_bgj,  b_aj_dot = n_baj
```

不存在“两端加速度直接平均”或分别从传感器 z 分量减 9.8 的步骤。重力抵消要求正确安装旋转、相对旋转、单位和同步；失准会泄漏重力。杆臂没有丢失，而是进入状态定义与机械输出：

```
p = d - R l_P + l_B
v = pdot = w - Omega × d - (R omega_P - Omega) × (R l_P)
omega_rel_B = R omega_P - Omega
```

对机械 p 二次求导即出现 `-2 Omega×pdot - alpha_B×p - Omega×(Omega×p)` 等非惯性项。端点参数化无需在传播中显式差分 alpha，也没有把它们漏掉。`mechanical()` 同时提供到 `[p,theta_B,v,omega_rel_B]` 的 12×21 Jacobian；其全列有限差分测试通过。输出协方差另含瞬时 gyro 测量协方差对 v/omega 的贡献，假定瞬时测量与当前误差状态独立，仅是近似。

名义积分采用 d/w 中点与 `R_next=Exp(-Omega*dt) R Exp(omega_P*dt)`，分步最大 10 ms。中点的 R 来自半步两端指数，不对 Euler 角积分。

## 3. 21×21 误差矩阵 F

记 `B=-Omega^`、`A=R f_P`、`U=R C_P`，未列块为零，块均为 3×3：

|行|非零列及数值|
|---|---|
|delta_d|d:B；w:I；bgB:`-d^ C_B`|
|delta_w|w:B；theta:`-A^`；bgB:`-w^ C_B`；baB:C_B；baP:`-U`|
|delta_theta|theta:B；bgB:C_B；bgP:`-U`|
|四组 bias|确定性导数为零，随机游走另加|

例如 `delta(-Omega×d)=-Omega^ delta_d-d^ C_B delta_bgB`；`delta(R f_P)=-(R f_P)^ delta_theta-R C_P delta_baP`。姿态采用 **B 表达的左误差**，不能照搬右误差的符号。程序用独立的扰动状态传播中心差分检查了所有 21 列。

过程白噪声顺序 `[n_gB,n_gP,n_aB,n_aP,n_bgB,n_bgP,n_baB,n_baP]`，共 24 维。前四组 G 的非零行：

```
G_imu = [ -d^ C_B      0       0       0
          -w^ C_B      0       C_B    -U
            C_B       -U       0       0
                       0_(12x12)          ]
G_bias = [0_(9x12); I_12]
```

同一 Base gyro 噪声同时进入 d/w/theta，`L=G Qc G^T` 一般非对角，代码保留交叉项。bias 游走各自独立，其系数是先验，不能从一段 E0 宣称辨识。

连续与离散协方差：`Phi=exp(F dt)`，`Qd=int_0^dt exp(F tau)L exp(F^T tau) d tau`。V1 数值近似：

```
Phi = I + F dt + 0.5 F² dt²
M = I + 0.5 F dt
Qd = M L M^T dt + (F L F^T) dt³/12
P_minus = Phi P_plus Phi^T + Qd
```

Qd 是半正定项之和，展开到 dt³ 与冻结 F,L 的积分一致。它不是任意丢弃交叉项的对角 Q；仍为小步近似，不保证长间隔精度。缺失或超过 25 ms 的惯性通道不无条件沿用上一有效值。双 gyro 有效但 accel 缺失时，继续 gyro 姿态/运输项传播，将差分比力视为未知零均值过程先验并增加 w 的噪声，不把缺失加计当零比力导致假自由落体。gyro 不全时再进入未知输入预测。两者均输出 missing_propagation。

## 4. FK 观测、H 与更新

复用现有 6PUS FK、P-US 几何与腿序 ID1..6。每轴原始依据为 raw_steps：

`q=0.050+(raw_steps-1000)*25e-6 m`，1000 steps 对应 q=50 mm，不重复加 25 mm。几何仍为 CAD 名义模型，未改实物参数或原实验。

一次编码器组只更新一次，不把同一 q 的 FK 与腿长作为两个独立观测，也不在每个 200 Hz 输出时重复更新相同 FK。

```
z_p = p_FK,  z_R = R_FK
h_p = d - R l_P + l_B, h_R = R
y = [z_p-h_p; Log(z_R R_hat^T)]
H_pose = [I 0 (R l_P)^ 0_(3x12)
          0 0    I       0_(3x12)]
```

H 的每一列也通过有限差分。几何局部 Jacobian `delta_q=J [delta_p;delta_theta_B]` 及 `S=J^-1` 复用离线基线。测量模型为：

```
Sigma_q = Cov_E0_steps*meters_per_step² + I*(LSB²/12)
Sigma_pose0 = S Sigma_q S^T + diag((0.10mm)²*I3,(0.10deg)²*I3)
Sigma_pose = Sigma_pose0 + S diag((qdot_i*age_i)²) S^T
```

LSB 独立均匀分布、位姿 floor 和年龄误差的统计独立性均为建模假设，不是实际绝对误差测量。qdot 只用已到达的本轴前后两次值。固定几何偏差/固定时间偏差不是白噪声，膨胀协方差不能校准它们。

```
S_y = H P_minus H^T + Sigma_pose
NIS = y^T S_y^-1 y
K = P_minus H^T S_y^-1
delta_x_hat = K y
P0 = (I-KH) P_minus (I-KH)^T + K Sigma_pose K^T
```

完整已标定模型的 pose NIS 阈值为 22.457744（6 自由度 99.9% 名义值）；拒绝时记录先验创新并保持预测，不把观测更新后的残差当精度。dual_fk 消融关闭 gate 和年龄膨胀；其他输入和时序相同。噪声参数不按各 M1 方向分别整定。

加法注入 d/w/bias，姿态 `R_plus=Exp(delta_theta_hat)R_minus`。左误差重置采用 SO(3) 左 Jacobian `J_l(delta_theta_hat)`，一阶为 `I+0.5 delta_theta_hat^`；`P_plus=J_reset P0 J_reset^T`。指数残差有限差分检查了正号，不能使用右误差的负号。

## 5. 无实测外参时的可辨识降级模型

真实配置中 C_B,C_P,l_B,l_P 全为 null。M1 条件拟合的 C_P 候选只作诊断，留出残差较大且 Base 没有独立转动，不写入 estimator。因此真实数据不启用上述 21 维端点加速度传播，也不把零杆臂解释成测量结果。

降级名义状态为 `(p,v,R,omega_rel_B)`，误差 12 维 `[dp,dv,dtheta_B,domega_B]`。它是统一 ESKF 中的可实现路径，不冒称完整端点模型：

```
p_dot=v, v_dot=unknown acceleration
R_dot=omega^ R, omega_dot=unknown angular acceleration
F_pv=I; F_theta,theta=omega^; F_theta,omega=I
```

CV 平移预测由 FK 修正；不能把这一部分称为加速度计惯性平移融合。平移加速度、角加速度过程密度分别取 0.20 m/s²/√Hz、0.50 rad/s²/√Hz，均为固定工程先验。FK pose 更新采用对应的 6×12 H，Joseph、指数注入、左误差重置与完整模型一致。

首轮真实回放发现，将条件不成立的 Gaussian 先验硬门限直接用于降级模型，会连续拒绝正常 FK 并丢失锚点。此实际失败保留在 v1。最终降级模型使用固定 nu=5 的 Student-t 单步 IRLS：先计算原始 NIS，`weight=min(1,(nu+6)/(nu+NIS))`，再用 `Sigma_pose/weight` 更新，不二元丢弃方向和位置锚点。记录原始/有效 NIS 与 weight。这是近似重尾鲁棒处理，不宣称精确 Student-t 后验或统计标定。完整已标定模型仍保持原 NIS 拒绝策略；控制系统没有变化。

增加 cv_fk（同样的 CV、FK、重尾策略，但完全不使用 gyro）作消融，避免将运动学预测的效果误归因于双 IMU。

原始 gyro 去 E0 零偏后，范数与未知安装旋转无关。任意 R,C 有：

```
abs(||gP_corrected||-||gB_corrected||) <= ||omega_rel_B||
||omega_rel_B|| <= ||gP_corrected||+||gB_corrected||
```

因此双 gyro 能提供**带噪的标量转速区间**，不能提供机械方向。预测范数在区间内不更新；在区间外，用最近边界的残差和 `H_omega=omega^T/||omega||` 作近似高斯 ESKF 更新。方向由 FK 的旋转序列约束；零方向不从范数虚构初始化。该区间更新不是精确非高斯截断分布，也不是标定后的 gyro 向量传播。

每条新 Platform gyro 只触发一次，Base 用有界因果最近值。方差含两端 E0 gyro 样本协方差迹、0.01 rad/s 未建模振动余量及 `.5*age_seconds` 的时间不齐余量；这些余量不是实测上界。低于 3×静态样本标准差量级的范数不更新，避免静止时把噪声范数的正偏当成真实旋转；scalar NIS 阈值为 16。Platform-only 基线将 Base 范数视为 0，明确包含固定基座假设。

此模式只输出 E0 gyro bias 候选，不在线声称辨识四组 bias；accel bias 为 unavailable。metadata 另存一阶自相关下的均值协方差近似和未观测 gyro bias 随机游走先验。内部 12×12 协方差条件于范数/FK/名义几何模型，不包含已辨识的安装/杆臂不确定性；不能包装成 21×21 全状态可观测协方差。real dual_no_fk 无法在机械系初始化/传播完整惯性状态，输出 UNAVAILABLE，绝不用一条静止直线代替惯性漂移对照。五方法完整对照及额外 CV 消融在已知外参的合成数据中运行。

## 6. 时间、状态与评价

因果事件按各条消息的主机 monotonic 可获得时间排序；先用上一时段可用输入传播，再接入当前消息。Slots 对每个通道分别检查 covariance[0]、有限值、时效；部分无效不污染另一有效通道，也不无条件填补。FK 复用 SixAxisAsynchronousAligner 的 subscriber 因果模式，来源 RX 及 callback 时间均不得晚于查询。输出使用 Base 原始时间轴约 200 Hz，publish_stamp 是离线实际计算时间，不假称在线延迟。

逐轴 RX 是主机完成代理，不是设备采样；测量 epoch 选择可获得时间，保留每轴年龄和扫描跨度。**V1 未实现历史延迟回放**：年龄协方差是近似，不能宣称补偿了固定 160 ms 或未知设备时差。offline_linear 模式可以使用未来 IMU/FK，两侧来源和 noncausal 标记明确保存，不能作为因果性能。

原 UnifiedState 不变：state_stamp、publish_stamp、p、R、coordinate v、spatial omega、12×12 输出协方差、data_age、quality、measurement_validity。`unified_at()` 转换 dense NPZ 到原接口。完整内部协方差另存 21×21；降级另存 12×12，布局在 metadata 声明。初始化前不输出假的有效位姿，缺测传播、退化、失效与正常用现有 StateQuality 表达。

所有 FK 创新先于更新记录，分接受与拒绝；与 FK 的一致性不是独立精度。合成真值只能支持指定模型下的软件数学验证。D435I/AprilTag 的现有视觉接口保持 independent_evaluation_only，本轮未读作滤波或拟合输入；当前双板有效机械参考仍 unavailable。

## 7. 参考与原实现对应

研究报告第 5、7、8 章及附录 A 提供端点模型、左误差与识别边界；本实现增加 raw-sensor 安装旋转、FK pose 观测映射、PSD 离散近似和明确降级分支。没有把报告中仿真假设的杆臂作为实物值。

SO(3) 微分、误差注入/重置参考 [Joan Solà, Quaternion kinematics for the error-state Kalman filter](https://arxiv.org/abs/1711.02508)。代码还用有限差分验证符号，未仅凭引用接受公式。FK、SO(3)、raw_steps 转换、数据读取和现有统一/视觉契约均从相邻 offline_kinematic_baseline 复用，未修改原模块。
