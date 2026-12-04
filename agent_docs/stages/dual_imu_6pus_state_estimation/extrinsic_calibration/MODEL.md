# 双 IMU 两阶段运动学—惯性自标定 V1

所有量使用 m、s、rad；`T_A_C` 把 C 中的坐标映射到 A：`x_A=C_A_C x_C+r_A_C`。B/P 为机械基座/动平台系；IB/IP 为原始 IMU 坐标。求 `T_P_IP=[C,l]` 与 `T_B_IB`。厂家融合 quaternion 不进入本优化，原始 gyro/比力独立按各自有效性使用。

## A：固定基座，用真实 FK 约束 Platform IMU

基座相对惯性世界静止，B 中重力 `g_B` 是未知常向量，不假定机械 B 的 Z 与重力重合。实际 FK 给 `p(t)=p_BP`、`R(t)=R_BP`；不使用参考轨迹。定义：

```
omega_P = vee(R^T Rdot)
alpha_P = d omega_P/dt
A_P = hat(alpha_P)+hat(omega_P)^2
gyro_IP(t_rec) = C^T omega_P(t_rec+delta_A)+bg_P+noise_g
accel_IP(t_rec) = C^T [R^T(pddot-g_B)+A_P l](t_rec+delta_A)+ba_P+noise_a
```

`l` 是从机械 P 原点到 IP 敏感中心的位置，在 P 中表达。刚体加速度包含切向和向心项，不能只用 pddot。上述比力模型包含重力，没有把静止加计均值作为 bias。Base IMU 安装/杆臂均不作为已知参数；固定 Base 的原始 gyro 均值可独立作为其当前零偏候选，但单姿态不能分离 Base accel bias 和重力投影。

参数 16 维：旋转指数坐标 3、l 3、bg 3、ba 3、g_B 3、delta_A 1。采用中心化 gyro 的 Wahba/SVD 初始化 C，均值初始化 bg，安装初值投影后的比力估计重力初方向，l/ba 仅用数值零初值，**不是假定安装值**。时差在 ±80 ms 搜索区间多点初始化，边界命中必须报告；此区间是优化搜索范围，不是设备时差已知范围。

残差按固定工程尺度 gyro=0.004 rad/s、accel=0.08 m/s² 白化，soft-L1 鲁棒非线性最小二乘联合优化。加 `(|g_B|-9.80665)/0.02` 的弱幅值先验；并非当地重力的精确实测。数据 Fisher 不含这条先验，不能用先验补出“数据可观”。这些固定尺度考虑 FK 导数误差，不是 H30 已标定噪声密度。

## 真实逐轴时间与连续轨迹

复用 `SixAxisAsynchronousAligner`，每条记录的六个 RX 时间均保留。选择扫描最早/最晚 RX 中点为评价时刻，对六轴分别用其相邻原始样本离线双侧插值到该时刻；不是把原六轴直接当作同时采样。单轴插值跨度 >60 ms 拒绝，FK 间断 >80 ms 分段，只拟合最长连续段，所有舍弃原因保存。`q=home_stroke+(raw-home_raw)*meters_per_step`，25 mm 映射不重复增加。复用现有 FK，名义几何/轴序不变。

反馈驱动的 p 和 `r=Log(R0^T R)` 分别拟合固定结点的五次 B 样条，默认结点间隔 0.15 s。姿态保持在 <2.5 rad 局部图内，超出则拒绝并要求分段。速度/加速度为连续曲线解析导数，不对 50 Hz 量化 FK 直接作粗糙二阶差分。

`R=R0 Exp(r)`，`omega_P=J_r(r) rdot`，`alpha_P=J_r rddot+Jrdot rdot`；代码解析计算右 Jacobian 和导数，小角用级数，独立世界旋转差分验证符号。样条为非因果离线拟合，只使用编码器，不以惯性残差修改曲线。

IMU 部分帧分别提取有效通道；不使用 quaternion 代替原始 gyro，不填补当前无效观测。默认每四个有效 IMU 样本取一个用于离线优化（约 50 Hz），全量原始消息不修改，200 Hz 采集不降低。可以指定 `--stride 1` 用全量拟合。

拟合窗为连续段内部 15%–65%，验证窗 72%–95%；避免边界和时差外推，留出间隔大于样条局部支撑。两窗独立惯性样本；样条虽由整段独立编码器构建，不能称作独立外部真值。应额外以不同运动/不同平滑尺度检查参数稳定性。

## B：固定内部构型，用两个 IMU 的刚体运动辨识相对变换

`T_IB_IP=[C_I,r_I]`，其中 r_I 从 IB 原点指向 IP 原点，在 IB 中表达。内部 FK `T_B_P` 必须保持不变；世界主动稳定必须由操作者通过现有入口关闭，采集器不会代替机械固定或发送模式指令。IB 作为运动参考，拟合其 gyro/accel 的连续样条。

```
t_B = t_P_record+delta_B
w_IB = gyro_IB-bg_B
alpha_IB = derivative(gyro_IB)
A_IB = hat(alpha_IB)+hat(w_IB)^2
0 = C_I (gyro_IP-bg_P) - (gyro_IB-bg_B)
0 = C_I (accel_IP-ba_P) - (accel_IB-ba_B) - A_IB r_I
```

重力及共同原点平移加速度在同系差分中消去。敏感中心不重合正是 `A_IB r_I`；不能简单平均两颗 IMU。

有可信 A 阶段 bg_P、ba_P 时，将其作为带不确定性的锚，B 阶段估计 C_I、r_I、bg_B、ba_B、delta_B 共 13 维。报告先给条件协方差，再用隐函数一阶灵敏度 `K=-J_B^+ J_anchor` 传播 A 偏置协方差，保存 A/B 交叉协方差。鲁棒权重进入 K，协方差仍是近似条件模型，不代表物理误差覆盖率。

没有 A 的锚时，仅在显式 Base 静止 gyro 偏置先验下估计 `d_g=C_I bg_P-bg_B`、`d_a=C_I ba_P-ba_B`；**不能从 d_a 唯一分离两端 ba**。固定相对 C_I 下，给 ba_P 加任意 u，同时给 ba_B 加 C_I u，差分观测不变。这是三维规范自由度，程序将单独加计 bias 输出 null。不能把任意一端 bias 设零后宣称两端均已标定。

复合关系：

```
T_B_IB = T_B_P T_P_IP inv(T_IB_IP)
delta_(B_record_to_FK) = delta_A - delta_B
```

复合协方差采用 A16/B13 联合协方差，保留共享 A 锚引入的相关性，数值求输出 `[左旋转误差_B, l_B,delta_B_to_FK]` 的 Jacobian。未计入未知实物 FK 几何误差、跨实验温漂和长期偏置变化，必须单列这些缺口。

第二阶段实际程序会先检查整段实际 FK 的平移/姿态变化。0.5 mm/0.5° 是离线刚体模型的使用容差，不是电机保护阈值；超出仍保留诊断残差，但不导出有效相对变换，不修改电机保护。应结合实物锁定方式和反馈量化解释容差，不能把 software Mode0 等同机械刚性锁定。

## Fisher、协方差和可辨识性

数据白化残差 Jacobian J，Fisher 近似 `F=J^T J`。参数尺度归一化后 SVD，用相对 1e-6 阈值报告 rank、谱、条件数、nullspace 投影及参数相关性。完整秩时给 `Cov≈s²(J^T J)^-1`；秩不足时不以伪逆零方差伪装完整协方差，完整 covariance=null，未辨识的正式安装字段=null，数值优化器候选只在 parameters 中留作调试。

旋转需要至少两个非共线角速度方向；杆臂需要三维 `hat(alpha)+hat(omega)^2` 有效激励并与常偏置、重力变化可区分。纯静态不能辨识安装/杆臂/时差，单轴转动不能恢复沿该轴的杆臂。小角度会使重力/ba、杆臂/时间偏差高度相关；代数满秩不能替代有用的参数标准差或不同运动段复现。

时差全部是主机记录与参考轨迹之间的**有效时间对齐参数**。源接口没有设备采样时间；RX、DDS、日志可获得时间、硬件内部滤波和样条导数误差均会耦合，不能将两个 delta 直接命名为已测设备采样时钟差。源码和既有报告的设备时间 unavailable 语义继续保持。

多 IMU 无外部相机自标定的相关原始研究见 [Lee 等，Extrinsic Calibration of Multiple Inertial Sensors from Arbitrary Trajectories](https://arxiv.org/abs/2205.14724)。本实现按上面的刚体方程独立构建；未移植其完整算法，也不把 Kalibr 的相机辅助多 IMU 方法当作本程序已经具备的能力。
