# 双 IMU 与 6PUS 闭链约束误差辨识与融合优化

2026-12-04 · 离线研究

- [研究报告](REPORT_CN.md)
- [算法、辨识、评测与定向检查程序](../../agent_docs/stages/dual_imu_6pus_state_estimation/closure_error_study_20261204/)
- [本轮结果目录](../../results/dual_imu_6pus_state_estimation/closure_error_study_20261204/)

## 运行

在当前工程根目录使用 Bash。需要 Python 3、NumPy、SciPy、Matplotlib、PyYAML，以及工程现有的 ROS 2 Python 依赖。复算读取当前仓库的运动学、原始纯算法控制器、历史版本代码和归档数据。所有程序只写入命令指定的输出目录。

```bash
study=agent_docs/stages/dual_imu_6pus_state_estimation/closure_error_study_20261204
source "$study/env.sh"
out="results/dual_imu_6pus_state_estimation/closure_error_recompute_$(date +%Y%m%d_%H%M%S)"
mkdir "$out"

python3 "$study/check_models.py" --out "$out/model_checks.json"
python3 "$study/identify.py" --out "$out/identification"
python3 "$study/real_identify.py" --out "$out/real_identification"
python3 "$study/benchmark.py" --out "$out/open_loop" --mc 16 --workers 7
selection="$out/open_loop/selection.json"
python3 "$study/historical.py" --out "$out/historical" --selection "$selection" --workers 4
python3 "$study/ablation.py" --out "$out/ablation" --selection "$selection"
python3 "$study/force_study.py" --out "$out/closed_loop" --selection "$selection" --workers 5
```

`--workers` 可以调小以减少并发负载。开环、历史重放和闭环的 `--resume` 可在输入、选择文件和设置完全一致时复用已完成的输出。运行历史和闭环前先生成 `selection.json`，该文件只使用合成开发工况。历史重放读取原始 IMU 和对应编码器，不读取观察器估计作为输入。导入的闭环入口为原有离线仿真程序，Force 动作只作用于内存模型。

## 结果文件

| 文件 | 内容 |
| --- | --- |
| `model_checks.json` | 逐轴时间因果性、FK 数值导数、固定偏差与联合协方差检查 |
| `identification/identification.json` | 受控多姿态正反返回、SVD、按姿态留出与方向参数区间 |
| `real_identification/real_identification.json` | 历史稳态访问、近同编码器反向配对、时间偏移敏感度和跨会话转移 |
| `historical/historical.json` | 各会话同输入复算、采样覆盖和两秒分块平方差；同目录 NPZ 留存 FK 和代理残差 |
| `open_loop/selection.json` | 三个开发轨迹的损失、设置与选择 |
| `open_loop/open_loop.json` | 独立真值仿真完整分轴指标、各 Monte Carlo 种子和配对区间 |
| `open_loop/comparison.csv` | 所有工况和方法的统一评分 |
| `open_loop/*_paired_errors.npz` | 固定工况逐查询误差，`query_ns` 为共同因果时间 |
| `ablation/ablation.json` | 四个固定留出工况上的单因素消融 |
| `closed_loop/closed_loop.json` | 原 Force 参数、真值姿态和位移、恢复、频响和失败 |
| `closed_loop/*.npz` | 成功闭环分支的时序、真值位置、姿态误差、执行力与限幅 |

结果目录中的日志记录各入口的执行情况。含 `initial_attempt` 的文件保留首次执行错误，最终指标以对应完成的 JSON 为准。
