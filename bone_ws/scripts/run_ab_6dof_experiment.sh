#!/usr/bin/env bash
# Interactive A/B/C experiment runner for +/-10 deg 3-axis manual disturbance.
# A: Original Force (mode3_dual_imu)
# B: Original Force + M kinematic fusion only (mode3_m_task_space --fusion-only)
# C: M + 6-DoF pose & velocity-damping Force (mode3_m_task_space)
set -eo pipefail
if (( $# < 3 || $# > 4 )) || [[ $1 != A && $1 != B && $1 != C ]] || [[ $3 != --confirm-active && $3 != --dry-run ]]; then
    echo "Usage: $0 A|B|C NEW_OUTPUT_DIR --confirm-active|--dry-run [MAX_SECONDS]" >&2
    exit 2
fi
mode=$1
out=$(realpath -m -- "$2")
mode_flag=$3
max_seconds=${4:-300}
[[ ! -e "$out" ]] || { echo "Choose a new output directory: $out" >&2; exit 2; }
repo=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)

if [[ $mode_flag == --confirm-active ]]; then
    base=/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B32028000-if00
    platform=/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B0B029000-if00
    motor=/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0
    for port in "$base" "$platform" "$motor"; do
        [[ -c $port ]] || { echo "Missing device $port" >&2; exit 1; }
        if fuser -s "$(readlink -f -- "$port")"; then
            echo "Device already in use: $port" >&2
            exit 1
        fi
    done
fi

source /opt/ros/jazzy/setup.bash
source "$repo/bone_ws/install/setup.bash"
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-77}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

log_file="/tmp/pus6_ab_console_$$.log"
: > "$log_file"

echo "============================================================"
echo "6PUS 双 IMU 主动稳定 A/B/C 真机实验 [实验 $mode] ($mode_flag)"
echo "输出目录: $out"
echo "扰动目标: 自然、连续的三轴组合人工扰动（目标约各轴 ±10°）"
echo "============================================================"
echo ">>> [阶段 1/5] 启动控制进程，请保持基座静止，等待 Mode 3 确认与初始状态记录..."

if [[ $mode == A ]]; then
    if [[ $mode_flag == --confirm-active ]]; then
        ros2 run pus6_force_control mode3_dual_imu \
            --hardware --hardware-qualified --three-process --start-imus \
            --duration-seconds "$max_seconds" --output-dir "$out" >"$log_file" 2>&1 &
    else
        ros2 run pus6_force_control mode3_dual_imu \
            --dry-run --three-process \
            --duration-seconds "$max_seconds" --output-dir "$out" >"$log_file" 2>&1 &
    fi
elif [[ $mode == B ]]; then
    if [[ $mode_flag == --confirm-active ]]; then
        ros2 run pus6_force_control mode3_m_task_space \
            --fusion-only --repo-root "$repo" --hardware --hardware-qualified --start-imus \
            --duration-seconds "$max_seconds" --output-dir "$out" >"$log_file" 2>&1 &
    else
        ros2 run pus6_force_control mode3_m_task_space \
            --fusion-only --repo-root "$repo" --dry-run \
            --duration-seconds "$max_seconds" --output-dir "$out" >"$log_file" 2>&1 &
    fi
else
    if [[ $mode_flag == --confirm-active ]]; then
        ros2 run pus6_force_control mode3_m_task_space \
            --repo-root "$repo" --hardware --hardware-qualified --start-imus \
            --duration-seconds "$max_seconds" --output-dir "$out" >"$log_file" 2>&1 &
    else
        ros2 run pus6_force_control mode3_m_task_space \
            --repo-root "$repo" --dry-run \
            --duration-seconds "$max_seconds" --output-dir "$out" >"$log_file" 2>&1 &
    fi
fi
ctrl_pid=$!

cleanup() {
    if kill -0 "$ctrl_pid" 2>/dev/null; then
        touch "$out/stop_request.json" 2>/dev/null || true
        kill -INT "$ctrl_pid" 2>/dev/null || true
        wait "$ctrl_pid" 2>/dev/null || true
    fi
}
trap cleanup EXIT

# Wait for MODE3_CONFIRMED or early exit
confirmed=0
for _ in $(seq 1 150); do
    if ! kill -0 "$ctrl_pid" 2>/dev/null; then
        echo "错误：控制进程提前退出，日志如下：" >&2
        cat "$log_file" >&2
        exit 2
    fi
    if grep -q "MODE3_CONFIRMED" "$log_file" 2>/dev/null; then
        confirmed=1
        break
    fi
    sleep 0.1
done
if (( ! confirmed )); then
    echo "错误：等待 MODE3_CONFIRMED 超时，正在安全停止..." >&2
    exit 2
fi

echo ">>> 已确认六轴进入 Mode 3，正在保持静止 2 秒以记录初始基准..."
sleep 2

python3 -c "import json, time; print(json.dumps({'event':'disturbance_prompt','ns':time.monotonic_ns(),'mode':'$mode'}))" >> "$out/operator_events.jsonl"
echo ""
echo ">>> [阶段 2/5] 请开始施加自然、连续的三轴组合人工扰动（目标幅度约各轴 ±10°）！"
echo ">>> [阶段 3/5] 由您自行决定晃动动作与持续时间；准备停止扰动时请按 [Enter] 键..."
read -r _ || true

python3 -c "import json, time; print(json.dumps({'event':'disturbance_stop_prompt','ns':time.monotonic_ns(),'mode':'$mode'}))" >> "$out/operator_events.jsonl"
echo ""
echo ">>> [阶段 4/5] 请立即停止扰动并保持基座静止！正在记录平台恢复过程（30 秒）..."
sleep 30

python3 -c "import json, time; print(json.dumps({'event':'finish_requested','ns':time.monotonic_ns(),'mode':'$mode'}))" >> "$out/operator_events.jsonl"
echo ">>> [阶段 5/5] 正在平滑结束实验、保存数据并确认六轴回到 Mode 0..."
touch "$out/finish_request.json"

set +e
wait "$ctrl_pid"
rc=$?
set -e
trap - EXIT

echo ">>> 控制台摘要："
tail -n 10 "$log_file"
[[ -d "$out" ]] && mv -f "$log_file" "$out/console.log" || rm -f "$log_file"
python3 - "$out" "$rc" <<'PY'
import json, sys
from pathlib import Path
out = Path(sys.argv[1])
rc = int(sys.argv[2])
report_path = out / 'motion_child_report.json'
if report_path.exists():
    r = json.loads(report_path.read_text())
    print(f"结果: outcome={r.get('outcome')}, all_mode3_confirmed={r.get('all_mode3_confirmed')}, all_mode0_exit_confirmed={r.get('all_mode0_exit_confirmed')}, hardware_write_count={r.get('hardware_write_count')}")
else:
    print("警告：未生成 motion_child_report.json")
sys.exit(rc)
PY
