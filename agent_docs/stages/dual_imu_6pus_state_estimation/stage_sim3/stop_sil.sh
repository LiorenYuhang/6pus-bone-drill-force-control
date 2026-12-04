#!/usr/bin/env bash
# Stage Sim-3 One-Click Safe Stop Script
set -euo pipefail

OUT_DIR="${1:-}"
if [[ -n "$OUT_DIR" && -d "$OUT_DIR/deploy_run/control" ]]; then
  echo '{"reason":"operator_stop_script"}' >"$OUT_DIR/deploy_run/control/stop_request.json"
  echo "Wrote stop_request.json to $OUT_DIR/deploy_run/control/stop_request.json"
  sleep 2.0
fi

if [[ -n "$OUT_DIR" && -f "$OUT_DIR/sil_pids.txt" ]]; then
  while read -r pid; do
    if [[ -n "$pid" ]] && kill -0 "$pid" 2>/dev/null; then
      kill -INT "$pid" 2>/dev/null || true
    fi
  done <"$OUT_DIR/sil_pids.txt"
fi

# Clean up any leftover SIL daemon processes (never kills unrelated user processes)
pkill -INT -f "stage_sim3/sim_hardware_daemon.py" 2>/dev/null || true
pkill -INT -f "stage_sim3/run_deploy.py" 2>/dev/null || true
echo "SIL stop signal sent cleanly."
