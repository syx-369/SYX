#!/usr/bin/env bash
# Scene 2/4 冻结资格验证：串行运行，避免 ROS/Gazebo 互相干扰。
set -euo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")/../.."
source terrain_graph/scripts/benchmark_env.sh

run_root="${PWD}"/terrain_graph/artifacts/known_goal_v31_stage1_validation_20261013
if [[ ! -f "${run_root}/protocol.json" ]]; then
  echo "缺少已冻结验证协议，拒绝启动" >&2
  exit 2
fi
if [[ -f "${run_root}/session_pid" ]]; then
  old_pid=$(tr -cd '0-9' < "${run_root}/session_pid")
  if [[ -n "${old_pid}" ]] && kill -0 "${old_pid}" 2>/dev/null; then
    echo "验证已在运行，PID=${old_pid}" >&2
    exit 3
  fi
fi

printf '%s\n' "$$" > "${run_root}/session_pid"
exec >> "${run_root}/console.log" 2>&1
echo "[$(date --iso-8601=seconds)] v3.1 stage1 validation start PID=$$"

set +e
/usr/bin/python3 terrain_graph/scripts/run_known_goal_v31_stage1_validation.py
exit_code=$?
set -e
printf '%s\n' "${exit_code}" > "${run_root}/exit_code"
echo "[$(date --iso-8601=seconds)] v3.1 stage1 validation exit=${exit_code}"
exit "${exit_code}"
