#!/usr/bin/env bash
# 冻结资格批次串行启动，避免 Gazebo/ROS 进程互扰。
set -euo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")/../.."
source terrain_graph/scripts/benchmark_env.sh

run_root="${PWD}"/terrain_graph/artifacts/known_goal_v31_guard_hold_qualification_20261013
if [[ ! -f "${run_root}/protocol.json" ]]; then
  echo "缺少冻结协议，拒绝启动" >&2
  exit 2
fi
if [[ -f "${run_root}/session_pid" ]]; then
  old_pid=$(tr -cd '0-9' < "${run_root}/session_pid")
  if [[ -n "${old_pid}" ]] && kill -0 "${old_pid}" 2>/dev/null; then
    echo "资格批次已在运行，PID=${old_pid}" >&2
    exit 3
  fi
fi

printf '%s\n' "$$" > "${run_root}/session_pid"
exec >> "${run_root}/console.log" 2>&1
echo "[$(date --iso-8601=seconds)] guard-hold qualification start PID=$$"

set +e
/usr/bin/python3 terrain_graph/scripts/run_known_goal_v31_guard_hold_qualification.py
exit_code=$?
set -e
printf '%s\n' "${exit_code}" > "${run_root}/exit_code"
echo "[$(date --iso-8601=seconds)] guard-hold qualification exit=${exit_code}"
exit "${exit_code}"
