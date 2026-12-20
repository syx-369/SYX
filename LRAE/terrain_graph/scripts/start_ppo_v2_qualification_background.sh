#!/usr/bin/env bash
# 固定 Scene 1、固定 seed 的 PPO-v2 300～500 transition 短资格训练。
set -euo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")/../.."
source terrain_graph/scripts/benchmark_env.sh

run_root="${PWD}"/terrain_graph/artifacts/ppo_v2_qualification/scene1_seed4777
initial=${run_root}/checkpoints/initial.pt
mkdir -p "${run_root}"

if [[ ! -f "${initial}" ]]; then
  echo "缺少 PPO-v2 初始 checkpoint: ${initial}" >&2
  exit 2
fi
if [[ -f "${run_root}/session_pid" ]]; then
  old_pid=$(tr -cd '0-9' < "${run_root}/session_pid")
  if [[ -n "${old_pid}" ]] && kill -0 "${old_pid}" 2>/dev/null; then
    echo "资格训练已经运行，PID=${old_pid}" >&2
    exit 3
  fi
fi

printf '%s\n' "$$" > "${run_root}/session_pid"
exec >> "${run_root}/console.log" 2>&1
echo "[$(date --iso-8601=seconds)] PPO-v2 qualification start PID=$$"

set +e
terrain_graph/scripts/ppo_python.sh \
  terrain_graph/scripts/run_ppo_v2_qualification.py \
  --root "${run_root}" \
  --initial-checkpoint "${initial}" \
  --target-transitions 400 \
  --max-episodes 50
exit_code=$?
set -e
printf '%s\n' "${exit_code}" > "${run_root}/exit_code"
echo "[$(date --iso-8601=seconds)] PPO-v2 qualification exit=${exit_code}"
exit "${exit_code}"
