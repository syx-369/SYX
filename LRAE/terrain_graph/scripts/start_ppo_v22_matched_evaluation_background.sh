#!/usr/bin/env bash
set -euo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")/../.."
source terrain_graph/scripts/benchmark_env.sh

root="${PWD}"/terrain_graph/artifacts/ppo_v22_matched_eval/scene1_5x3_settle2_coldstart_repaired
mkdir -p "${root}"
if [[ -f "${root}/session_pid" ]]; then
  old_pid=$(tr -cd '0-9' < "${root}/session_pid")
  if [[ -n "${old_pid}" ]] && kill -0 "${old_pid}" 2>/dev/null; then
    echo "PPO-v2.2 匹配评估已经运行，PID=${old_pid}" >&2
    exit 3
  fi
fi
printf '%s\n' "$$" > "${root}/session_pid"
exec >> "${root}/console.log" 2>&1
echo "[$(date --iso-8601=seconds)] PPO-v2.2 three-way matched evaluation start PID=$$"

set +e
terrain_graph/scripts/ppo_python.sh \
  terrain_graph/scripts/run_ppo_v2_matched_evaluation.py \
  --variant v22 \
  --root "${root}" \
  --primary-checkpoint \
    terrain_graph/artifacts/ppo_v22_qualification/scene1_seed4777_attempt2/checkpoints/latest.pt \
  --v1-checkpoint \
    terrain_graph/artifacts/ppo_v1_longtrain/scene1_seed4777_long/checkpoints/final.pt \
  --episodes-per-policy 5 \
  --initial-settle-sim 2
exit_code=$?
set -e
printf '%s\n' "${exit_code}" > "${root}/exit_code"
echo "[$(date --iso-8601=seconds)] PPO-v2.2 matched evaluation exit=${exit_code}"
exit "${exit_code}"
