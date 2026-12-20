#!/usr/bin/env bash
set -euo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")/../.."
source terrain_graph/scripts/benchmark_env.sh

root="${PWD}"/terrain_graph/artifacts/ppo_v22_coldstart_qualification/scene1_20x_seed8501_settle2
mkdir -p "${root}"
printf '%s\n' "$$" > "${root}/session_pid"
exec >> "${root}/console.log" 2>&1
echo "[$(date --iso-8601=seconds)] PPO-v2.2 cold-start qualification start PID=$$"

set +e
/usr/bin/python3 terrain_graph/scripts/run_ppo_v22_coldstart_qualification.py \
  --root "${root}" \
  --checkpoint terrain_graph/artifacts/ppo_v22_qualification/scene1_seed4777_attempt2/checkpoints/latest.pt \
  --episodes 20 \
  --base-seed 8501 \
  --initial-settle-sim 2 \
  --inter-run-settle-wall 5
exit_code=$?
set -e
printf '%s\n' "${exit_code}" > "${root}/exit_code"
echo "[$(date --iso-8601=seconds)] PPO-v2.2 cold-start qualification exit=${exit_code}"
exit "${exit_code}"
