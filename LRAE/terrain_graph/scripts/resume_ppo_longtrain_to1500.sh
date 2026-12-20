#!/usr/bin/env bash
# 从已保存的 longtrain latest checkpoint 和未消费 rollout 恢复到 1500 transitions。
set -euo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")/../.."
source terrain_graph/scripts/benchmark_env.sh

run_root="${PWD}"/terrain_graph/artifacts/ppo_v1_longtrain/scene1_seed4777_long
printf '%s\n' "$$" > "${run_root}/resume_1500_session_pid"
exec >> "${run_root}/console.log" 2>&1

echo "[$(date --iso-8601=seconds)] resume PPO longtrain to 1500"
echo "resume_session_pid=$$"

set +e
terrain_graph/scripts/ppo_python.sh \
  terrain_graph/scripts/run_ppo_longtrain.py \
  --root "${run_root}" \
  --parent-checkpoint \
    terrain_graph/artifacts/ppo_v1_qualification/scene1_seed4777/checkpoints/ppo.pt \
  --minimum-transitions 1500 \
  --target-transitions 1500 \
  --minimum-decisions 1000 \
  --minimum-updates 20 \
  --max-episodes 200 \
  --milestone-interval 5
exit_code=$?
set -e
printf '%s\n' "${exit_code}" > "${run_root}/resume_1500_exit_code"
echo "[$(date --iso-8601=seconds)] resume PPO longtrain exit=${exit_code}"
exit "${exit_code}"
