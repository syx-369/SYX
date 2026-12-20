#!/usr/bin/env bash
# 由 tmux 或 setsid/nohup 启动；脚本内部保持 Python runner 为前台子进程。
set -euo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")/../.."
source terrain_graph/scripts/benchmark_env.sh

artifact_parent="${PWD}"/terrain_graph/artifacts/ppo_v1_longtrain
base_name=scene1_seed4777_long
mkdir -p "${artifact_parent}"

run_root="${artifact_parent}/${base_name}"
if [[ -d "${run_root}" && -n "$(find "${run_root}" -mindepth 1 -maxdepth 1 -print -quit)" ]]; then
  suffix=2
  while [[ -e "${artifact_parent}/${base_name}_$(printf '%02d' "${suffix}")" ]]; do
    suffix=$((suffix + 1))
  done
  run_root="${artifact_parent}/${base_name}_$(printf '%02d' "${suffix}")"
fi
mkdir -p "${run_root}"

printf '%s\n' "${run_root}" > "${artifact_parent}/LATEST_RUN.txt"
printf '%s\n' "$$" > "${run_root}/session_pid"
exec >> "${run_root}/console.log" 2>&1

echo "[$(date --iso-8601=seconds)] PPO longtrain background start"
echo "run_root=${run_root}"
echo "session_pid=$$"

set +e
terrain_graph/scripts/ppo_python.sh \
  terrain_graph/scripts/run_ppo_longtrain.py \
  --root "${run_root}" \
  --parent-checkpoint \
    terrain_graph/artifacts/ppo_v1_qualification/scene1_seed4777/checkpoints/ppo.pt \
  --minimum-transitions 1500 \
  --target-transitions 2000 \
  --minimum-decisions 1000 \
  --minimum-updates 20 \
  --max-episodes 200 \
  --milestone-interval 5
exit_code=$?
set -e
printf '%s\n' "${exit_code}" > "${run_root}/exit_code"
echo "[$(date --iso-8601=seconds)] PPO longtrain background exit=${exit_code}"
exit "${exit_code}"
