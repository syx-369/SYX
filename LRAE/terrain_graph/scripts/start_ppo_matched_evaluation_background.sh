#!/usr/bin/env bash
# 后台启动 Scene 1 的 PPO / Legal-Random 10+10 公平分层评估。
set -euo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")/../.."
source terrain_graph/scripts/benchmark_env.sh

run_root="${PWD}"/terrain_graph/artifacts/ppo_v1_matched_eval/scene1_finalpt_10x2_20260922
if [[ -d "${run_root}" && -n "$(find "${run_root}" -mindepth 1 -maxdepth 1 -print -quit)" ]]; then
  echo "拒绝覆盖已有正式评估目录: ${run_root}" >&2
  exit 2
fi
mkdir -p "${run_root}"

printf '%s\n' "$$" > "${run_root}/session_pid"
exec >> "${run_root}/console.log" 2>&1

echo "[$(date --iso-8601=seconds)] matched evaluation start"
echo "run_root=${run_root}"
echo "session_pid=$$"

set +e
terrain_graph/scripts/ppo_python.sh \
  terrain_graph/scripts/run_ppo_matched_evaluation.py \
  --root "${run_root}" \
  --checkpoint \
    terrain_graph/artifacts/ppo_v1_longtrain/scene1_seed4777_long/checkpoints/final.pt \
  --episodes-per-policy 10 \
  --base-seed 4777 \
  --settle-seconds 10
exit_code=$?
set -e
printf '%s\n' "${exit_code}" > "${run_root}/exit_code"
echo "[$(date --iso-8601=seconds)] matched evaluation exit=${exit_code}"
exit "${exit_code}"
