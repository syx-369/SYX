#!/usr/bin/env bash
set -euo pipefail

cd /home/ni/SYX/LRAE
source terrain_graph/scripts/benchmark_env.sh

run_root=/home/ni/SYX/LRAE/terrain_graph/artifacts/ppo_v22_qualification/scene1_seed4777_attempt2
initial=/home/ni/SYX/LRAE/terrain_graph/artifacts/ppo_v22_qualification/scene1_seed4777/checkpoints/initial.pt
mkdir -p "${run_root}"
if [[ ! -f "${initial}" ]]; then
  echo "缺少 PPO-v2.2 初始 checkpoint: ${initial}" >&2
  exit 2
fi
if [[ -f "${run_root}/session_pid" ]]; then
  old_pid=$(tr -cd '0-9' < "${run_root}/session_pid")
  if [[ -n "${old_pid}" ]] && kill -0 "${old_pid}" 2>/dev/null; then
    echo "PPO-v2.2 资格训练已经运行，PID=${old_pid}" >&2
    exit 3
  fi
fi
printf '%s\n' "$$" > "${run_root}/session_pid"
exec >> "${run_root}/console.log" 2>&1
echo "[$(date --iso-8601=seconds)] PPO-v2.2 qualification start PID=$$"

set +e
/home/ni/anaconda3/envs/PTV3/bin/python \
  terrain_graph/scripts/run_ppo_v2_qualification.py \
  --variant v22 \
  --root "${run_root}" \
  --initial-checkpoint "${initial}" \
  --target-transitions 400 \
  --max-episodes 50
exit_code=$?
set -e
printf '%s\n' "${exit_code}" > "${run_root}/exit_code"
echo "[$(date --iso-8601=seconds)] PPO-v2.2 qualification exit=${exit_code}"
exit "${exit_code}"
