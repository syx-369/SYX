#!/usr/bin/env bash
# 修复后长时闭环协议下的 PPO-v2.2 Scene 1 短资格训练。
set -euo pipefail

cd /home/ni/SYX/LRAE
export ROS_DISTRO=noetic
export ROS_HOSTNAME=localhost
export ROS_MASTER_URI=http://localhost:11311
source terrain_graph/scripts/benchmark_env.sh

run_root=/home/ni/SYX/LRAE/terrain_graph/artifacts/ppo_v22_repaired_qualification/scene1_seed4777_400t_run3
initial=/home/ni/SYX/LRAE/terrain_graph/artifacts/ppo_v22_qualification/scene1_seed4777/checkpoints/initial.pt
mkdir -p "${run_root}"
if [[ ! -f "${initial}" ]]; then
  echo "缺少 PPO-v2.2 初始 checkpoint: ${initial}" >&2
  exit 2
fi
if [[ -f "${run_root}/session_pid" ]]; then
  old_pid=$(tr -cd '0-9' < "${run_root}/session_pid")
  if [[ -n "${old_pid}" ]] && kill -0 "${old_pid}" 2>/dev/null; then
    echo "修复协议 PPO-v2.2 资格训练已经运行，PID=${old_pid}" >&2
    exit 3
  fi
fi

printf '%s\n' "$$" > "${run_root}/session_pid"
exec >> "${run_root}/console.log" 2>&1
echo "[$(date --iso-8601=seconds)] repaired PPO-v2.2 qualification start PID=$$"

set +e
/home/ni/anaconda3/envs/PTV3/bin/python \
  terrain_graph/scripts/run_ppo_v2_qualification.py \
  --variant v22 \
  --episode-profile long_horizon_repair \
  --root "${run_root}" \
  --initial-checkpoint "${initial}" \
  --target-transitions 400 \
  --max-episodes 30
exit_code=$?
set -e
printf '%s\n' "${exit_code}" > "${run_root}/exit_code"
echo "[$(date --iso-8601=seconds)] repaired PPO-v2.2 qualification exit=${exit_code}"
exit "${exit_code}"
