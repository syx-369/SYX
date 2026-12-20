#!/usr/bin/env bash
# PPO-v3.1 独立训练第一阶段：Scene 1/4，256 条真实 transition。
# Scene 4 纳入训练后，旧 Scene 4 回合只可作开发诊断，不能再称未见测试。
set -euo pipefail

cd /home/ni/SYX/LRAE
source terrain_graph/scripts/benchmark_env.sh

run_root=/home/ni/SYX/LRAE/terrain_graph/artifacts/ppo_v31/formal_scene1_scene4_seed7200_stage1_20261012
initial=/home/ni/SYX/LRAE/terrain_graph/artifacts/ppo_v31/travel020_multigoal_seed7000_20261011/checkpoints/latest.pt
expected_sha=5d672e48434d85b881b1a4b5e92726e6e8b3d38115ce5c6c90e96fa154b63ce3

if [[ ! -f "${initial}" ]]; then
  echo "缺少冻结初始化 checkpoint: ${initial}" >&2
  exit 2
fi
actual_sha=$(sha256sum "${initial}" | cut -d' ' -f1)
if [[ "${actual_sha}" != "${expected_sha}" ]]; then
  echo "冻结初始化 checkpoint 哈希改变；拒绝启动" >&2
  exit 2
fi
mkdir -p "${run_root}"
if [[ -f "${run_root}/session_pid" ]]; then
  old_pid=$(tr -cd '0-9' < "${run_root}/session_pid")
  if [[ -n "${old_pid}" ]] && kill -0 "${old_pid}" 2>/dev/null; then
    echo "本阶段训练已在运行，PID=${old_pid}" >&2
    exit 3
  fi
fi

printf '%s\n' "$$" > "${run_root}/session_pid"
exec >> "${run_root}/console.log" 2>&1
echo "[$(date --iso-8601=seconds)] PPO-v3.1 stage1 start PID=$$"
echo "run_root=${run_root}"
echo "initial_sha256=${actual_sha}"

set +e
/home/ni/anaconda3/envs/PTV3/bin/python \
  terrain_graph/scripts/train_known_goal_ppo_v3.py \
  --root "${run_root}" \
  --seed 7200 \
  --target-trained-transitions 256 \
  --max-episodes 48 \
  --max-decisions-per-episode 20 \
  --initial-checkpoint "${initial}" \
  --map-fusion cross \
  --update-profile conservative \
  --reward-travel-per-m 0.20 \
  --experiment-tag Goal-PPO-v3.1-scene1-scene4-stage1 \
  --task-config terrain_graph/config/known_goal_scene1_v1.yaml \
  --task-config terrain_graph/config/known_goal_scene4_v1.yaml \
  --task-config terrain_graph/config/known_goal_scene1_train_goal8_6_v1.yaml \
  --task-config terrain_graph/config/known_goal_scene1_train_spawn12_v1.yaml
exit_code=$?
set -e
printf '%s\n' "${exit_code}" > "${run_root}/exit_code"
echo "[$(date --iso-8601=seconds)] PPO-v3.1 stage1 exit=${exit_code}"
exit "${exit_code}"
