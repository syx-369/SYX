#!/usr/bin/env bash
# Scene 1 已知终点 PPO 实时可视化：Gazebo + RViz + 最终目标标记。
# 用法：bash run_known_goal_visual_demo.sh [全新回合目录] [checkpoint] [seed]
set -euo pipefail

demo_script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
demo_project_root="$(cd "${demo_script_dir}/../.." && pwd)"
demo_run_dir="${1:-${demo_project_root}/terrain_graph/artifacts/known_goal_ppo_v1/scene1_visual_$(date +%Y%m%d_%H%M%S)}"
demo_checkpoint="${2:-${demo_project_root}/terrain_graph/artifacts/known_goal_ppo_v1/scene1_warmstart_ppo_short_rosenvfix_20261010/checkpoints/latest.pt}"
demo_seed="${3:-8802}"

if [[ -e "${demo_run_dir}" ]]; then
    echo "拒绝覆盖已有回合目录：${demo_run_dir}" >&2
    exit 2
fi
if [[ ! -f "${demo_checkpoint}" ]]; then
    echo "找不到冻结 PPO checkpoint：${demo_checkpoint}" >&2
    exit 2
fi
if [[ -z "${DISPLAY:-}" ]] || ! xset q >/dev/null 2>&1; then
    echo '当前终端无法连接 X11 图形会话；请在桌面会话中启动。' >&2
    exit 2
fi

source "${demo_script_dir}/benchmark_env.sh"
export ROS_HOSTNAME=localhost
export ROS_MASTER_URI=http://localhost:11311
demo_runner_pid=''
demo_marker_pid=''
demo_rviz_pid=''
demo_cleanup() {
    if [[ -n "${demo_marker_pid}" ]]; then
        kill "${demo_marker_pid}" 2>/dev/null || true
        wait "${demo_marker_pid}" 2>/dev/null || true
    fi
    if [[ -n "${demo_rviz_pid}" ]]; then
        kill "${demo_rviz_pid}" 2>/dev/null || true
        wait "${demo_rviz_pid}" 2>/dev/null || true
    fi
    if [[ -n "${demo_runner_pid}" ]] && kill -0 "${demo_runner_pid}" 2>/dev/null; then
        kill -INT "${demo_runner_pid}" 2>/dev/null || true
        wait "${demo_runner_pid}" 2>/dev/null || true
    fi
}
trap demo_cleanup EXIT INT TERM

/usr/bin/python3 "${demo_script_dir}/run_known_goal_episode.py" \
    --policy goal_ppo --checkpoint "${demo_checkpoint}" \
    --seed "${demo_seed}" --run-dir "${demo_run_dir}" \
    --gui --max-wall-time 1500 &
demo_runner_pid=$!

demo_deadline=$((SECONDS + 240))
while [[ ! -f "${demo_run_dir}/goal_frame_calibration.json" ]]; do
    if ! kill -0 "${demo_runner_pid}" 2>/dev/null; then
        wait "${demo_runner_pid}"
        exit 2
    fi
    if (( SECONDS >= demo_deadline )); then
        echo '等待目标 map 坐标校准超时。' >&2
        exit 2
    fi
    sleep 0.5
done

/usr/bin/python3 "${demo_script_dir}/show_known_goal_markers.py" \
    --run-dir "${demo_run_dir}" --world-x 12 --world-y 12 --radius 1.5 &
demo_marker_pid=$!
rviz -d "${demo_project_root}/terrain_graph/config/known_goal_live.rviz" &
demo_rviz_pid=$!
echo "Gazebo + RViz 已启动；绿色圆点为最终目标，圆圈为 1.5 m 到达范围。"
echo "实时回合目录：${demo_run_dir}"
wait "${demo_runner_pid}"
