#!/usr/bin/env bash
set -eo pipefail
source /home/ni/SYX/LRAE/terrain_graph/scripts/benchmark_env.sh
export ROS_HOSTNAME=localhost
export GAZEBO_MASTER_URI=http://localhost:11464
export ROS_MASTER_URI=http://localhost:11463
demo_root=/home/ni/SYX/LRAE/terrain_graph/artifacts/visual_edges_20261219_030219
demo_run="$demo_root/episode"
export ROS_LOG_DIR="$demo_root/ros_logs"
mkdir -p "$ROS_LOG_DIR"
demo_children=()
demo_cleanup() {
    for demo_pid in "${demo_children[@]}"; do
        kill -INT "$demo_pid" 2>/dev/null || true
    done
}
trap demo_cleanup EXIT INT TERM
/usr/bin/python3 /home/ni/SYX/LRAE/terrain_graph/scripts/run_known_goal_episode.py \
  --task-config /home/ni/SYX/LRAE/terrain_graph/config/known_goal_scene1_v1.yaml \
  --policy goal_ppo_v3 \
  --checkpoint /home/ni/SYX/LRAE/terrain_graph/artifacts/known_goal_v31_guard_hold_qualification_20261013/frozen/after.pt \
  --seed 7602 --gazebo-seed 7602 --map-fusion cross \
  --reward-travel-per-m 0.2 --initial-settle-sim-s 30 \
  --run-dir "$demo_run" --gui --max-wall-time 1500 &
demo_runner=$!
demo_children+=("$demo_runner")
while [[ ! -f "$demo_run/goal_frame_calibration.json" ]]; do
    if ! kill -0 "$demo_runner" 2>/dev/null; then
        wait "$demo_runner"
        exit 2
    fi
    sleep 0.5
done
/usr/bin/python3 /home/ni/SYX/LRAE/terrain_graph/scripts/visualize_goal_subgoal_decisions.py \
  --run-dir "$demo_run" --output-dir "$demo_root/figures" \
  --timeout-wall 1500 --trajectory-source monitor > "$demo_root/overlay.log" 2>&1 &
demo_children+=("$!")
/usr/bin/python3 /home/ni/SYX/LRAE/terrain_graph/scripts/visualize_goal_subgoal_decisions.py \
  --run-dir "$demo_run" --output-dir "$demo_root/figures" \
  --execution-path-only > "$demo_root/path_display.log" 2>&1 &
demo_children+=("$!")
rviz -d /home/ni/SYX/LRAE/terrain_graph/config/goal_dynamic_subgoal_edges.rviz \
  > "$demo_root/rviz.log" 2>&1 &
demo_children+=("$!")
echo "READY: Gazebo + RViz; episode=$demo_run"
wait "$demo_runner"
echo "FINISHED: episode summary saved."
