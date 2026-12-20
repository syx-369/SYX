#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")/.."
source scripts/benchmark_env.sh
scene=$1
out=$(realpath -m "$2")
mkdir -p "$out"
export ROS_MASTER_URI=http://localhost:$3 GAZEBO_MASTER_URI=http://localhost:$(($3+1))
export ROS_HOSTNAME=localhost ROS_LOG_DIR="$out/logs" OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export LRAE_DIRECTION_KAPPA=0.5
case "$scene" in
1) task=config/known_goal_scene1_v1.yaml;;
2) task=config/known_goal_scene2_visual.yaml;;
summit) task=config/known_goal_scene2_summit.yaml;;
*) exit 2;;
esac
[ ! -e "$out/episode" ] || exit 2
roscore -p "$3" > "$out/master.log" 2>&1 &
master=$!
trap 'kill -INT "$master" 2>/dev/null || true' EXIT
sleep 2
kill -0 "$master"
printf "%s\n" "$LRAE_DIRECTION_KAPPA" > "$out/kappa.txt"
rosparam set /use_sim_time true
/opt/ros/noetic/lib/rosbag/record --lz4 -O "$out/navigation.bag" /base_pose_ground_truth /terrain_graph/informative_graph /terrain_graph/execution_state /terrain_graph/greedy_target > "$out/record.log" 2>&1 &
bag=$!
/opt/ros/noetic/lib/rosbag/record --lz4 -O "$out/sensors.bag" /registered_point_cloud /plane_OccMap /laser_odom_init > "$out/sensors.log" 2>&1 &
sensors=$!
trap 'kill -INT "$bag" "$sensors" 2>/dev/null || true; wait "$bag" || true; wait "$sensors" || true; kill -INT "$master" 2>/dev/null || true' EXIT
python3 scripts/run_known_goal_episode.py --task-config "$task" --policy "${5:-baseline}" --seed "$4" --gazebo-seed "$4" --run-dir "$out/episode" --initial-settle-sim-s 12 --goal-dwell-hold-sim-s 3 --max-wall-time 1300 --checkpoint artifacts/known_goal_v31_guard_hold_qualification_20261013/frozen/after.pt --reward-travel-per-m 0.2 > "$out/launch.log" 2>&1
