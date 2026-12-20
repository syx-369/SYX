#!/usr/bin/env bash
set -e
export TRG_ROS_PORT=${TRG_ROS_PORT:-11327}
export TRG_RANDOM_SEED=${TRG_RANDOM_SEED:-42}
source "$(dirname "${BASH_SOURCE[0]}")/local_env.sh"
exec roslaunch -p "$TRG_ROS_PORT" trg_planner_ros live_demo.launch map:="${1:-mountain}" rviz:="${2:-true}" autoplay:="${3:-true}" speed:="${4:-0.3}"
