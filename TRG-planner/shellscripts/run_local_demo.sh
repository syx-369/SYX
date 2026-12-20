#!/usr/bin/env bash
set -e
source "$(dirname "${BASH_SOURCE[0]}")/local_env.sh"
exec roslaunch -p "${TRG_ROS_PORT:-11325}" trg_planner_ros local_demo.launch map:="${1:-indoor}" rviz:="${2:-true}"
