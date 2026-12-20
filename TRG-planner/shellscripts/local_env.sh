#!/usr/bin/env bash
# Source this file for the isolated SYX reproduction workspace.
TRG_REPO=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
export PATH=/usr/bin:/bin:$PATH
unset LD_PRELOAD LD_LIBRARY_PATH ROS_HOSTNAME
source /opt/ros/noetic/setup.bash
source "$TRG_REPO/../trg_ws/devel/setup.bash"
TRG_OVERLAY="$TRG_REPO/../terrain_sim_ws/ros_overlay/opt/ros/noetic"
export LD_LIBRARY_PATH="$TRG_OVERLAY/lib:$TRG_OVERLAY/lib/x86_64-linux-gnu:$LD_LIBRARY_PATH"
export ROS_PACKAGE_PATH="$TRG_OVERLAY/share:$ROS_PACKAGE_PATH"
export ROS_MASTER_URI="http://127.0.0.1:${TRG_ROS_PORT:-11325}"
export ROS_IP=127.0.0.1
export ROS_HOME="$TRG_REPO/evidence/ros_home"
export ROS_LOG_DIR="$TRG_REPO/evidence/ros_logs"
mkdir -p "$ROS_HOME" "$ROS_LOG_DIR"
