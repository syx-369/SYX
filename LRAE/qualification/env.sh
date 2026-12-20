#!/usr/bin/env bash
# 本次核验专用环境；不修改系统 ROS 或其他工作空间。
export PATH=/opt/ros/noetic/bin:/usr/local/bin:/usr/bin:/bin
unset LD_LIBRARY_PATH
source /home/ni/SYX/lrae_ws/devel/setup.bash
export CMAKE_PREFIX_PATH=/home/ni/SYX/lrae_ws/ros_overlay/opt/ros/noetic:$CMAKE_PREFIX_PATH
export ROS_PACKAGE_PATH=/home/ni/SYX/lrae_ws/ros_overlay/opt/ros/noetic/share:$ROS_PACKAGE_PATH
export LD_LIBRARY_PATH=/home/ni/SYX/lrae_ws/ros_overlay/opt/ros/noetic/lib:$LD_LIBRARY_PATH
export GAZEBO_MODEL_PATH=/home/ni/SYX/LRAE/simworld/models:/home/ni/SYX/lrae_ws/supplementary_models:/home/ni/SYX/lrae_ws/osrf_models
export GAZEBO_MODEL_DATABASE_URI=
