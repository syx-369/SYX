#!/usr/bin/env bash
# Greedy-Terrain-v1 跨场景 benchmark 的统一运行环境。
#
# 目的是让 12 个正式 run 使用完全一致、可复现的 ROS / Gazebo 解析路径，
# 不依赖交互式 shell 的个人配置。本脚本只设置查找路径，不改任何算法参数。
#
# 用法：source benchmark_env.sh

set -u

# ROS Noetic 的 Python 节点和二进制均按 Ubuntu 20.04 系统环境构建。
# 交互式 shell 可能由 Conda 把 Python 3.11 和其动态库放到最前；此时
# spawn_model/controller_spawner 会在启动阶段忙等，Scout 根本不会生成。
# 固定为资格核验已经验证过的系统工具链，并从干净的动态库路径重新叠加。
export PATH=/opt/ros/noetic/bin:/usr/local/bin:/usr/bin:/bin
unset LD_LIBRARY_PATH

source /opt/ros/noetic/setup.bash
source /home/ni/SYX/lrae_ws/devel/setup.bash

# lrae_ws/ros_overlay 保存当前系统缺少的 ros_controllers 运行时包。
# 仅 source lrae_ws/devel/setup.bash 不会串联这个手工 overlay；若漏掉以下
# 三条路径，gazebo_ros_control 虽然能启动 controller_manager，但 pluginlib
# 找不到 JointStateController / JointVelocityController，Scout 无法执行速度指令。
_lrae_ros_overlay=/home/ni/SYX/lrae_ws/ros_overlay/opt/ros/noetic
export CMAKE_PREFIX_PATH="${_lrae_ros_overlay}${CMAKE_PREFIX_PATH:+:${CMAKE_PREFIX_PATH}}"
export ROS_PACKAGE_PATH="${_lrae_ros_overlay}/share${ROS_PACKAGE_PATH:+:${ROS_PACKAGE_PATH}}"
export LD_LIBRARY_PATH="${_lrae_ros_overlay}/lib${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"
unset _lrae_ros_overlay

# scout_v2.xacro 依赖 velodyne_description，它位于 LRAE 工作空间之外。
# catkin 的 setup.bash 不会串联两个独立工作空间，所以显式追加。
# libgazebo_ros_velodyne_*.so 已随系统 ROS 安装，无需额外插件路径。
export ROS_PACKAGE_PATH="${ROS_PACKAGE_PATH}:/home/ni/wildprom/src"

# Scene 1-4 的 world 引用本地模型；这些目录由
# simworld/tools/prepare_lrae_gazebo_assets.sh 从本地 Git 对象准备，
# 不访问在线 model database。
export GAZEBO_MODEL_PATH="/home/ni/SYX/LRAE/simworld/models:/home/ni/SYX/lrae_ws/supplementary_models:/home/ni/SYX/lrae_ws/osrf_models${GAZEBO_MODEL_PATH:+:${GAZEBO_MODEL_PATH}}"
# 留空表示不回退到在线数据库；缺失资产应表现为本地硬失败而非长时间阻塞。
export GAZEBO_MODEL_DATABASE_URI=""

export MPLCONFIGDIR="${MPLCONFIGDIR:-/tmp/lrae-matplotlib}"

# 刻意不把 terrain_graph/src 前置到 PYTHONPATH：catkin 的 devel 空间已经提供
# terrain_graph 包（含生成的 terrain_graph.msg），源码目录会遮蔽 msg 子模块并
# 让所有节点以 ModuleNotFoundError 退出。单元测试才需要 PYTHONPATH=src。
