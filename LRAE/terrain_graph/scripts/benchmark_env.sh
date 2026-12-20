#!/usr/bin/env bash
# Greedy-Terrain-v1 跨场景 benchmark 的统一运行环境。
#
# 目的是让 12 个正式 run 使用完全一致、可复现的 ROS / Gazebo 解析路径，
# 不依赖交互式 shell 的个人配置。本脚本只设置查找路径，不改任何算法参数。
#
# 用法：source benchmark_env.sh

_lrae_flags=$-
set +u

# ROS Noetic 的 Python 节点和二进制均按 Ubuntu 20.04 系统环境构建。
# 交互式 shell 可能由 Conda 把 Python 3.11 和其动态库放到最前；此时
# spawn_model/controller_spawner 会在启动阶段忙等，Scout 根本不会生成。
# 固定为资格核验已经验证过的系统工具链，并从干净的动态库路径重新叠加。
export PATH=/opt/ros/noetic/bin:/usr/local/bin:/usr/bin:/bin
export PYTHONNOUSERSITE=1
unset LD_LIBRARY_PATH

source /opt/ros/noetic/setup.bash
# 默认布局为 <workspace>/src/LRAE。也可指定 LRAE_WS。
_lrae_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
_lrae_ws="${LRAE_WS:-$(dirname "$(dirname "$_lrae_root")")}"
if [[ -z "${LRAE_WS:-}" && -d "$_lrae_root/../lrae_ws/src" ]]; then
    _lrae_ws="$(cd "$_lrae_root/../lrae_ws" && pwd)"
fi
if [[ -f "$_lrae_ws/devel/setup.bash" ]]; then
    source "$_lrae_ws/devel/setup.bash"
fi
if [[ -d "$_lrae_ws/ros_overlay/opt/ros/noetic" ]]; then
    _lrae_overlay="$_lrae_ws/ros_overlay/opt/ros/noetic"
    export CMAKE_PREFIX_PATH="$_lrae_overlay:${CMAKE_PREFIX_PATH:-}"
    export ROS_PACKAGE_PATH="$_lrae_overlay/share:${ROS_PACKAGE_PATH:-}"
    export LD_LIBRARY_PATH="$_lrae_overlay/lib:${LD_LIBRARY_PATH:-}"
    unset _lrae_overlay
fi
export ROS_PACKAGE_PATH="$_lrae_root:${ROS_PACKAGE_PATH:-}"
export GAZEBO_MODEL_PATH="$_lrae_root/simworld/models${GAZEBO_MODEL_PATH:+:$GAZEBO_MODEL_PATH}"
unset _lrae_root _lrae_ws
if [[ "$_lrae_flags" == *u* ]]; then set -u; fi
unset _lrae_flags
# 留空表示不回退到在线数据库；缺失资产应表现为本地硬失败而非长时间阻塞。
export GAZEBO_MODEL_DATABASE_URI=""

export MPLCONFIGDIR="${MPLCONFIGDIR:-/tmp/lrae-matplotlib}"

# 刻意不把 terrain_graph/src 前置到 PYTHONPATH：catkin 的 devel 空间已经提供
# terrain_graph 包（含生成的 terrain_graph.msg），源码目录会遮蔽 msg 子模块并
# 让所有节点以 ModuleNotFoundError 退出。单元测试才需要 PYTHONPATH=src。
