#!/usr/bin/env bash
set -e
TRG_REPO=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
export PATH=/usr/bin:/bin:$PATH
unset LD_PRELOAD LD_LIBRARY_PATH
source /opt/ros/noetic/setup.bash
TRG_OVERLAY="$TRG_REPO/../terrain_sim_ws/ros_overlay/opt/ros/noetic"
cmake -S "$TRG_REPO/cpp/trg_planner" -B "$TRG_REPO/build/core" -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$TRG_REPO/local" -DOpenCV_DIR=/usr/lib/x86_64-linux-gnu/cmake/opencv4
cmake --build "$TRG_REPO/build/core" -j2
cmake --install "$TRG_REPO/build/core"
mkdir -p "$TRG_REPO/../trg_ws/src"
if [ ! -e "$TRG_REPO/../trg_ws/src/trg_planner_ros" ]; then
  ln -s "$TRG_REPO/pipelines" "$TRG_REPO/../trg_ws/src/trg_planner_ros"
fi
export CMAKE_PREFIX_PATH="$TRG_REPO/local:$TRG_OVERLAY:$CMAKE_PREFIX_PATH"
catkin_make -C "$TRG_REPO/../trg_ws" -DPYTHON_EXECUTABLE=/usr/bin/python3 -DCMAKE_BUILD_TYPE=Release -DOpenCV_DIR=/usr/lib/x86_64-linux-gnu/cmake/opencv4 -j2
