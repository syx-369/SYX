#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
root=$PWD
unset CONDA_PREFIX
export PYTHONNOUSERSITE=1
if [[ ${1:-all} != trg ]]; then
 (
 source LRAE/terrain_graph/scripts/benchmark_env.sh
 catkin_make -C "$root/lrae_ws" -DPYTHON_EXECUTABLE=/usr/bin/python3 -DCMAKE_BUILD_TYPE=Release -j2
 )
fi
if [[ ${1:-all} != lrae ]]; then
 bash TRG-planner/shellscripts/build_local.sh
fi
