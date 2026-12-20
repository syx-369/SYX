#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")/.."
source scripts/benchmark_env.sh
unset CONDA_PREFIX
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 LP_NUM_THREADS=5
export ROS_MASTER_URI=http://localhost:$1 DISPLAY=:$2
port=$1
if ! command -v Xvfb >/dev/null && [ -x artifacts/nav3d/tools/Xvfb ]; then XVFB=${XVFB:-artifacts/nav3d/tools/Xvfb}; fi
shift 2
"${XVFB:-Xvfb}" "$DISPLAY" -screen 0 2048x1152x24 -nolisten tcp -noreset &
x=$!
roscore -p "$port" > "$1/replay_master.log" 2>&1 &
master=$!
trap 'kill -INT "$master" 2>/dev/null || true; kill "$x" 2>/dev/null || true' EXIT
sleep 2
kill -0 "$master"
kill -0 "$x"
python3 scripts/replay_directional_rviz.py "$@"
