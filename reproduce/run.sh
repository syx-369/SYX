#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
root=$PWD
case "${1:-}" in
  replay1|replay2)
    exec bash LRAE/paper/figures/rviz_3d_20261219/replay.sh "${1: -1}" "${2:-1}" "${3:-grid}";;
  scene1|scene2)
    unset CONDA_PREFIX
    export LRAE_GRAPH_MODE=grid
    out=$(mktemp -d "$root/run-${1}-XXXXXXXX")
    echo "New results: $out"
    if [[ $1 == scene1 ]]; then
      exec bash LRAE/terrain_graph/scripts/record_directional_episode.sh 1 "$out" "${2:-11801}" 7602 goal_ppo_v3
    else
      exec bash LRAE/terrain_graph/scripts/record_directional_episode.sh 2 "$out" "${2:-11803}" 7501 baseline
    fi;;
  mountain|indoor)
    cd TRG-planner
    exec bash shellscripts/run_live_demo.sh "$1" true true 0.3;;
  *) echo 'Usage: bash reproduce/run.sh {replay1|replay2|scene1|scene2|mountain|indoor}' >&2; exit 2;;
esac
