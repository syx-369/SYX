#!/usr/bin/env bash
set -eu
cd "$(dirname "$0")/../../../terrain_graph"
case "${1:-1}" in
  1|2) exec bash scripts/view_directional_bag.sh "artifacts/nav3d/cloud${1:-1}" "${2:-1}" "${3:-grid}" ;;
  *) echo "用法  bash replay.sh 1 或 bash replay.sh 2" >&2; exit 2 ;;
esac
