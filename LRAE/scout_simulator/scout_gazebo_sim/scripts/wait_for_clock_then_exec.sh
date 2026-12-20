#!/usr/bin/env bash
# Gazebo 的保存 world 可能让 /clock 从 0 跳到一个很大的初始时间。
# spawn_model 若正好跨过这次跳变，会把很短的墙钟等待误判成 ROS-time 超时。
set -e
export PYTHONNOUSERSITE=1

deadline=$((SECONDS + 60))
until timeout 5 rostopic echo -n 2 /clock >/dev/null 2>&1; do
    if (( SECONDS >= deadline )); then
        echo "等待 /clock 稳定超时" >&2
        exit 70
    fi
    sleep 1
done
sleep 1
exec "$@"
