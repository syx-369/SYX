#!/bin/bash
# RViz-only interactive inspection, isolated from any other ROS sessions.
set -eo pipefail
cd "$(dirname "$0")/.."
source scripts/benchmark_env.sh
unset CONDA_PREFIX
out=$(realpath "$1")
port=${NAV3D_PORT:-11734}
export DISABLE_ROS1_EOL_WARNINGS=1
export ROS_MASTER_URI=http://localhost:$port ROS_HOSTNAME=localhost
test -f "$out/navigation.bag"
mode=${3:-grid}
sampled=false
case "$mode" in
  adaptive|random) test -f "$out/sensors.bag"; sampled=true ;;
  grid) ;;
  *) echo "Expected grid, random or adaptive" >&2; exit 2 ;;
esac
work=$(mktemp -d)
roscore -p "$port" >"$work/master.log" 2>&1 &
master=$!
trap 'for pid in ${player:-} ${bridge:-} ${builder:-} "$master"; do kill -INT "$pid" 2>/dev/null || true; done' EXIT
sleep 2
kill -0 "$master"
if $sampled; then
  export LRAE_DIRECTION_KAPPA=0.5 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
  python3 scripts/terrain_graph_node.py _graph_mode:="$mode" graph:=/preview/graph &
  builder=$!
fi
python3 scripts/live_directional_rviz.py "$out/episode" _sampled:="$sampled" _textured:="${NAV3D_TEXTURED:-true}" &
bridge=$!
python3 - "$out" "$work/scene.rviz" "$mode" <<'PY'
from pathlib import Path
import sys,yaml,json
meta=json.loads((Path(sys.argv[1])/'episode/run_metadata.json').read_text())
v=yaml.safe_load(Path('config/directional_3d.rviz').read_text())
cam=v['Visualization Manager']['Views']['Current']
cam.update({'Distance':43 if meta['scene_id']==1 else 26,'Yaw':5.3 if meta['scene_id']==1 else 1.57,'Pitch':0.50})
if sys.argv[3] != 'grid' and meta['scene_id']==1:
    cam.update({'Distance':40,'Pitch':0.61})
for key,x,y in zip('XY',meta['spawn_world_xyz'],meta['goal_world_xy']):
    cam['Focal Point'][key]=(x+y)/2
for display in v["Visualization Manager"]["Displays"]:
    if sys.argv[3] != 'grid':
        if display.get('Name') == 'Scout and route':
            display['Name']='黄色 A* 预览 · 青色原轨迹'
        if display.get('Name') == 'Terrain graph':
            display['Name']='地形自适应图' if sys.argv[3]=='adaptive' else '随机图'
        if display.get('Topic') == '/nav3d/laser':
            display['Alpha']=0.19
            display['Size (m)']=0.022
    if display.get("Topic") == "/nav3d/risk":
        display["Alpha"] = 0.32 if sys.argv[3] == "grid" else 0.18
v["Window Geometry"]={"Width":1440,"Height":850} if sys.argv[3]=="grid" else {"Width":1720,"Height":960}
v["Panels"]=[{"Class":"rviz/Displays","Name":"Displays"}]
Path(sys.argv[2]).write_text(yaml.safe_dump(v))
PY
bags=("$out/navigation.bag")
if [ -f "$out/sensors.bag" ]; then bags+=("$out/sensors.bag"); fi
/opt/ros/noetic/lib/rosbag/play --quiet --delay=5 --loop -r "${2:-1}" "${bags[@]}" &
player=$!
if $sampled; then
  kill -0 "$builder"
  mv "$work/scene.rviz" "$work/${mode}_Astar_preview.rviz"
  rviz -d "$work/${mode}_Astar_preview.rviz"
else
  rviz -d "$work/scene.rviz"
fi
