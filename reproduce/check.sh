#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
unset CONDA_PREFIX
sha256sum --quiet -c reproduce/checkpoints.sha256
source LRAE/terrain_graph/scripts/benchmark_env.sh
tmp=$(mktemp -d)
python3 LRAE/simworld/tools/audit_scene_assets.py --output-dir "$tmp"
xacro LRAE/scout_simulator/scout_description/urdf/scout_v2.xacro >"$tmp/scout.urdf"
test -x lrae_ws/devel/lib/fitplane/Traversibility_mapping
test -x trg_ws/devel/lib/trg_planner_ros/trg_ros1_node
python3 - "$tmp" "$@" <<'PY'
import csv,sys,rosbag
from pathlib import Path
from terrain_graph.msg import TerrainGraph
with open(sys.argv[1]+'/scene_assets_manifest.csv') as stream:
    if any(r['exists'] not in ('True','1') for r in csv.DictReader(stream)):raise ValueError('Missing model')
for scene in ('cloud1','cloud2'):
    for name,topics in [('navigation',{'/base_pose_ground_truth','/terrain_graph/informative_graph'}),('sensors',{'/registered_point_cloud','/plane_OccMap'})]:
        path=Path('LRAE/terrain_graph/artifacts/nav3d')/scene/(name+'.bag')
        if not path.exists():
            print('Replay file not installed:',path)
            if '--require-bags' in sys.argv:raise FileNotFoundError(path)
            continue
        with rosbag.Bag(str(path)) as bag:
            info=bag.get_type_and_topic_info().topics
            if any(t not in info or not info[t].message_count for t in topics):raise ValueError(path)
            print(scene,name,round(bag.get_end_time()-bag.get_start_time(),1),'s')
PY
LRAE/terrain_graph/scripts/ppo_python.sh reproduce/check_policy.py
