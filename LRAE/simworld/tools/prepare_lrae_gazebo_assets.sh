#!/usr/bin/env bash
set -euo pipefail

# 从本地 OSRF gazebo_models Git 对象扩展 sparse checkout；不访问在线模型数据库。
repo="${1:-/home/ni/SYX/lrae_ws/osrf_models}"
if [[ ! -d "$repo/.git" ]]; then
  echo "缺少本地 gazebo_models Git 仓库: $repo" >&2
  exit 2
fi

git -C "$repo" sparse-checkout set \
  pine_tree oak_tree suv grey_wall \
  number1 number3 number4 number6 \
  bus gazebo person_standing person_walking

required=(
  oak_tree/meshes/oak_tree.dae
  suv/meshes/suv.obj
  grey_wall/materials/scripts/grey_wall.material
  number1/meshes/number.dae
  bus/meshes/bus.obj
  gazebo/meshes/gazebo.dae
  person_standing/meshes/standing.dae
  person_walking/meshes/walking.dae
)
for relative in "${required[@]}"; do
  test -e "$repo/$relative" || {
    echo "资产检出失败: $repo/$relative" >&2
    exit 3
  }
done
echo "LRAE Scene 1-4 所需 OSRF 资产已从本地 Git 对象检出。"
