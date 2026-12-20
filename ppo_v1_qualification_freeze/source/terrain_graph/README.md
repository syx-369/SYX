# terrain_graph

该 ROS 包将 LRAE 发布的 `/plane_OccMap` 转换为一个与 `fitplane` 解耦的 Terrain-aware Graph 基线。

核心约定：

- 所有坐标使用 `map` 帧；
- 每次查询读取当前栅格快照的 origin、分辨率和尺寸；
- `-1` 保留为 unknown，并通过 `known/unknown_ratio` 单独表达；
- `99/100` 都作为 blocked；
- 节点固定在 map-frame 全局格点上，避免 LRAE origin 微漂让节点坐标同步漂移；
- blocked edge 不进入发布图，但计入 `blocked_edge_count`。

运行：

```bash
source /home/ni/SYX/LRAE/qualification/env.sh
roslaunch terrain_graph terrain_graph.launch
```

主要输出：`/terrain_graph/graph`、`/terrain_graph/nodes`、`/terrain_graph/edges`、`/terrain_graph/metrics`。

信息图运行：

```bash
source /home/ni/SYX/LRAE/qualification/env.sh
roslaunch terrain_graph informative_graph.launch rviz:=true
```

新增输出包括 `/terrain_graph/informative_graph`、`/terrain_graph/frontiers`、
`/terrain_graph/frontier_clusters`、`/terrain_graph/informative_nodes`、
`/terrain_graph/visited_nodes`、`/terrain_graph/execution_edges` 和
`/terrain_graph/informative_metrics`。`frontier_utility` 保存半径内 frontier cell 原始数量，
`normalized_frontier_utility` 保存当帧归一化值；二者不与 terrain risk 提前融合。

Greedy 目标选择（只发布目标，不执行运动）：

```bash
source /home/ni/SYX/LRAE/qualification/env.sh
roslaunch terrain_graph greedy_selector.launch rviz:=true
```

选择器只在 `execution_safe=true` 的子图上做 Dijkstra，发布
`/terrain_graph/greedy_target`、完整候选排序 `/terrain_graph/greedy_ranking` 和图路径
`/terrain_graph/greedy_path`。它不会发布 `cmd_vel`，也没有连接 local planner。

Greedy 闭环执行（默认是不会释放运动的 dry-run）：

```bash
source /home/ni/SYX/LRAE/qualification/env.sh
roslaunch terrain_graph greedy_closed_loop.launch rviz:=true
```

确认 dry-run 的话题、坐标系和单一 `/cmd_vel` 发布者以后，才显式启用低速执行：

```bash
roslaunch terrain_graph greedy_closed_loop.launch enable_execution:=true \
  max_speed:=0.25 autonomy_speed:=0.25 rviz:=true
```

Execution Manager 锁定最终 Greedy target，在当前 `execution_safe` 子图上重算路径，
把路径前方约 3 m 的图节点发布到原 LRAE `/look_ahead_goal` 接口。原
`localPlanner → pathFollower` 仍是唯一运动规划和 `/cmd_vel` 控制链；Manager 只通过
作者已有 `/stop` 接口释放或安全停止控制器。
