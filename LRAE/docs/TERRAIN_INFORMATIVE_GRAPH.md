# Terrain-aware Informative Graph

本文记录在现有 Terrain-aware Graph 上加入 Frontier、信息效用、visited 和 edge execution safety
后的实现与在线验证。本轮未修改 LRAE traversability、FitPlane center 修复或地形图构建公式；
未做目标选择、导航、自动 `cmd_vel`、Greedy 或任何训练。

实现分支：`feature/terrain-informative-graph`。结构化证据位于
`terrain_graph/artifacts/informative/`。

## 1. Goal

本轮完成的数据链路为：

```text
/plane_OccMap
      ↓
/terrain_graph/graph
      ↓
Frontier detection + 8-connected cluster
      ↓
Frontier-to-node association + normalization
      ↓
stable node ID + /laser_odom_init → visited set
      ↓
/terrain_graph/informative_graph
```

最终节点同时表达位置、地形、信息价值和到访状态，但 terrain risk 与 frontier utility 保持为两个
独立特征，没有提前压成单一 score。

## 2. Existing Terrain Graph Interface

继续复用基线输入 `/terrain_graph/graph`（`terrain_graph/TerrainGraph`）：2.0 m map-frame 固定
lattice、稳定 node ID、节点 terrain risk/邻域统计，以及 edge distance/mean risk/max risk/
unknown ratio/blocked。原 `core.py` 的图构建算法没有改动。

新增独立文件：

- `src/terrain_graph/frontier.py`：不依赖 ROS 的 Frontier/cluster/utility/visited/safety 核心；
- `scripts/informative_graph_node.py`：订阅地图、基础图和机器人位姿，发布信息图及 Marker；
- `launch/informative_graph.launch`：组合基础 terrain graph 与 informative graph；
- `config/informative_graph.rviz`：信息图联合可视化。

重要的在线修正：`Header.seq` 会被每一级 ROS publisher 重新编号，不能用它跨 topic 对齐。
实现最终只用 `header.stamp` 将基础 Graph 与产生它的 `/plane_OccMap` 精确配对，性能测试中
178/178 次精确匹配。

## 3. Frontier Definition

第一版只使用 `/plane_OccMap`，不引入第二张 occupancy map。一个 cell 是 Frontier 当且仅当：

1. 当前 cell 已知；
2. `0 <= raw_cost < 99`，即当前 cell 可通行；
3. 当前 cell 的 8 邻域中至少一个**地图内** cell 为 `-1`。

地图外不擅自视为 unknown；99/100 即使邻接 unknown 也不是 Frontier。该定义保证地形风险和
unknown 来自同一 frame、origin、resolution 和快照。

结论：`/plane_OccMap` 足以实现并在线更新这一版 Frontier，但它表示“尚未得到地形表面估计的区域”，
不完全等价于经典 SLAM free/occupied map 中的“可达自由空间边界”。这个区别在 §16 保留为限制。

## 4. Frontier Detection

`detect_frontiers(grid)` 逐格检查上述条件，输出：

```text
col, row, x, y, raw_cost, terrain_risk,
unknown_neighbors, valid_neighbors
```

其中 `(x,y)` 始终由当前地图 origin 和 resolution 计算。在线捕获中 obstacle 没有进入 Frontier；
单元测试也分别覆盖 known+unknown、obstacle+unknown、全 known 和地图边界。

发布接口 `/terrain_graph/frontiers` 为 `visualization_msgs/MarkerArray`；紫色点表示 Frontier cell。

## 5. Frontier Clustering

`cluster_frontiers()` 对 Frontier cell 索引执行确定性的 8-connected connected component。
每个 cluster 保存并通过 `/terrain_graph/frontier_cluster_data` 发布：

```text
cluster_id, centroid_x, centroid_y,
number_of_cells, physical_size,
mean_terrain_risk, max_terrain_risk,
unknown_neighborhood_ratio
```

`physical_size = number_of_cells × resolution²`。cluster ID 只在当帧内确定，不声明跨帧稳定。
黄色圆点 Marker 表示 cluster centroid，大小随 cell 数缓慢增加。

## 6. Frontier-to-Node Association

参数 `frontier_radius` 默认 6.0 m。对每个 Graph node，统计该半径内的 Frontier cell 数：

```text
raw_frontier_utility_i = count(distance(node_i, frontier_cell) <= 6.0 m)
```

选择 cell count 而非 cluster count，是因为含义直接、不会被 connected component 的偶然分裂
改变总信息量。算法只关联，不做目标选择。

## 7. Frontier Utility

保存两份效用：

- `TerrainNode.frontier_utility`：原始 Frontier cell 数（float32 仅为兼容原消息字段）；
- `TerrainNode.normalized_frontier_utility`：`raw / max(raw)`。

全图最大 raw 为 0 时，所有 normalized utility 显式置 0，避免除零。在线状态的离线独立重算
最大绝对误差为 `2.93e-8`，来自 float32 序列化；所有值都在 `[0,1]`。

visited 不会把 utility 清零。utility 只会因地图中的 Frontier 变化而更新。

## 8. Visited State

机器人位置来自已经验证为 map frame 的 `/laser_odom_init`。每次 Graph 重建时寻找最近有效节点；
距离不超过参数 `visited_radius=2.1 m` 时，将其稳定 node ID 加入进程内 `visited set`。

2.1 m 与 2.0 m lattice 配套，并允许起点附近 `(0,0)` 不是有效节点时仍标记最近节点。visited set
不会随 Graph 重建清空；节点暂时从图中消失时 ID 仍保留，若重新出现会恢复 `visited=true`。

在线证据：第一次移动前后 Graph 从 7 节点重建为 29 节点，稳定 ID 3 始终为 `visited=true`；
第二次人工短移后，当前位置附近的 ID 10 正确变为 visited。确定性测试还覆盖了“新 Graph 对象、相同
稳定 ID”仍保持 visited。

## 9. Final Node Feature

最终 `/terrain_graph/informative_graph` 中每个 node 包含：

```text
id, position(x,y),
terrain_risk, terrain_known,
neighborhood_mean_risk, neighborhood_max_risk,
unknown_ratio,
frontier_utility,
normalized_frontier_utility,
visited
```

为兼容已有接口，字段名继续使用 `unknown_ratio`；其语义就是 node 邻域的
`terrain_unknown_ratio`。没有加入 slope、flatness、semantic 或未来学习特征。

## 10. Edge Execution Safety

保留所有原探索候选 edge，不改变 `core.py` 的连接与阻塞拒绝逻辑。`TerrainEdge.msg` 最小新增：

```text
bool execution_safe
```

参数 `max_execution_unknown_ratio` 默认 0.3：

```text
execution_safe = (not blocked) and (unknown_ratio <= 0.3)
```

因此边分成：

- exploration candidate：原 Graph 中全部有效 edge，可含较多 unknown；
- execution-safe：其中 unknown ratio 不超过 0.3 的子集。

没有删除 exploration-only edge，也没有控制机器人执行。在线重算 safety mismatch 为 0；一次动态帧中
121 条边包含 86 条 execution-safe 与 35 条 exploration-only。

## 11. RViz Visualization

配置 `config/informative_graph.rviz` 同时显示：

- `/plane_OccMap`；
- informative node：颜色表示 terrain risk，大小表示 normalized Frontier utility；
- edge：绿色为 execution-safe，橙色为 exploration-only；
- 紫色 Frontier cell；
- 黄色 Frontier cluster centroid；
- 蓝色 visited 外圈；
- 蓝色机器人当前位置。

所有 6 类 Marker topic 均在在线捕获中收到非空消息。截图最多保留一张：

![Terrain-aware Informative Graph](../terrain_graph/artifacts/informative/informative_graph_rviz.png)

## 12. Static Sanity Checks

从移动后的同一帧 `after_move.json` 按固定规则选择四类节点：高信息为 normalized utility ≥0.5，
低信息为 ≤0.25；再分别选 terrain risk 最小或最大者。

| Case | ID | (x,y) / m | terrain risk | raw utility | normalized utility | visited |
|---|---:|---:|---:|---:|---:|---:|
| A：terrain 好、Frontier 高 | 63 | (2,8) | 0.0000 | 435 | 0.5709 | false |
| B：terrain 差、Frontier 高 | 40 | (4,4) | 0.5918 | 762 | 1.0000 | false |
| C：terrain 较好、Frontier 低 | 477 | (18,12) | 0.2653 | 160 | 0.2100 | false |
| D：visited | 3 | (2,0) | 0.2755 | 475 | 0.6234 | true |

四类语义能够同时存在，尤其 A/B 证明 terrain risk 与 information utility 没有被提前融合。

## 13. Dynamic Update Test

只进行了人工定时速度输入，没有目标选择或自主导航。第一次短移约 1.66 m：

| Metric | Before | After |
|---|---:|---:|
| nodes | 7 | 29 |
| edges | 10 | 121 |
| Frontier cells | 131 | 1260 |
| Frontier clusters | 21 | 45 |
| execution-safe edges | 3 | 86 |
| exploration-only edges | 7 | 35 |
| visited nodes（当前图内） | 1 | 1 |

Frontier 总数增加，是因为机器人运动后大量新地形表面进入地图；这并不表示旧 Frontier 被永久保留。
按 0.2 m 空间容差匹配移动前的 131 个 Frontier：

- 90 个仍在近似原位置；
- 41 个已消失或外移；
- 起点 6 m 内的 115 个旧 Frontier 中，34 个已消失或外移；
- After 中有 1170 个 cell 没有旧位置匹配，构成新的更远观测边界。

因此已验证“旧 Frontier 消失/外移 + 新 Frontier 产生”，而不是只比较容易误导的全图总数。
同一过程中稳定 ID 3 保持 visited，Graph 继续重建。

## 14. Runtime Performance

最终性能记录：`informative_runtime_final.csv` 与 `runtime_summary.json`。一次连续运行覆盖 222.37 s
墙钟、176.00 s 仿真时间：

| Metric | 结果 |
|---|---:|
| updates | 178 |
| update rate（wall / sim） | 0.796 / 1.006 Hz |
| nodes range | 4–36 |
| edges range | 6–172 |
| Frontier cells range | 114–1578 |
| Frontier clusters range | 16–52 |
| informative core build mean | 12.162 ms |
| informative core build min / max | 2.463 / 29.534 ms |
| Graph-map stamp exact match | 178 / 178 |

最大值明显低于 100 ms，满足当前 1 Hz 在线更新。该时间覆盖 detection、clustering、association、
visited 与消息特征填充，不把 ROS/RViz 绘制延迟冒充核心算法耗时。运行中没有观察到信息图自身持续降速；
`sensor_conversion` 的累计点云问题仍按上一报告保留，未在本轮优化。

## 15. Unit Tests

`catkin_make run_tests_terrain_graph` 最终结果：10 tests、0 errors、0 failures、0 skipped。

新增 7 项中完整覆盖要求的 5 类：

1. known traversable 邻接 unknown → Frontier；
2. obstacle 邻接 unknown → 非 Frontier；
3. 全 known 邻域及地图外边界 → 非 Frontier；
4. stable node ID 在 Graph rebuild 后仍保持 visited；
5. 全零 utility 归一化不除零；
6. 8-connected cluster 与非零 utility 归一化；
7. execution-safe 阈值边界、超阈值和 blocked 情况。

全 catkin 工作空间也已重新编译成功。

## 16. Current Limitations

1. `/plane_OccMap` 的 unknown 是“未拟合到地形表面”，不是完整 SLAM occupancy unknown；可用于本基线，
   但不能直接宣称所有 Frontier 都是机器人可达的经典探索边界。
2. 地图中存在碎片化 known/unknown，移动后出现 910-cell、81.9 m² 的大 connected component；
   第一版没有按最小 cluster size、可达性或视线过滤。
3. utility 统计欧氏半径内 cell，没有考虑障碍遮挡或沿图最短路距离。
4. visited 只表示机器人到过节点附近，不表示该节点周围已探索完成；二者按设计独立。
5. visited set 当前是节点进程内状态，节点重启后不持久化到磁盘。
6. execution-safe 只检查现有 blocked 标志和 unknown ratio，没有加入机器人 footprint、动态障碍或控制约束。
7. stable ID 依赖 node resolution 固定为 2.0 m；改变 resolution 会改变 ID。
8. `sensor_conversion` 无界累计原始点云的长期问题仍存在。

## 17. Interface for Greedy Exploration

下一阶段 Greedy target selection 最少只需新增一个独立决策节点：

1. 订阅 `/terrain_graph/informative_graph` 和机器人当前位置；
2. 过滤已 visited、不可达或没有 execution-safe 路径的候选节点；
3. 明确定义一个可解释的决策 score，届时再权衡 normalized Frontier utility、terrain risk、路径距离；
4. 只发布目标 node ID/position，先不直接接控制。

本轮没有实现这四步中的选择或执行。

## 18. Interface for Future DRL

未来 DRL 可以直接把节点特征拆成独立通道：

```text
[terrain_risk, terrain_known,
 neighborhood_mean_risk, neighborhood_max_risk, terrain_unknown_ratio,
 raw_frontier_utility, normalized_frontier_utility, visited]
```

edge 特征为：

```text
[distance, mean_risk, max_risk, unknown_ratio, execution_safe]
```

本轮没有 reward、policy、GNN/GAT、训练数据或模型。

## 19. Recommended Next Step

本轮信息图成功标准已经满足，应在此停止。下一轮可以单独实现 **Greedy Exploration Target
Selection**，先只输出目标并做离线/可视化验证，再决定是否接路径规划与控制。进入真实执行前，建议先加
cluster 最小尺寸/可达性过滤，并解决 execution-safe path 与 `sensor_conversion` 长时性能问题。

### 本轮 12 个问题

| # | 问题 | 回答 |
|---:|---|---|
| 1 | Frontier 如何定义？ | 已知、`raw_cost<99`，且地图内 8 邻域至少一个 `-1`。 |
| 2 | 是否可只用 `/plane_OccMap`？ | 可以完成第一版且已在线验证；但其 unknown 不等同完整 occupancy unknown。 |
| 3 | 是否随机器人运动实时变化？ | 是。短移后旧 Frontier 有 41 个消失/外移，同时产生新边界。 |
| 4 | cluster 如何形成？ | 对 Frontier grid index 做 8-connected connected component。 |
| 5 | node utility 如何计算？ | 默认 6 m 半径内 Frontier cell 数。 |
| 6 | utility 是否归一化？ | 是，除以当帧最大 raw；全零时安全返回 0。 |
| 7 | visited 如何定义？ | 机器人与最近有效 node 距离 ≤2.1 m 时记录其稳定 ID。 |
| 8 | 是否跨 rebuild 保留？ | 是。进程内 visited set 不随重建清空；ID 3 的在线前后帧和单元测试均通过。 |
| 9 | 最终 node feature？ | position、terrain/邻域风险、terrain unknown ratio、raw/normalized utility、visited。 |
| 10 | terrain 与 Frontier 是否独立？ | 是，没有计算融合 score。 |
| 11 | unknown edge 如何区分？ | 原边全部保留为 exploration candidate；`unknown_ratio<=0.3 && !blocked` 标记 execution-safe。 |
| 12 | Greedy 最少还需要什么？ | 独立目标选择节点、候选过滤、明确 score、目标 ID/position 输出；暂不需要训练。 |

**最终结论：Terrain-aware Informative Graph 已能在线同时表达“哪里值得探索、哪里地形较安全、机器人
去过哪里”，并保持这些语义彼此独立。本轮到此停止，不进入 Greedy、Local Planner 或 DRL。**
