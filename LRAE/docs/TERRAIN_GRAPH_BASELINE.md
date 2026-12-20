# Terrain-aware Graph Baseline

本文记录 `/plane_OccMap → T(x,y) → Terrain-aware Graph` 的实现与实测结果。实现位于独立 ROS 包
`terrain_graph/`，未修改 `fitplane/src/plane.cpp`、`fitplane/src/World.cpp` 或其他 LRAE 原始算法文件，
也未实现 Frontier、探索策略或学习算法。

## 1. Goal

本轮完成的链路为：

```text
/plane_OccMap (nav_msgs/OccupancyGrid)
        ↓
TerrainGrid.query(x,y)
        ↓
2.0 m map-frame 固定格点节点
        ↓
4.5 m 半径候选连接 + 0.15 m 沿线采样
        ↓
/terrain_graph/graph + RViz MarkerArray
```

对上一步报告与本轮提示方案的核对结论：总体架构正确，但原报告存在三处需要纠正的内容，现已更新
`LRAE_TERRAIN_FRONTEND_QUALIFICATION.md`：

1. `fitplane/src/plane.cpp:180-182` 的 `Eigen::Vector3d center` 未清零即累加，存在未定义行为；
2. “36–98 区间为空”与 after-move 数据最高值 62 自相矛盾；
3. 最大点云匹配距离 0.441 m 并不小于 0.3 m 栅格的半对角线约 0.424 m。

因此，本模块证明了图接口和构建逻辑可以在线工作，但不把上游 traversability 数值宣称为严格标定真值。

> **后续状态（2026-09-18）**：上游质心未初始化问题已由提交 `ada92d2` 最小修复，
> 修复后的图回归仍正常。数值、重复性与频率诊断见 `LRAE_FITPLANE_FIX_REGRESSION.md`。
> Frontier、node utility、visited 和 edge execution safety 也已在后续独立 informative 层实现并在线验证，
> 详见 `TERRAIN_INFORMATIVE_GRAPH.md`；本基线文档中“未实现 Frontier”按历史阶段理解。

## 2. ROS Interface

独立包：`terrain_graph/package.xml`，与 LRAE 仅通过 ROS topic 耦合。

| 方向 | Topic | Type | Frame / 内容 |
|---|---|---|---|
| 输入 | `/plane_OccMap` | `nav_msgs/OccupancyGrid` | `map`，0.3 m 地形代价图 |
| 输出 | `/terrain_graph/graph` | `terrain_graph/TerrainGraph` | 节点、有效边、构建耗时、被拒绝边数 |
| 输出 | `/terrain_graph/nodes` | `visualization_msgs/MarkerArray` | 节点风险着色 |
| 输出 | `/terrain_graph/edges` | `visualization_msgs/MarkerArray` | 边的 `max_risk` 着色 |
| 输出 | `/terrain_graph/metrics` | `std_msgs/String` | 每次更新的 JSON 性能统计 |

自定义消息分别位于 `msg/TerrainNode.msg`、`msg/TerrainEdge.msg`、`msg/TerrainGraph.msg`。
启动入口是 `launch/terrain_graph.launch`。catkin 全工作空间编译成功。

## 3. Terrain Query Implementation

核心实现是 `terrain_graph/src/terrain_graph/core.py:51` 的 `TerrainGrid`；查询函数位于第 67 行。

| 原始值 | `known` | `blocked` | `normalized_risk` |
|---|---:|---:|---:|
| `-1` 或越界 | false | false | 0.5（仅占位） |
| `0–98` | true | false | `raw/98.0` |
| `>=99` | true | true | 1.0 |

其中 unknown 的 0.5 不是 LRAE 观测值，也不会混入 edge 的 mean/max；真实语义由 `known=false` 和
`unknown_ratio` 保留。`99` 是障碍膨胀格，`100` 是阻塞格，图的第一版统一禁止穿越。

验证脚本 `scripts/terrain_query_test.py` 从真实地图中自动抽取四类格点。实测结果保存在
`artifacts/query_validation.json`：

| 类别 | (x, y) / m | source raw | query raw | risk | known | blocked |
|---|---:|---:|---:|---:|---:|---:|
| A 平坦低风险 | (-0.363, -0.366) | 1 | 1 | 0.0102 | true | false |
| B 中风险 | (4.137, -0.666) | 30 | 30 | 0.3061 | true | false |
| C 阻塞 | (-2.163, -2.166) | 100 | 100 | 1.0 | true | true |
| D unknown | (19.737, -2.166) | -1 | -1 | 0.5 | false | false |

四项 `exact_match` 均为 true。

## 4. Coordinate Conversion Verification

每一帧地图先复制成不可变快照；查询时使用该帧自带的 origin、resolution、width、height：

```text
col = floor((x - origin_x) / resolution)
row = floor((y - origin_y) / resolution)
index = col + width * row
```

实现位于 `core.py:67-77`，包括完整 bounds check。所有坐标只使用 `map` 帧；没有使用 Gazebo
`world` 真值坐标。输入地图的非法零四元数不参与换算，按当前 LRAE 实际的零 yaw 栅格处理。

图节点不是相对 origin 排列，而是锚定在 `map` 帧整数倍的 2 m lattice 上（`core.py:127-166`）。
因此 origin 微漂只影响当帧查询下标，不会让全部节点坐标跟着平移。节点 ID 由带符号 lattice 索引做
Cantor pairing 生成（`core.py:135-144`），在相同 node resolution 下跨重建保持稳定。

## 5. Node Generation

参数如下：

| 参数 | 当前值 |
|---|---:|
| `node_resolution` | 2.0 m |
| `neighborhood_radius` | 0.9 m |
| `update_rate` | 1.0 Hz（上限；仅在收到新地图后重建） |

候选节点必须同时满足：位于最新地图范围内、`known=true`、`raw_cost<99`。unknown、99 和 100
都不会生成节点。构建入口为 `core.py:147` 的 `build_graph()`。

## 6. Node Terrain Features

每个节点当前发布：

```text
id, (x,y), terrain_risk, terrain_known,
neighborhood_mean_risk, neighborhood_max_risk, unknown_ratio,
frontier_utility=0, visited=false
```

局部统计在半径 0.9 m 的圆形窗口中计算（`core.py:79-101`）。mean/max 只聚合已知格；unknown
只进入 `unknown_ratio`。虽然当前节点筛选使 `terrain_known` 恒为 true，该字段仍保留明确接口语义。

## 7. Edge Construction

节点欧氏距离不超过 4.5 m 时成为候选边；当前不是全连接。每条候选边从端点到端点以 0.15 m
间距采样，实际采样段数使用 `ceil(distance/step)`，从而保证相邻采样点不大于半个 terrain cell。

若任一已知采样点 `raw_cost>=99`，候选边计入 `blocked_edge_count` 后被拒绝，不进入发布图。
实现见 `core.py:168-185`。当前规模使用两两检查，逻辑清楚且实测开销很低。

## 8. Edge Terrain Features

有效边发布以下字段：

```text
from_id, to_id, distance,
mean_risk, max_risk, unknown_ratio, blocked
```

统计实现位于 `core.py:103-124`：

- `mean_risk`、`max_risk` 只对已知采样点计算；
- unknown 不假装成障碍，也不混入风险均值；
- `unknown_ratio = unknown_samples / all_samples`；
- `blocked=true` 的候选边直接拒绝，所以当前发布边的 `blocked` 均为 false；该字段为调试和后续策略预留。

## 9. RViz Visualization

RViz 配置：`terrain_graph/config/terrain_graph.rviz`。节点采用绿→红风险色，边按 `max_risk` 着色，
blocked edge 不绘制。RViz 已实测订阅 `/terrain_graph/nodes` 与 `/terrain_graph/edges`，而不是默认
marker topic。

![Terrain graph RViz](../terrain_graph/artifacts/terrain_graph_rviz.png)

图中地形栅格、57 个节点与 341 条有效边能够同时稳定显示。仅保存这一张 Graph 阶段截图。

## 10. Runtime Performance

原始记录：`terrain_graph/artifacts/runtime_metrics.csv`。

| 统计窗口 | 更新数 | 墙钟时长 | 仿真时长 | build mean/min/max |
|---|---:|---:|---:|---:|
| 首个固定窗口 | 15 | 61.50 s | 49.50 s | 9.07 / 8.00 / 16.66 ms |
| 完整记录 | 110 | 479.29 s | 382.00 s | 8.86 / 7.89 / 16.66 ms |

完整记录中节点数始终为 57，边数始终为 341，origin_x 波动范围约 `4.29e-6 m`，固定 lattice
没有产生图坐标抖动。图构建约 9 ms，足以支持在线使用。

需要区分“图的计算能力”和“上游数据到达率”：图定时器上限设置为 1 Hz，但只对新地图重建。
长时间运行后，实测 `/plane_OccMap` 只有约 0.276–0.286 Hz（间隔 3.5–4.0 s），因此当前图发布率
由上游 fitplane 限制，而不是 9 ms 的 Graph 构建限制。上一步报告中的约 5 Hz 是早期短时、突发队列
条件下的观测，不应当作长期稳定频率。

## 11. Sanity Checks

真实 Scene 1 结果保存在 `terrain_graph/artifacts/live_sanity_checks.json`：

| Case | 实测结果 | 判定 |
|---|---|---|
| 1：低风险节点之间 | (12,10)→(10,12)，mean/max=0.0204/0.0204 | 成功建边 |
| 2：穿过阻塞格 | (0,4)→(2,6)，max=1.0 | 被拒绝；共 7 条 blocked candidate |
| 3：部分 unknown | (18,14)→(16,16)，unknown_ratio=0.75 | 保留，未误判 obstacle |
| 4：节点风险差异 | 最低 0.0102，最高 0.5714 | 风险特征有明显区分 |

此外，`test/test_terrain_graph_core.py` 的三个确定性单元测试覆盖：负坐标 floor/bounds、unknown 与
obstacle 分离、固定 lattice 和 blocked edge 拒绝，均通过。

## 12. Current Limitations

1. 上游 `FitPlane()` 的质心未初始化问题已修复；缓坡位置仍有点云采样/栅格相位敏感性；
2. slope、flatness 没有 ROS 输出，当前节点和边只能使用融合后的 traversability；
3. 当前允许 unknown edge 存在，甚至实测出现 `unknown_ratio=0.75`；用于真实运动前应增加可配置上限；
4. 两两候选检查是 O(N²)，57 节点没有压力，扩大地图后应换空间索引或固定 lattice 邻接模板；
5. 图是最新动态地图的重建结果，不是持久化全局探索图；
6. 改变 `node_resolution` 会改变 lattice 和稳定 ID，参数不能在同一任务中无迁移地热切换；
7. 当前没有机器人 footprint 的额外几何膨胀，只遵循 LRAE 已发布的 99/100；
8. 当前 RViz 颜色没有单独编码 unknown_ratio，unknown 需从 Graph 消息读取。

## 13. Interface for Frontier Utility

`TerrainNode.msg` 已包含 `frontier_utility` 与 `visited`，本轮固定为 0/false，没有实现 Frontier。
下一步最小改动是新增一个独立节点订阅 `/terrain_graph/graph` 和占据/Frontier 信息，以稳定节点 ID
回填 utility/visited；`TerrainGrid`、节点生成和边风险逻辑均不需要重写。

## 14. Interface for Future Learning

未来学习模块可直接订阅 `/terrain_graph/graph`。当前最小 node feature 为：

```text
[terrain_risk, terrain_known,
 neighborhood_mean_risk, neighborhood_max_risk, unknown_ratio]
```

edge feature 为：

```text
[distance, mean_risk, max_risk, unknown_ratio]
```

位置 `(x,y)` 是否再归一化应由下游结合局部观测范围决定。本轮没有训练、奖励设计或策略网络。

## 15. Recommended Next Step

本轮 Terrain-aware Graph 基础层已经完成，应按要求在此停止，不自动进入 Frontier 或学习阶段。

进入下一轮前建议优先做两件事：

1. `plane.cpp:180` 的 `center` 清零和前后回归已经完成，后续以 `LRAE_FITPLANE_FIX_REGRESSION.md` 为准；
2. 为 edge 增加 `max_unknown_ratio` 参数，分别定义“探索候选边”和“允许机器人实际执行的安全边”。

随后再接 Frontier + Exploration Utility；无需修改本轮的 `T(x,y)` 与 edge sampling 核心。

## 附录：本轮 10 个问题

| # | 问题 | 回答 |
|---|---|---|
| 1 | T(x,y) 查询是否稳定正确？ | 是。四类真实格点 exact match，另有单元测试覆盖边界。 |
| 2 | 是否解决 origin 漂移？ | 是。每帧查询使用最新 origin；节点锚定固定 map lattice。 |
| 3 | node resolution？ | 2.0 m。 |
| 4 | 节点筛选条件？ | 地图内、known、raw_cost<99。 |
| 5 | node feature？ | risk、known、邻域 mean/max、unknown_ratio，并预留 utility/visited。 |
| 6 | edge 如何连接？ | 距离≤4.5 m 的候选节点对，沿线无 99/100 才加入。 |
| 7 | edge risk 如何计算？ | 每 0.15 m 采样，已知格计算 mean/max，unknown 单独计数。 |
| 8 | obstacle / unknown 如何处理？ | 99/100 拒绝整条边；unknown 不阻塞，进入 unknown_ratio。 |
| 9 | 能否在线运行？ | 能。57 节点、341 边平均约 8.86 ms；当前刷新率受上游约 0.28 Hz 限制。 |
| 10 | 加 Frontier 最少改什么？ | 独立订阅图并按稳定 ID 回填 `frontier_utility/visited`，核心无需重写。 |

**结论：Traversability → 可查询 Terrain-aware Graph 链路已完成并在线验证通过；Graph 本身满足当前基线要求，上游 fitplane 数值风险和长期刷新率仍需在下一轮单独处理。**
