# Greedy Exploration Target Selection

本文记录在 Terrain-aware Informative Graph 上实现的可解释 Greedy 目标选择基线。本轮只选择并
发布目标节点，不向机器人发送自动控制命令，不接 local planner，也没有引入训练、GNN、DRL 或其他
探索算法。`fitplane`、traversability 公式、`terrain_graph/core.py` 和 `frontier.py` 均未修改。

实现与结构化证据位于：

- `terrain_graph/src/terrain_graph/greedy_selector.py`：与 ROS 解耦的选择核心；
- `terrain_graph/scripts/greedy_selector_node.py`：ROS 输入、输出、Marker 和逐帧记录；
- `terrain_graph/launch/greedy_selector.launch`：完整信息图与选择器启动入口；
- `terrain_graph/artifacts/greedy/`：CSV、完整 ranking JSONL、汇总 JSON 和 RViz 截图。

## 1. Goal

本轮闭合的数据链路为：

```text
/terrain_graph/informative_graph + /laser_odom_init
        ↓
最近 Graph node
        ↓
execution_safe 子图
        ↓
候选过滤 + Dijkstra
        ↓
路径距离与路径地形风险
        ↓
可解释 Greedy score + hysteresis
        ↓
/terrain_graph/greedy_target
```

成功标准是目标 ID、位置、分数、原因和完整候选排序可复核，同时任何异常状态都不触发运动。

## 2. Input Interface

输入如下：

| Topic | Type | 用途 |
|---|---|---|
| `/terrain_graph/informative_graph` | `terrain_graph/TerrainGraph` | 节点 utility/visited/terrain 与边 `execution_safe` |
| `/laser_odom_init` | `nav_msgs/Odometry` | `map` 帧机器人位置 |

选择器不重新解释 edge 的 unknown threshold；该阈值仍由 informative graph 负责。选择器只消费已经
确定的 `edge.execution_safe`。所有权重和门限均为 ROS 参数，没有自动调参。

## 3. Current Robot Node

对当前图所有节点计算机器人位置到节点位置的欧氏距离，只在这一步使用欧氏距离。最近节点若满足：

```text
nearest_distance <= max_robot_node_distance
```

则作为 `current_node`。默认 `max_robot_node_distance=3.0 m`；距离超限时发布
`valid=false, reason="no current graph node"`，不会强行选择。

在线最终机器人位置为 `(2.211, 0.910) m`，current node 为 ID 3。单元测试覆盖了超距、无图和无位姿。

## 4. Execution-safe Subgraph

核心只把 `execution_safe=true` 且端点存在的边加入无向邻接表，其余 exploration-only edge 完全不参与
路径搜索。在线记录中的 execution-safe 边数范围为 0–199；启动早期安全子图断开时，选择器连续返回
`all candidates unreachable`，没有越过 unknown 边选择目标。

## 5. Candidate Filtering

候选节点必须同时满足：

1. `visited == false`；
2. `normalized_frontier_utility > 0.1`；
3. `terrain_risk < 0.8`；
4. 在 execution-safe 子图中从 current node 可达；
5. Dijkstra 路径存在。

前 3 项形成 eligible candidate，后 2 项形成 reachable candidate。在线范围分别为 0–43 和 0–41。
visited 已在过滤阶段处理，score 中没有重复加入 visited penalty。

## 6. Dijkstra Path Distance

从 current node 每帧只执行一次 Dijkstra，edge cost 固定为 `edge.distance`，得到所有可达候选的
`path_distance`、前驱和完整 node ID path。目标距离不是机器人到目标的直线距离。

原因是图中可能存在障碍绕行、断连和 exploration-only edge；直线距离会低估实际安全路径，甚至把隔着
不可执行边的节点误认为近目标。Dijkstra 的等长前驱也按 node ID 确定化。

## 7. Path Terrain Risk

对 Dijkstra 路径上的每条边记录 `mean_risk`、`max_risk` 和 `distance`：

```text
path_integrated_risk = Σ(edge.mean_risk × edge.distance)
path_mean_risk       = path_integrated_risk / path_distance
path_max_risk        = max(edge.max_risk)
```

因此 `path_mean_risk` 是按边长加权的全路径平均风险，不会让一条很短的边与一条很长的边占相同权重。
三项都发布和记录，但第一版 score 只使用 `path_mean_risk`。目标节点 `terrain_risk` 只用于门限过滤和解释，
没有与 path risk 重复计分。

## 8. Greedy Score

对当帧所有 reachable candidate 计算：

```text
D_norm_i = D_i / max(D_candidates)
Score_i  = w_info × U_i - w_dist × D_norm_i - w_risk × path_mean_risk_i
```

默认参数为 `w_info=1.0`、`w_dist=0.3`、`w_risk=0.5`。只有一个候选或最大距离接近 0 时，距离归一化
安全置 0。`U`、`D_norm`、risk 都位于约 `[0,1]`，但这些权重只代表 baseline，不宣称是论文最优参数。

## 9. Deterministic Tie Breaking

当两项 score 差值不超过 `tie_epsilon` 时，依次选择：

1. frontier utility 更高；
2. path distance 更短；
3. node ID 更小。

单元测试把所有 score 权重置 0，验证 utility、distance、ID 三层顺序，确保同一输入必然得到同一目标。

## 10. Target Hysteresis

每次图更新都重新计算旧目标在当前帧的 score。若旧目标仍存在、未 visited、满足门限且可达，并且：

```text
best_new_score < current_target_score + target_switch_margin
```

则保留旧目标。默认 `target_switch_margin=0.1`。只有新目标优势达到 margin 才切换；目标消失、变 visited、
风险超限或变得不可达时不应用 hysteresis，立即重选或返回 invalid。

真实运行中有 39 帧保留旧目标。例如 sequence 60：瞬时最优 ID 40 的 score 为 0.72609，旧目标
ID 23 为 0.72133，提升只有 0.00477，因此正确保留 ID 23。说明 hysteresis 实际减少了小幅波动引起的切换。

## 11. Target Output

新增 `GreedyTarget.msg`，发布 `/terrain_graph/greedy_target`，字段包括：

```text
header, node_id, current_node_id, position,
score, frontier_utility, terrain_risk,
path_distance, path_mean_risk, path_max_risk, path_integrated_risk,
valid, target_switched, reason
```

完整候选排序通过 `/terrain_graph/greedy_ranking` 发布，并逐帧写入
`candidate_rankings_final.jsonl`。每条候选记录 rank、ID、位置、utility、目标风险、路径距离、归一化距离、
三项路径风险、score 和 path node IDs。303 次更新均保存了对应 ranking 记录。

## 12. RViz Visualization

`config/greedy_selector.rviz` 增加：

- 红色大球：selected target；
- 青色圆柱：current graph node；
- 红色 `LINE_STRIP`：current → target 的 Dijkstra graph path。

该线只是图最短路，不是真实局部轨迹。在线截图中 target、current node 和 path 均非空：

![Greedy target and graph shortest path](../terrain_graph/artifacts/greedy/greedy_selector_rviz.png)

## 13. Static Sanity Checks

同一个确定性图构造 A–F 六种情况，参数保持默认：

| Case | 条件 | 结果 |
|---|---|---|
| A | utility 0.9、距离 1 m、path risk 0.1 | score 0.775，最终胜出 |
| B | utility 0.9、距离 1 m、path risk 0.8 | score 0.425，风险惩罚后下降 |
| C | utility 0.9、距离 4 m、path risk 0.1 | score 0.550，距离惩罚后下降 |
| D | utility 1.0，但唯一边不 execution-safe | 不可达，过滤 |
| E | utility 1.0，但 visited=true | 过滤 |
| F | frontier utility=0 | 过滤 |

另有独立测试验证 Dijkstra 选择 2 m 绕行而不是 4.5 m 路径、路径风险积分、全断连和全零 utility。

## 14. Frontier-only vs Distance-aware vs Terrain-aware

三个策略严格使用同一个最终候选集：

```text
Frontier-only:  argmax U
Distance-aware: argmax (U - w_dist × D_norm)
Terrain-aware:  argmax (w_info × U - w_dist × D_norm - w_risk × path_mean_risk)
```

303 帧记录中，Frontier-only 与 Terrain-aware 的瞬时最优目标有 31 帧不同；Distance-aware 与
Terrain-aware 有 11 帧不同。三个真实例子如下：

| seq | 策略结果（F / D / T） | 关键原因 |
|---:|---|---|
| 59 | 40 / 23 / 23 | ID 40 utility=1，但 ID 23 路径更短（2.83 vs 4.47 m），T score 0.7396 > 0.7075 |
| 258 | 312 / 40 / 312 | Distance-aware 偏向近的 40；312 虽远，但 path risk 0.206 < 0.327，terrain 项将瞬时最优翻回 312 |
| 247 | 113 / 40 / 40 | ID 40 utility 只低 0.0044，却更近且路径风险略低，T score 0.7644 > 0.6907 |

sequence 258 中 hysteresis 最终仍保留旧目标 40，因为 312 对旧目标的 terrain-aware score 优势只有
0.0103，小于 0.1。这里明确区分“瞬时策略选择”和“带 hysteresis 的最终发布目标”。

## 15. Dynamic Target Update

连续在线记录覆盖 301.01 s 仿真时间和 384.14 s 墙钟时间。Scout 仅接受两段预先固定的人工短移：
第一段直行；第二段固定角速度旋转后直行。运动指令不读取 Greedy 输出，也没有向 target 自动运动。

动态目标序列为：

```text
首次有效 ID 5 → ID 23 → ID 40 → ID 312
```

- ID 5 → 23：新目标优势超过 margin；
- ID 23 从图中消失：在线出现一次 `reselected: previous target disappeared`，重选 ID 40；
- ID 40 → 312：后期新目标优势超过 margin；
- 总切换计数为 3，另有 39 帧小幅瞬时变化被 hysteresis 抑制；
- 每个有效目标都有 execution-safe Dijkstra path，这是进入候选集的硬条件。

人工路线没有刻意驶向发布目标，因此在线阶段没有制造“旧目标恰好变 visited”的事件；该状态已由确定性
测试验证：旧目标一旦 `visited=true`，立即绕过 hysteresis 并选择另一候选。本轮没有为了覆盖该事件而
把人工运动变成目标跟踪。

## 16. Runtime Performance

证据：`greedy_runtime_final.csv` 与 `runtime_summary.json`。

| Metric | 结果 |
|---|---:|
| updates | 303 |
| update rate（wall / sim） | 0.789 / 1.007 Hz |
| nodes / edges | 1–44 / 0–237 |
| execution-safe edges | 0–199 |
| eligible / reachable candidates | 0–43 / 0–41 |
| Dijkstra mean / max | 0.044 / 0.105 ms |
| score + ranking mean / max | 0.323 / 0.766 ms |
| total decision mean / p95 / max | 0.428 / 0.875 / 0.987 ms |

最大决策核心耗时低于 1 ms，显著低于 50 ms 目标。这里的 total 包含 current node、邻接表、Dijkstra、
路径风险、三策略排序和 hysteresis，不包含 ROS 序列化、文件 I/O 或 RViz 绘制。

## 17. Unit Tests

新增 Greedy 测试共 19 项，覆盖：不可达、visited、零 utility、Dijkstra、风险/距离/utility 单调性、
三层 tie-breaking、hysteresis、无候选、current node 超距、路径风险、目标消失、目标变 visited、目标变
unsafe、无图、无位姿、全零 utility 及 A–F 静态组合。

最终 `catkin_make run_tests_terrain_graph` 结果为 29 tests、0 errors、0 failures、0 skipped；全 catkin
工作空间重新编译成功，`GreedyTarget.msg` 的 C++/Python/Lisp/NodeJS/EusLisp 代码均正常生成。

## 18. Failure Cases

| 状态 | 行为 |
|---|---|
| 无 Graph | `valid=false, reason="no graph"` |
| 无 robot pose | `valid=false, reason="no robot pose"` |
| 最近节点超距 | `valid=false, reason="no current graph node"` |
| 无候选 | `valid=false, reason="no candidate"` |
| utility 全零 | `valid=false, reason="frontier utility all zero"` |
| 候选全不可达 / 图断连 | `valid=false, reason="all candidates unreachable"` |
| 旧目标消失 | 跳过 hysteresis，重选并说明 disappeared |
| 旧目标 visited | 跳过 hysteresis，重选并说明 visited |
| 旧目标变 unsafe/unreachable | 跳过 hysteresis，重选并说明 unsafe/unreachable |

在线启动期真实出现 7 帧 `no candidate` 和 20 帧 `all candidates unreachable`，均未崩溃；之后图扩展后
正常恢复。Marker 在 invalid 时发布 DELETE，避免 RViz 残留旧目标。

## 19. Current Limitations

1. 这是每帧动态图上的 myopic Greedy baseline，不维护全局探索任务或持久化目标；
2. path risk 来自图边聚合值，不含机器人动力学、footprint、动态障碍或控制可行性；
3. `execution_safe` 仍继承 informative graph 的 unknown 门限语义，不等同完整碰撞安全证明；
4. Frontier 基于 `/plane_OccMap` unknown，不完全等价经典 SLAM occupancy frontier；
5. 距离按当帧候选最大值归一化，候选集大变时 score 标尺也会改变，hysteresis 只能缓和而不能消除此效应；
6. 权重只做 baseline 验证，没有跨场景标定或敏感性实验；
7. 当前只输出 graph path，没有局部可执行轨迹和闭环到达判断。

## 20. Interface for Local Planner

下一阶段若接 local planner，最少需要：

1. 消费 `GreedyTarget.valid/node_id/position/header`，并检查 frame 与图版本；
2. 将 target position 转换成 planner 已定义的 goal 消息，而不是直接发布速度；
3. 反馈 accepted / reached / failed / cancelled 状态；
4. 目标执行期间继续检查目标是否消失、visited 或路径变 unsafe，并定义取消规则；
5. 明确 graph path 只是全局离散参考，局部 planner 仍需做 footprint、碰撞和控制约束；
6. 建立 watchdog、超时、急停和无安全路径时的停止行为。

这些接口本轮均未连接，代码中没有自动 `cmd_vel` publisher。

## 21. Recommended Next Step

本轮成功标准已满足，应在此停止。建议下一轮单独做 `Target → LRAE Local Planner` 的接口适配和低速
闭环安全测试；在开始前冻结本 baseline 的参数与本报告证据，不在同一轮引入学习算法。

最终 12 个问题回答如下：

| # | 问题 | 回答 |
|---:|---|---|
| 1 | robot current node 如何确定？ | 在 `map` 帧找离 `/laser_odom_init` 最近的图节点，并要求距离不超过默认 3.0 m。 |
| 2 | 使用 Euclidean 还是 Graph shortest path？ | 目标距离使用 execution-safe 子图上的 Dijkstra shortest path；欧氏距离只用于 current node 匹配。 |
| 3 | 为什么？ | 直线距离无法表达障碍绕行、断连和不可执行 edge，会低估真实安全路径。 |
| 4 | execution-safe edge 如何参与？ | 只有 `execution_safe=true` 的边进入邻接表；其他边对路径搜索不可见。 |
| 5 | candidate 过滤条件？ | 未 visited、utility>0.1、target risk<0.8、safe 子图可达且路径存在。 |
| 6 | 三项如何进入 score？ | `1.0×U - 0.3×D_norm - 0.5×path_mean_risk`，均可通过 ROS param 调整。 |
| 7 | path terrain risk 如何计算？ | `Σ(mean_risk×distance)/Σdistance`，另记录路径 max 与 integrated risk。 |
| 8 | Frontier-only 与 Terrain-aware 会不同吗？ | 会。真实记录中 31 帧瞬时最优目标不同。 |
| 9 | 什么真实场景发生？ | 例如 seq 258，Distance-aware 选近的 40，但 312 的路径风险更低，Terrain-aware 瞬时选择 312。 |
| 10 | hysteresis 是否减少抖动？ | 是。39 帧阻止不足 0.1 的小幅优势触发切换；全程只发生 3 次有效切换。 |
| 11 | 无可达 Frontier 如何处理？ | 发布 `valid=false` 和明确 reason，不保留假目标、不越过 unsafe edge、不发送运动命令。 |
| 12 | 接 local planner 需要什么？ | 目标消息适配、执行状态反馈、失效/变 unsafe 取消、到达判定、watchdog 与局部碰撞安全接口。 |

**最终结论：Greedy Selector 已能在 execution-safe 图上稳定、确定且可解释地选择目标，完整记录候选
排序，并在线处理断连、目标消失与图更新；本轮没有进入 local planner、自动运动或 DRL。**
