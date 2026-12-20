# Scene 3 Cold-start Connectivity Diagnosis

> 日期：2026-09-20<br>
> 结论状态：诊断完成；未修改或部署任何 baseline 参数/算法<br>
> 诊断对象：`Greedy-Terrain-v1`，Scene 3，出生点 `(-18, -20, 0.5)`

## 1. Problem

正式 benchmark 的 Scene 3 出现明确双峰：run01 在约 90 s 后形成安全连通并开始探索；run02/run03 在完整 300 s 内维持极小 Graph、无可达目标。三次运行使用相同提交、参数、场景和出生点，且控制器、LiDAR、Plane、Graph、Greedy 均持续工作，不属于 infrastructure invalid run。

本轮的核心结论是：

**最早可证实的分叉发生在初始 Terrain Map 的局部栅格分类层，随后被固定 2 m lattice 放大成 Graph 拓扑的 0/1 差异。** 失败型地图并非没有形成，也并非没有 Frontier；它在机器人附近形成了约 55 个可通行格，但大部分固定 lattice 点仍为 unknown，唯一两个节点之间又被 raw=99 inflation 截断，最终候选全部在 safe reachability 层被过滤。`unknown_ratio=0.3` 是后期恢复机会的第二道门，但不是初始 `2 nodes / 0 base edge` 的原因。

## 2. Frozen Baseline

本轮未修改以下冻结项：

- Terrain Graph：`node_resolution=2.0`、`edge_radius=4.5`、`sample_step=0.15`、`neighborhood_radius=0.9`；
- Informative Graph：`frontier_radius=6.0`、`visited_radius=2.1`、`max_execution_unknown_ratio=0.3`；
- Greedy 权重、utility/risk 门限、Execution Manager；
- FitPlane、`sensor_conversion`、local planner、Scout 出生点及控制链。

四次 120 s 诊断运行均通过 `greedy_terrain_v1_manifest.json` 哈希核验。关键冻结文件的 SHA-256 与 manifest 一致。新增内容只有只订阅 topic 的诊断探针、离线分析脚本，以及 runner 的可选 sidecar 启动参数；探针不发布地图、Graph、目标或控制消息。

本轮实际新增了 1 次 15 s instrumentation 冒烟和 4 次 120 s 诊断，共 5 次，没有超过上限。冒烟仅用于验证采集链，正式诊断结论使用后四次 120 s run。

## 3. Existing Run Comparison

已有正式 run 在统一 `t=0~120 s` 时间轴上的关键状态如下。完整逐检查点数据见 [existing_formal_timeline.csv](../terrain_graph/artifacts/scene3_coldstart_diagnosis/analysis/existing_formal_timeline.csv)。

| run | t (s) | known cells | nodes / base edges | safe edges | eligible / reachable | Greedy |
|---|---:|---:|---:|---:|---:|---|
| run01 | 0 | 205 | 2 / 0 | 0 | 1 / 0 | all candidates unreachable |
| run01 | 60 | 220 | 2 / 0 | 0 | 1 / 0 | all candidates unreachable |
| run01 | 90 | 228 | 3 / 2 | 1 | 2 / 1 | valid target |
| run01 | 120 | 890 | 12 / 27 | 26 | 9 / 8 | valid target |
| run02 | 0 | 191 | 2 / 0 | 0 | 1 / 0 | all candidates unreachable |
| run02 | 60 | 215 | 3 / 2 | 0 | 2 / 0 | all candidates unreachable |
| run02 | 90 | 223 | 3 / 2 | 0 | 2 / 0 | all candidates unreachable |
| run02 | 120 | 261 | 2 / 0 | 0 | 1 / 0 | all candidates unreachable |
| run03 | 0 | 185 | 2 / 0 | 0 | 1 / 0 | all candidates unreachable |
| run03 | 60 | 217 | 2 / 0 | 0 | 1 / 0 | all candidates unreachable |
| run03 | 90 | 223 | 3 / 2 | 0 | 2 / 0 | all candidates unreachable |
| run03 | 120 | 251 | 2 / 0 | 0 | 1 / 0 | all candidates unreachable |

因此，0–10 s 和 10–30 s 三次正式 run 从已有粗粒度指标上几乎同型；30–60 s 开始偶发第三节点；60–90 s 的决定性差异是 run01 出现 1 条 safe edge，而 run02/run03 的两条 base edge 均不 safe；90–120 s 后 run01 因运动进入正反馈，地图和 Graph 快速扩张。

正式 run01 的首次 valid target 为 `t≈89.771 s`，首次满足指定 `T_graph: nodes>=5 && edges>=1` 为 `t≈95.772 s`。run02/run03 四个事件均 timeout。

## 4. Early Robot Pose

新诊断同时记录 `/base_pose_ground_truth` 和相对坐标 `/laser_odom_init`。四次 run 在尚未运动的第一帧，世界坐标范围为：

| quantity | min | max | range |
|---|---:|---:|---:|
| x (m) | -17.999851 | -17.999843 | 0.000008 |
| y (m) | -20.001774 | -20.001676 | 0.000097 |
| z (m) | 0.234840 | 0.234845 | 0.000005 |
| roll (deg) | -0.00903920 | -0.00903804 | 0.00000116 |
| pitch (deg) | 0.00000278 | 0.00000284 | 0.00000006 |
| yaw (deg) | 0.007729 | 0.008017 | 0.000288 |

这些差异远小于能解释地图拓扑双峰的尺度。`base_link -> velodyne` 的 URDF 高度为 `+0.3 m`；所有诊断 run 使用同一静态传感器几何。

旧正式记录中的 `/laser_odom_init` 起始 z 为 run01 `-0.1671 m`、run02 `-0.1260 m`、run03 `-0.1643 m`。但该 topic 在 `slam_output.cpp` 中以第一帧位姿为零点，并且旧数据只抓取了计时开始时的一帧，不能将这 4 cm 差异直接解释为世界坐标沉降。新的 ground-truth 连续记录没有支持显著的初始高度、roll 或 pitch 分叉。

Gazebo 模型没有发布独立 wheel-contact sensor，本轮不能直接比较接触力；body pose、稳定后高度和姿态是可用的接触/沉降代理证据，未见成功/失败分组差异。

## 5. Registered Point Cloud

移动前第一帧的累计 `/registered_point_cloud` 空间统计如下：

| run | points | XY 0.5 m voxels | 6 m points | ground-like points | x bounds (m) | y bounds (m) |
|---|---:|---:|---:|---:|---|---|
| diag01 | 4021 | 188 | 3454 | 2055 | [-1.271, 58.705] | [-2.694, 2.108] |
| diag02（成功） | 4024 | 188 | 3462 | 2073 | [-1.272, 58.706] | [-2.694, 2.107] |
| diag03（失败） | 4047 | 188 | 3477 | 2076 | [-1.270, 58.713] | [-2.694, 2.105] |
| diag04（失败） | 4006 | 188 | 3448 | 2076 | [-1.275, 58.704] | [-2.692, 2.107] |

这里的 ground-like 是跨 run 比较用的操作性定义：机器人基座以下 `0.10~2.00 m` 且位于 6 m 半径内的回波，不等价于语义地面分割。

成功 diag02 与失败 diag03/diag04 的点数差不超过约 1%，XY voxel 数完全相同，局部点数、低位回波和 x/y bounds 也没有数量级差异。也就是说，**没有证据表明失败 run 的 registered cloud 在宏观上缺失或 topic 虽活着但没有有效空间覆盖**。仍不能排除毫米级姿态、单条 ray 落点或体素边界造成的点级差异；这些小差异经过 FitPlane、栅格化和 inflation 后可能被放大。

一旦 diag02 获得初始目标并运动，累计点云在 120 s 增长到 99,459 点；diag03/diag04 仍只有 5,397/5,411 点。这是初始连通成功后的正反馈结果，不是最早原因。趋势图见：

![Cold-start timeseries](../terrain_graph/artifacts/scene3_coldstart_diagnosis/analysis/coldstart_timeseries.png)

## 6. Terrain Map Formation

所有失败 run 都正常形成 `/plane_OccMap`。第一帧地图均约为 `101×14`、分辨率约 `0.3 m`，不是空图。诊断第一帧的 raw 分类为：

| run | known | raw 0–98 | raw 99 | raw 100 | unknown | nodes / base edges |
|---|---:|---:|---:|---:|---:|---:|
| diag01 | 224 | 56 | 124 | 44 | 1190 | 2 / 0 |
| diag02（成功） | 183 | 65 | 84 | 34 | 1231 | 3 / 2 |
| diag03（失败） | 194 | 57 | 99 | 38 | 1220 | 2 / 0 |
| diag04（失败） | 197 | 56 | 102 | 39 | 1217 | 2 / 0 |

成功 run 的总 known cells 反而不一定更多；关键是 raw `0–98` 的连续可通行表面更多、raw=99/100 更少，并且这些格恰好覆盖关键 lattice 坐标和连线。故问题不是“地图有没有形成”，而是**已形成的窄条地图中，可通行/膨胀/unknown 的局部分布不稳定**。

源码链路也与数据一致：累计 registered cloud 决定动态 World bounds；FitPlane 将未成功拟合的格保留为 unknown，将不可通行面写为 100，并对邻格写 99 inflation。Graph 再把所有 `raw>=99` 视为 blocked。

## 7. Local Traversable Connectivity

机器人中心 6 m、第一帧局部统计为：

| run | traversable | raw 99 | raw >=100 | 8-connected robot component | area (m²) | counterfactual component if 99 traversable |
|---|---:|---:|---:|---:|---:|---:|
| diag01 | 55 | 82 | 33 | 44 | 3.96 | 132 |
| diag02（成功） | 63 | 52 | 25 | 49 | 4.41 | 106 |
| diag03（失败） | 55 | 67 | 29 | 41 | 3.69 | 114 |
| diag04（失败） | 55 | 74 | 31 | 43 | 3.87 | 122 |

2 m 半径内各 run 的 traversable ratio 为 `25.5%~28.5%`，blocked ratio 为 `32.8%~35.0%`，unknown ratio 为 `38.0%~40.9%`。因此周围并非完全没有 traversable cells，但有效区域很小且被 unknown/raw99 带切碎。失败 run 把 raw99 离线视为可通行后，机器人连通 component 从 `41~44` 格跃迁到 `114~132` 格，说明 inflation 是强连通瓶颈。

局部地图可见窄、碎片化的通道；不过本轮没有直接的几何通道宽度/机器人 footprint 可行性证明，所以“存在特定 narrow gap”只能判为部分证据，不能把它单独宣布为根因。

## 8. Fixed Lattice Node Generation

第一帧约 30 个固定 lattice candidate 中：

| run | generated | unknown | blocked 99 | blocked 100 | other |
|---|---:|---:|---:|---:|---:|
| diag01 | 2 | 27 | 1 | 0 | 0 |
| diag02（成功） | 3 | 26 | 1 | 0 | 0 |
| diag03（失败） | 2 | 27 | 1 | 0 | 0 |
| diag04（失败） | 2 | 27 | 1 | 0 | 0 |

失败型共同生成：

- `(4,-2)`，raw=11；
- `(2,0)`，raw=5。

成功 diag02 额外生成 `(0,-2)`，raw=5；同一坐标在 diag01/03/04 为 unknown。仅这一个 candidate 的差异就改变了整个初始 Graph 拓扑。

成功/失败地图叠加固定 lattice 的对比见下图。青色圆点为生成节点，黑色叉为拒绝点：

![Initial map and lattice](../terrain_graph/artifacts/scene3_coldstart_diagnosis/analysis/initial_map_lattice_diag02_vs_diag03.png)

因此确实存在“有几十个 traversable cells，但固定 2 m lattice 只命中两个节点”的情况。局部 traversable area 与 Graph node 数之间不是平滑关系，而是明显的栅格相位/离散采样耦合。

## 9. Edge Rejection Analysis

失败型第一帧只有一个 node pair：`(4,-2) -> (2,0)`。

| distance | within 4.5 m | samples | known / unknown | raw99 hits | unknown ratio | result |
|---:|---|---:|---:|---:|---:|---|
| 2.828 m | yes | 20 | 15 / 5 | 9 | 0.25 | `BLOCKED`，不生成 base edge |

尽管 unknown ratio 只有 0.25，这条边仍在基础 Graph 层因 9 个 raw=99 采样点而被拒绝。因此初始失败明确是 **base edge=0**，不是“有 base edge 但 execution-safe=false”。关键连线上没有 raw>=100 命中，直接阻断者是 raw=99 inflation。

成功 diag02 因第三节点 `(0,-2)` 多出两组 pair，其中 `(0,-2)->(2,0)` 的 20 个采样全部 known、unknown ratio=0，成为安全桥；另一条水平边 unknown ratio=0.643，只是 exploration-only；原先两节点间的边仍被 raw99 阻断。

失败 diag03/diag04 后期偶尔出现 `(2,-2)` 第三节点和 2 条 base edge，但 unknown ratio 分别为 0.667 和 0.400，两条都超过 0.3。边界型 diag01 在 `t=57.798 s` 的同一竖直桥为 0.267，刚好通过。这解释了正式 run01 与 run02/run03 在约 60–90 s 的分叉。

本实现没有额外的 `NO_VALID_PATH` base-edge 分支；逐对统计中的该项始终为 0。完整 pair 记录保存在每个 run 的 `graph_diagnostics.jsonl.gz`，汇总见 [edge_unknown_ratio_samples.csv](../terrain_graph/artifacts/scene3_coldstart_diagnosis/analysis/edge_unknown_ratio_samples.csv)。

![Unknown ratio histogram](../terrain_graph/artifacts/scene3_coldstart_diagnosis/analysis/edge_unknown_ratio_histogram.png)

## 10. Execution-safe Connectivity

基础边与安全边的结论必须分两阶段：

1. **初始失败阶段**：2 nodes / 0 base edge / 0 safe edge。`0.3` 门限还没有机会生效。
2. **偶发第三节点阶段**：3 nodes / 2 base edges / 0 safe edge。此时 `0.400` 和 `0.667` 的 unknown ratio 使两条边都不是 execution-safe；run01/diag01 的关键边降到 `0.267` 后才连通。

指定事件时刻如下，单位为相对正式 benchmark 起点的仿真秒；`null` 表示 120 s timeout：

| run | T_graph | T_safe | T_candidate | T_target |
|---|---:|---:|---:|---:|
| diag01（边界型） | null | 57.798 | 57.798 | 57.798 |
| diag02（成功型） | 6.844 | 0.000 | 0.844 | 0.844 |
| diag03（失败型） | null | null | null | null |
| diag04（失败型） | null | null | null | null |

`T_graph` 的定义要求至少 5 nodes，所以 diag01 可以先产生安全目标而仍不满足 `T_graph`。diag02 的第一次 target 实际在正式计时前 `-1.156 s` 已被观察到；runner 在 Graph/Greedy/local planner 就绪确认期间已经允许 baseline 自主执行，所以其正式 t=0 时机器人已移动约 0.15 m。这一点已在分析中保留，没有把运动后的地图误认成纯初始地图。

## 11. Frontier and Candidate Funnel

失败 run 始终存在 Frontier。正式 run02/run03 在前 120 s 通常有约 `39~56` 个 frontier cells 和 `6~12` 个 clusters；诊断失败 run 也同型。

典型失败帧的漏斗为：

| stage | 2-node frame | 3-node frame |
|---|---:|---:|
| Total Graph Nodes | 2 | 3 |
| Unvisited Nodes | 1 | 2 |
| normalized utility > 0.1 | 1 | 2 |
| terrain risk < 0.8 | 1 | 2 |
| Reachable in Safe Graph | 0 | 0 |
| Final Greedy Candidates | 0 | 0 |

因此属于：

- 不是 Case A（没有 Frontier）；
- 初始兼有 Case B/C：大量 Frontier 未被稀疏 lattice 覆盖，已有合格节点又不可达；
- 第三节点出现后明确是 Case C：node 和 base edge 已有，但 safe graph 不连通；
- 不是 Case D：terrain risk 过滤没有清空候选；
- 不是 Greedy score 在候选内部选不出来。

完整每秒漏斗见 [diagnostic_checkpoints.csv](../terrain_graph/artifacts/scene3_coldstart_diagnosis/analysis/diagnostic_checkpoints.csv)。

## 12. Earliest Divergence Point

诊断 run 的最早 pre-motion 样本已经出现以下差异：

1. 世界姿态几乎一致；
2. registered cloud 宏观数量、bounds、局部密度几乎一致；
3. Terrain Map 中成功型为 65 个 raw 0–98、84 个 raw99，失败型约为 55–57 个 raw 0–98、99–124 个 raw99；
4. `(0,-2)` 在成功型为 raw=5，在失败型为 unknown；
5. Graph 因此从 `2 nodes / 0 edge` 跳到 `3 nodes / 2 base edges / 1 safe edge`；
6. Greedy 随后获得 reachable candidate，机器人运动，累计点云、地图和 Graph 进入正反馈扩张。

所以最早**可证实**的分叉层是 `Terrain Map formation/classification`，不是 Greedy。registered cloud 的点级细节仍可能是触发输入，但现有空间统计不支持大范围点云缺失；更准确的表述是：

```text
微小 scan / voxel / FitPlane 离散差异（触发，点级证据不足）
        ↓
初始 Terrain Map 可通行与 raw99 分布差异（最早实证层）
        ↓
固定 2 m lattice 只差一个桥接节点（强放大）
        ↓
base-edge raw99 阻断；后期再受 unknown_ratio=0.3 限制
        ↓
reachable candidates 0 或 >0
        ↓
静止自锁或运动扩图的双峰
```

## 13. Hypothesis Evaluation

| 假设 | 判断 | 证据 |
|---|---|---|
| H1 初始 Terrain Map surface coverage 本身不稳定 | **SUPPORTED** | pre-motion raw 0–98 为 65 vs 55–57，raw99 为 84 vs 99–124；关键点 raw=5 vs unknown。 |
| H2 固定 2 m lattice 与有效 terrain 区域相位耦合 | **SUPPORTED** | 约 30 个候选只生成 2/3 个节点；一个 lattice 命中差异直接翻转连通；离线 1.5/2.0/2.5 m 高度敏感。 |
| H3 99/100 inflation 切断局部连通 | **SUPPORTED（主要是 99）** | 唯一失败 pair 命中 9 个 raw99、0 个 raw>=100；raw99 counterfactual 显著扩大 component 并恢复 safe edge。 |
| H4 edge unknown_ratio > 0.3 导致 safe graph 断开 | **PARTIALLY SUPPORTED** | 初始 0 base edge 与门限无关；后期两条 base edge 的 0.400/0.667 确实全部不 safe，而 0.267 可通过。 |
| H5 Frontier 有，但没有安全 reachable node | **SUPPORTED** | 失败 run 有约 40–60 frontier cells，1–2 个 utility/risk 合格候选，均在 safe reachability 层归零。 |
| H6 初始姿态/接触导致 LiDAR 地面观测差异 | **NOT SUPPORTED** | ground-truth z 差约 5 μm，roll/pitch 差远小于 0.001°；无成功/失败分组。没有直接 contact-force topic，故不能证明完全不存在微观接触差异。 |
| H7 Greedy candidate filtering 本身是主要原因 | **NOT SUPPORTED** | Greedy 前已有 base/safe connectivity 失败；utility 和 terrain risk 阶段没有清空候选。 |

## 14. Additional Diagnostic Runs

四次 120 s run 均为 `VALID / TIME_LIMIT`：

| run | 类型 | target selected / reached | distance (m) | known area gain (m²) |
|---|---|---:|---:|---:|
| diag01 | 边界型，短暂连通后取消 | 1 / 0 | 0.547 | 11.79 |
| diag02 | 稳定成功型 | 7 / 4 | 29.600 | 447.93 |
| diag03 | 稳定失败型 | 0 / 0 | 0.065 | 6.48 |
| diag04 | 稳定失败型 | 0 / 0 | 0.066 | 6.39 |

diag01 的短暂 target 出现在 `t=57.798 s`，随后目标消失；本报告只把它用作 cold-start 连通边界证据，不展开 `TARGET_DISAPPEARED` 问题。所有 run 都未人工发布 `cmd_vel`、teleop、原地旋转或 nudging。

每秒数据、原始地图快照和逐 lattice/edge 记录位于：

- `terrain_graph/artifacts/scene3_coldstart_diagnosis/scene3/diag*/diagnostic/scene3_coldstart_timeseries.csv`
- `map_snapshots.jsonl.gz`
- `graph_diagnostics.jsonl.gz`

## 15. Offline Sensitivity Analysis

以下均使用已保存的首帧地图纯离线复算，没有部署到控制系统。

### Node resolution

| resolution | diag01 | diag02 | diag03 | diag04 |
|---:|---|---|---|---|
| 1.5 m | 2 nodes / 1 safe edge | 2 / 1 | 2 / 1 | 2 / 1 |
| 2.0 m | 2 / 0 | 3 / 1 | 2 / 0 | 2 / 0 |
| 2.5 m | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 |

这不是调参建议，而是直接证明该出生区域对离散 lattice spacing/phase 高度敏感。

### Edge radius

将 radius 离线改为 `3.5/4.5/5.5 m`，失败首帧始终是 `2 nodes / 0 edge`，因为唯一 pair 已在 2.83 m 内但被 raw99 阻断。单纯扩大 edge radius 无效。

### Unknown threshold

失败首帧将 threshold 离线改为 `0.2~0.6` 仍为 0 safe edge，因为没有 base edge；所以 0.3 不是初始主因。后期第三节点帧中，threshold 从 0.3 到 0.4 会让 unknown ratio=0.4 的竖直桥通过，这仅说明它是恢复阶段的次级临界门。

### Inflation and phase

仅离线把 raw99 当作 traversable 时，失败首帧从 2 nodes / 0 edge 变为 3 nodes / 2–3 base edges / 1 safe edge，机器人当前安全 component 从 1 增至 2。该结果只用于因果定位，不表示可以安全取消 inflation。

对 2 m lattice 做 16 组 `(x,y)` phase offset 后，各 run 的 node 数范围为 0–3；diag02 有 4/16 phase 产生 safe edge，diag04 有 2/16，说明格点相位可以翻转拓扑，但并非所有失败地图仅靠任意平移都能恢复。

完整结果见 [offline_sensitivity.csv](../terrain_graph/artifacts/scene3_coldstart_diagnosis/analysis/offline_sensitivity.csv)。

## 16. Root Cause

根因不是单一阈值，而是以下耦合机制：

1. Scene 3 出生区域的初始 FitPlane 地图是高度受限的窄条，raw 0–98、raw99 和 unknown 的局部分布在 run 间有小但关键的差异；
2. 固定 2 m lattice 对这类稀疏表面产生强 aliasing：约 55 个局部 traversable cells 只被采到 2 个节点；
3. 两个节点之间的唯一路径命中 9 个 raw99，基础边直接不存在；
4. 系统无目标时保持静止，累计扫描只缓慢增长，无法稳定打破该拓扑；
5. 偶发第三节点出现时，unknown ratio=0.3 又决定桥是 0.267（通过）还是 0.400（拒绝）；
6. 一旦通过，运动迅速增加视角和点云覆盖，形成成功正反馈；未通过则长期自锁。

因此最合适的分类是：**以 Terrain Map 表示不稳定为触发、以固定 Graph 离散采样和 inflation 为主要放大器的地图表示/图构建耦合问题**。仿真扫描的微小非确定性可能提供触发扰动，但没有证据支持机器人初始姿态或 Greedy 是主因。

## 17. Whether a Fix Is Needed

如果只评价当前 `Greedy-Terrain-v1`，run02/run03 的“无可达目标”是真实、有效的 baseline 失败，不能删除、改出生点或事后判 invalid。

但如果下一阶段要比较 Learning Policy，**需要先修复或显式设计冷启动机制**。否则策略效果会被“初始 Graph 是否偶然拿到一条桥”这一二值事件强烈混淆，训练/评测方差也会非常大。目前不应直接进入 Learning Policy。

## 18. Minimal Fix Options

本轮没有实施以下任何修复。下一轮建议按安全性和影响范围评审：

1. **优先候选：仅在机器人初始局部使用更密或多相位的候选采样，再沿用完全相同的 raw99 blocked 和 edge safety 检查。** 离线 1.5 m 结果证明它能消除本组首帧的 2 m aliasing，但必须验证不会引入不安全捷径。
2. 对 FitPlane 初始局部地图增加确定性的时序稳定/置信机制，使单帧 raw/unknown 抖动不直接翻转 Graph；该方案更靠上游、实现影响更大。
3. 若保留 2 m lattice，可设计只影响冷启动的多 phase lattice，并要求安全 component 稳定若干帧后才交给 Greedy。

不建议把以下做法当作首选修复：移动出生点、取消 raw99 inflation、盲目扩大 edge radius、直接放宽 unknown threshold。这些做法要么掩盖问题，要么离线证据显示对初始 0 base edge 无效，要么会降低安全约束。

## 19. Impact on Frozen Baseline

任何上述修复都会改变 Graph 可达性或地图时序，必须发布为新的 baseline 版本，例如 `Greedy-Terrain-v2`。`Greedy-Terrain-v1` 的现有 4×3 结果和本报告应原样保留，不能覆盖。

修复不只影响 Scene 3；更密/多相位采样会改变 Scene 1/2/4 的节点数、边数、候选集合、路径和计算量。因此修复后必须：

- 重跑 Graph/Greedy 单元与现场安全回归；
- 在四个场景使用同一新版本；
- 完整重跑 4×3 benchmark，不能只补跑 Scene 3；
- 明确区分 v1 与 v2，避免把旧结果和新策略混合比较。

## 20. Recommended Next Step

建议下一轮只做一个范围受控的基础修复实验：实现“局部冷启动多相位/更密 candidate sampling，但不放宽 raw99、terrain risk 和 unknown edge 安全约束”，先用已保存的四组地图离线验证，再做 Scene 3 小规模闭环资格测试。通过后冻结为 v2，并重跑全部 4×3；完成这些之前不要训练 GAT/SAC/DRL。

对任务要求的 20 个问题直接回答如下：

1. **最早差异在哪一层？** 最早实证差异在 Terrain Map 的局部 raw/unknown 分类；随后被 2 m lattice 放大。
2. **失败 run 的 Terrain Map 是否形成？** 是。约 `101×14`、0.3 m 分辨率，首帧约 189–224 known cells。
3. **机器人周围是否有足够 traversable cells？** 有约 55 个，但只构成约 `3.7~4.0 m²` 的碎片化局部 component，不足以被 2 m lattice 稳健覆盖。
4. **为什么只有约 2 个 nodes？** 约 30 个固定 lattice 点中 25–27 个为 unknown、1–3 个被 blocked，只有 `(4,-2)` 和 `(2,0)` 稳定命中可通行格。
5. **为什么没有 Graph edges？** 唯一两节点 pair 距离合格，但 20 个沿线样本中命中 9 个 raw99，基础边被拒绝。
6. **base edge 还是 safe edge 没有？** 初始是 base edge 就没有；后期偶发第三节点时有 base edge、但没有 safe edge。
7. **unknown_ratio=0.3 是主要原因吗？** 不是初始主因；它是后期第三节点出现后的次级门限。
8. **99/100 inflation 是否切断连通？** 是，证据主要指向 raw99；关键 pair 没有命中 raw>=100。
9. **Frontier 是否存在？** 存在，失败 run 通常仍有约 40–60 frontier cells。
10. **候选在哪层掉光？** 初始和后期均在 `Reachable in Safe Graph` 层归零；utility 和 terrain risk 层仍有候选。
11. **初始 pose/roll/pitch 是否显著不同？** 否，ground-truth 差异为微米/微度量级。
12. **registered cloud 空间分布是否不同？** 宏观点数、bounds、voxel 数和局部密度没有显著分组差异；点级微差仍可能触发 FitPlane 离散变化。
13. **固定 2 m lattice 是否放大差异？** 是，一个点从 unknown 变 raw=5 就能从失败翻到成功；离线 resolution/phase 极敏感。
14. **最可能根因是什么？** 初始 Terrain Map 局部分类波动与 raw99 inflation，经稀疏固定 lattice 放大，形成无 base edge 的自锁拓扑；0.3 门限进一步限制后期恢复。
15. **算法、地图表示还是仿真初始化？** 主要是地图表示与 Graph 离散构建的耦合；仿真/scan 微差可能是触发器，Greedy 不是主因。
16. **是否需要修改 baseline？** 为进入公平的 Learning Policy 对比，需要；但 v1 的失败结果应保留为真实结果。
17. **最小修复是什么？** 优先评估局部冷启动多相位或更密 candidate sampling，同时保持现有 blocked 与 execution-safe 规则。
18. **是否影响 Scene 1/2/4 公平性？** 会潜在影响节点、边、路径和算力，必须统一应用于所有场景。
19. **修复后是否必须重跑全部 4×3？** 是，必须作为新 baseline 版本完整重跑。
20. **现在可以进入 Learning Policy 吗？** 不可以；应先完成最小修复、资格核验和新一轮 4×3 baseline。

本轮到此停止：没有自动修复，没有调参，没有训练 Learning Policy。
