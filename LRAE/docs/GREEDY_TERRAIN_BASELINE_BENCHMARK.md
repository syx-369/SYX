# Greedy-Terrain Baseline Benchmark

> 核验日期：2026-09-19  
> 工作空间：`/home/ni/SYX/LRAE`  
> 基线名称：`Greedy-Terrain-v1`  
> 总结：Scene 1 的闭环可重复运行，但 Scene 2–4 均未通过仿真前端 smoke test；因此当前是**合格的 Scene 1 工程基线**，还不是可支持跨场景论文结论的完整 benchmark。

## 1. Frozen Baseline Version

冻结版本使用 Git HEAD `ada92d26c17492f704a9d409b38b7d53e5d11f28`，对应已核验的
FitPlane 质心初始化修复。当前 `terrain_graph/` 尚未被 Git 跟踪，不能诚实地用一个 Git tag 单独代表
全部基线源码，所以本轮没有伪造 tag，而采用三层冻结：

1. Git HEAD；
2. [greedy_terrain_v1_manifest.json](../terrain_graph/config/greedy_terrain_v1_manifest.json) 中 17 个关键文件的 SHA-256；
3. 每次运行的 `rosparams.yaml` 与 launch arguments。

manifest 自身 SHA-256 为
`67419089cac38c10620ae633b15c65310f5602d213f6fa02a699f7b9eaf38fc2`。三次正式运行逐项检查
36 个 ROS 参数，全部通过；各 run 之间只有 CSV/JSONL 输出路径不同。`tie_epsilon=1e-9` 没有写入参数服务器，
由已冻结的 `greedy_selector.py` 默认值及文件哈希保证。

冻结参数包括：Graph `2.0 m / 4.5 m / 0.15 m / 0.9 m / 1 Hz`，Frontier radius `6.0 m`，
visited radius `2.1 m`，execution unknown ratio `0.3`，Greedy 权重 `1.0 / 0.3 / 0.5`，
switch margin `0.1`，target risk threshold `0.8`，goal tolerance `1.5 m`，lookahead `3.0 m`，
以及 local planner/path follower 速度 `0.25 m/s`。本轮未改变 score、阈值、Graph 语义、控制律或这些参数。

新增内容仅限 benchmark 启动、输出路径透传、采集、汇总和绘图。最终回归为 **47 tests、0 errors、
0 failures、0 skipped**。

## 2. Experiment Protocol

固定协议见 [benchmark_protocol.json](../terrain_graph/artifacts/benchmark/benchmark_protocol.json)：

- 严格按 Scene 1→2→3→4 串行运行，不并行占用 Gazebo；
- 每个 run 独立重启 roscore、Gazebo、terrain frontend、Graph、Greedy、manager 和 local planner；
- 上游未暴露 Gazebo random seed，因此记录为 `random_seed_supported=false`，不能声称固定 seed；
- Scene 1–4 先各做一次 20 s smoke；只有通过 smoke 的场景进入完整测试；
- 完整测试使用**就绪后 120 s 仿真时间**，墙钟只用于计算 RTF 和资源成本；
- 就绪要求真实收到 terrain map/odometry，并观测到 Plane、Informative Graph、Greedy 和 local planner 更新；
- 固定时长结束记为 `TIME_LIMIT`。没有 ground-truth 覆盖完成条件，因此不把时限结束伪写成 `SUCCESS`，
  也不把仍在执行的目标伪写成取消或失败；
- 每次运行自动记录 Git commit、manifest hash、scene、声明/实测起点、launch arguments、ROS 参数、
  Gazebo world properties 和 `/cmd_vel` 发布者。

120 s 窗口用于本轮资格测试与三次重复，不等价于长航程覆盖实验。若后续修复 Scene 2–4，应保持现有参数，
再把统一窗口扩展到论文协议所需的 300 s 或更长，而不是拿不同窗口直接比较。

## 3. Metrics

本轮不报告虚假的 coverage percentage。核心指标定义如下：

- known area：`known_cells × map_resolution²`；同时保留起点、终点、峰值和净增量；
- travelled distance：对 `/laser_odom_init` 相邻 map-frame 位置累加，单步大于 `2 m` 的跳变不计；
- 距离效率：`known area gain / travelled distance`；
- 时间效率：`known area gain / simulation duration`；
- reach/cancel/failure rate：分别除以正式窗口内相交的 selected target 数；
- selected path mean/max risk：在目标 accepted 时，从同一 ranking frame 的实际候选提取；
- counterfactual：在同一 Graph、同一 execution-safe 候选集上离线读取 Frontier-only、Distance-aware 和
  已部署 Terrain-aware（含 hysteresis）目标，不执行另外两个 controller；
- runtime health：仿真时间口径的 LiDAR、registered cloud、Plane、Graph、Greedy、planner Hz，以及墙钟 RTF/CPU。

每个正式 run 均生成 `summary.json`、`runtime.csv`、`goal_cycles.csv`、`target_decisions.csv`、
`failure_events.csv`、原始 ranking JSONL 和参数/启动证据。统一入口为
[benchmark_summary.csv](../terrain_graph/artifacts/benchmark/benchmark_summary.csv)、
[scene_summary.csv](../terrain_graph/artifacts/benchmark/scene_summary.csv) 和
[smoke_summary.csv](../terrain_graph/artifacts/benchmark/smoke_summary.csv)。

## 4. Scene 1 Repeatability

Scene 1 使用 world `scene_1`，声明出生点 `(-14, -14, 0.3)`；定位链路以启动位置为 map 原点，实际首帧
odom 已分别保存在 `start_odom.csv`。三次正式运行均为 `VALID + TIME_LIMIT`，没有丢弃任何正式 run。

| Run | known start→end / m² | gain / m² | distance / m | gain/distance / m²/m | selected / reached / cancelled / failed |
|---|---:|---:|---:|---:|---:|
| run01 | 82.44→394.29 | 311.85 | 13.25 | 23.54 | 4 / 3 / 1 / 0 |
| run02 | 19.71→266.22 | 246.51 | 6.58 | 37.48 | 3 / 3 / 0 / 0 |
| run03 | 90.63→490.77 | 400.14 | 26.02 | 15.38 | 6 / 5 / 0 / 0 |
| mean ± std | — | **319.50 ± 62.95** | **15.28 ± 8.07** | **25.47 ± 9.12** | 4.33 / 3.67 / 0.33 / 0 |
| min–max | — | 246.51–400.14 | 6.58–26.02 | 15.38–37.48 | — |

结论是：Scene 1 的**闭环存活性可重复**，3/3 均完成 120 s、持续更新并产生多个 goal cycle；但性能不是
低方差确定量，distance 和单位路程收益的变异明显。初始地图形成时序、动态图候选形成和
`WAITING_FOR_VALID_TARGET` 时间是主要方差来源。因此不能把“一次漂亮轨迹”当成代表值。

![Known area versus simulation time](../terrain_graph/artifacts/benchmark/charts/known_area_vs_time.png)

## 5. Scene 2 Qualification

Scene 2 使用上游 world `scene_2` 和出生点 `(-27, -27, 0.3)`。smoke 运行约 185 s 墙钟后仍没有可读取的
`/clock`、odometry 或 terrain map 消息，闭环根本没有启动，最终记为
`INVALID / INFRASTRUCTURE_ERROR`。Gazebo 日志停在 world/model 加载阶段，并出现 10 次
`Non-unique names detected` 警告。

这里不能把 warning 单独认定为根因，因为可运行的 Scene 1 也会出现同类 warning；能确认的失败层级是
**Gazebo world/model 启动层**，不是 Terrain Graph、Greedy 或 local planner。完整失败日志保留在
`terrain_graph/artifacts/benchmark/smoke/scene2/run01/`。

## 6. Scene 3 Qualification

Scene 3 使用 world `scene_3` 和出生点 `(-18, -20, 0.5)`。在放宽到 240 s 启动上限后仍无有效
`/clock`/odometry/map，记为 `INVALID / INFRASTRUCTURE_ERROR`。Gazebo ROS API plugin 已开始加载，
控制台累计 92 次模型 non-unique-name 警告，但没有进入可运行仿真。

失败同样发生在 **Gazebo world/model 启动层**，早于 Scout sensor、FitPlane、Graph 和 Greedy 的功能验证。
失败证据位于 `terrain_graph/artifacts/benchmark/smoke/scene3/run01/`。

## 7. Scene 4 Qualification

Scene 4 使用 world `scene_4` 和出生点 `(0, 0, 0.5)`。该 world 文件最大；等待 240 s 后仍无
`/clock`/odometry/map。与 Scene 2/3 不同，日志中连 “Finished loading Gazebo ROS API Plugin” 都没有出现，
也没有 non-unique-name 输出，说明它更早卡在 Gazebo world 加载阶段。该 run 保留为
`INVALID / INFRASTRUCTURE_ERROR`，证据位于
`terrain_graph/artifacts/benchmark/smoke/scene4/run01/`。

## 8. Cross-scene Results

| Scene | Smoke | 完整 run | 结论 |
|---:|---|---:|---|
| 1 | PASS，20 s | 3 × 120 s，3/3 valid | 可重复运行，但定量方差较大 |
| 2 | FAIL | 0 | Gazebo world/model 未进入有效仿真 |
| 3 | FAIL | 0 | Gazebo world/model 未进入有效仿真 |
| 4 | FAIL | 0 | Gazebo world 未完成加载 |

所以本轮已经完成了“跨场景资格检查”，但没有获得“跨场景算法性能”。Scene 2–4 的空值不是缺失后被隐藏，
而是明确的基础设施失败；`scene_summary.csv` 保留了 smoke 状态和零个完整 run。

## 9. Exploration Efficiency

Scene 1 平均 known area gain 为 **319.50 ± 62.95 m²**，范围 `246.51–400.14 m²`；平均实际行程
为 **15.28 ± 8.07 m**。逐 run 比率的平均值为 **25.47 ± 9.12 m²/m**，范围
`15.38–37.48 m²/m`。按 120 s 仿真时间计算，面积增长率为 **2.663 ± 0.525 m²/s**。

这些值是动态局部 terrain map 的已知面积增量，不是完整场景覆盖率。Frontier 不要求单调：三次末值分别
为 2114、1264、542 cells；visited nodes 末值分别为 7、4、14。

![Known-area gain per distance](../terrain_graph/artifacts/benchmark/charts/known_area_gain_per_distance.png)

## 10. Goal Execution Statistics

正式窗口合计 selected 13 个目标：

- REACHED：11，合并 reach rate `11/13 = 84.62%`；
- CANCELLED：1，合并 cancel rate `1/13 = 7.69%`；
- FAILED/TIMEOUT：0；
- run03 在固定时限结束时 target 371 仍在执行，占 `1/13 = 7.69%`，未伪记为失败或取消。

逐 run reach rate 为 75%、100%、83.33%，算术均值 `86.11% ± 10.39%`；cancel rate 为 25%、0%、0%，
均值 `8.33% ± 11.79%`。run01 的唯一取消原因为 `target disappeared`，符合执行层动态重验证规则。

![Goal execution outcomes](../terrain_graph/artifacts/benchmark/charts/goal_execution_counts.png)

## 11. Terrain-aware Decision Statistics

三次运行共记录 303 个 valid Graph decision frames。已部署 Terrain-aware 目标与离线反事实的差异为：

| 对比 | 不同 frame | pooled frame ratio | 目标变更事件中的不同次数 |
|---|---:|---:|---:|
| Terrain-aware vs Frontier-only | **185 / 303** | **61.06%** | **8 / 20** |
| Terrain-aware vs Distance-aware | **105 / 303** | **34.65%** | **5 / 20** |

“frame”统计每个 1 Hz Graph 快照；“目标变更事件”只在已部署目标 ID 发生变化时计一次，可避免长时间保持同一
目标把差异重复放大。这里的已部署 Terrain-aware 包含 `target_switch_margin=0.1` hysteresis；
`target_decisions.csv` 也同时保留了无 hysteresis 的瞬时 Terrain-aware best ID，方便后续重新分析。

平均 selected path mean risk（先逐 run 聚合）为 **0.238 ± 0.053**；每个 run 的最大 executed path risk
为 0.602、0.602、0.367，三次全局最大值为 **0.602**，低于 target risk hard threshold `0.8`。

这些数据证明 terrain/distance 项在 Scene 1 的真实动态图上经常改变选择；由于 Scene 2–4 没有进入 Graph，
**不能证明不同场景中 terrain risk 都会产生同样影响**。

![Terrain-aware counterfactual changes](../terrain_graph/artifacts/benchmark/charts/terrain_target_change_ratio.png)

## 12. Failure Analysis

失败按层级分开统计：

1. 仿真基础设施：Scene 2、3、4 各 1 次 smoke 失败，均未进入有效 `/clock`/odom/map，不能归因给 Greedy；
2. 动态表示：Scene 1 run01 有 1 次 `CANCELLED: target disappeared`，系统停止旧目标并继续重选；
3. Planner/manager：三次正式运行均无 `FAILED`、`TIMEOUT` 或 `SAFE_STOP`；
4. 实验终止：三次均为固定 `TIME_LIMIT`，其中 run03 有一个 active target，明确列为非失败事件；
5. warm-up：正式窗口前已结束的目标不计入 13 个 selected target，原始日志仍保留。

没有删除失败 smoke，也没有重跑并用“更好看的那次”覆盖。Scene 2–4 若要排除，理由只能是明确的 Gazebo
基础设施错误；它们仍出现在 smoke 汇总和最终报告中。

## 13. Runtime Health

Scene 1 三次正式运行的跨 run 均值如下：

| 指标 | mean ± std（仿真时间 Hz，CPU/RTF 除外） |
|---|---:|
| Velodyne | 9.997 ± 0.004 Hz |
| registered cloud | 4.994 ± 0.004 Hz |
| Plane map | 4.992 ± 0.000 Hz |
| Informative Graph | 1.000 ± 0.000 Hz |
| Greedy | 1.000 ± 0.000 Hz |
| local planner path | 4.149 ± 0.612 Hz |
| Gazebo RTF | 0.780 ± 0.008 |
| sensor_conversion CPU | 39.40% ± 4.14% |
| FitPlane CPU | 10.05% ± 1.64% |

三次 `/cmd_vel` 现场快照都只有 `/pathFollower` 一个 publisher；Execution Manager 只是 subscriber/监控者。
三次未见持续 Hz 衰减、节点 crash 或 watchdog 误触发。36 个冻结参数全部匹配，因此正式 run 没有因参数漂移
被判 invalid。

## 14. Current Bottlenecks

当前最大阻塞是 **LRAE 多场景 Gazebo world/model 启动可靠性**：Scene 2–4 在算法启动前就失败，使任何
“跨场景 terrain-aware 优势”结论都不成立。第二个瓶颈是 Scene 1 的高方差：相同出生点下，初始 map/Graph
形成时序和无合格候选等待时间差异明显。第三个是已知的 `sensor_conversion` 累计云工程热点；本轮 120 s
未造成刷新率衰减，但 CPU 均值约 39.4%，更长运行仍需压力测试。

算法层当前暴露的问题较轻：动态图节点消失会导致取消，Greedy 是 myopic 且归一化受候选集变化影响，
reached 仍是 1.5 m 几何容差。这些属于未来可比较的算法/接口限制，但不是 Scene 2–4 起不来的原因。

## 15. What the Baseline Can and Cannot Prove

当前结果可以证明：

- 冻结配置在 Scene 1 可独立重启并稳定完成固定时长闭环；
- Sense→Map→Graph→Select→Plan→Move 链路能完成多个目标周期；
- 实际 Terrain-aware 目标在大量同帧候选上不同于两个离线反事实；
- 执行层能处理目标消失，并保持 `/cmd_vel` 唯一发布者和 watchdog 健康。

当前结果不能证明：

- Scene 2–4 或未见场景上的泛化性能；
- Terrain-aware 优于 Frontier-only/Distance-aware 的因果收益，因为后两者没有实际闭环执行；
- 完整场景 coverage、最优权重、统计显著性或真实机器人安全；
- 300 s 以上长航程的刷新率、累计云内存和控制稳定性。

## 16. Readiness for Learning Policy

现有消息接口、固定 lattice ID、完整 ranking、Execution Manager、安全重验证、统一指标和自动 runner，已经
足以作为未来学习型 selector 的**工程骨架**。学习策略应只替换候选排序层，并继续输出与
`GreedyTarget` 等价的 target/score/risk/path 信息；不得接管 `/cmd_vel`，不得绕开 execution-safe Graph。

但当前 baseline 还不足以作为正式跨场景 DRL 论文对照组：只有 Scene 1 有有效数据，且只有 3 次 120 s run。
如果现在训练，训练/评估很可能被 Scene 1 特有的启动与地图时序绑住，最终无法区分策略提升和仿真工程偏差。

## 17. Recommended Next Step

下一步不应进入 SAC、GAT、DRL、learning 或参数调优。应单独开一轮“仿真场景资产资格修复”：

1. 在不改变几何语义的前提下定位 Scene 2/3 的 SDF/model name 冲突或加载阻塞，以及 Scene 4 更早期的
   world 加载阻塞；先用 `/clock + spawn service + Scout sensor` 做最小复现；
2. 修复必须形成独立 commit，并对 Scene 1 做回归，不能与 Greedy 参数调整混在一起；
3. Scene 2–4 smoke 全部通过后，复用本轮 manifest 参数和 runner，各跑至少 3 次统一时长；
4. 将论文正式协议扩展到至少 300 s、多独立 run，并先冻结 ground-truth/known-area 评价边界；
5. 完成跨场景 baseline 后，再进入只替换 target selector 的 Learning Policy。

本轮要求的 15 个问题直接回答如下：

1. **Scene 1 是否可重复？** 可重复运行：3/3 valid；但效率和行程方差不小，不能称为数值高度确定。
2. **Scene 2–4 哪些可以直接运行？** 本轮没有一个通过 smoke，均不能直接进入闭环 benchmark。
3. **哪些 Scene 失败？** Scene 2、3、4。
4. **失败发生在哪一层？** Gazebo world/model 启动层，早于 Terrain Graph、Greedy 和 local planner。
5. **平均 known area gain？** Scene 1 为 `319.50 ± 62.95 m²`。
6. **单位路程获得多少 known area？** 逐 run 平均 `25.47 ± 9.12 m²/m`。
7. **reach/cancel rate？** 合并为 `84.62% / 7.69%`；另有 7.69% 在时限结束时仍执行，failure 为 0。
8. **Terrain-aware 与 Frontier-only 有多少次不同？** 185/303 个 frame；按目标变更事件计 8/20 次。
9. **Terrain-aware 与 Distance-aware 有多少次不同？** 105/303 个 frame；按目标变更事件计 5/20 次。
10. **不同场景中 terrain risk 是否真正影响选择？** 只能确认 Scene 1 会影响；Scene 2–4 无 Graph 数据，不能跨场景作答。
11. **当前最大工程瓶颈？** Scene 2–4 的 Gazebo world/model 启动可靠性。
12. **哪些属于算法问题？** myopic Greedy、动态节点消失取消、候选归一化变化和几何 reached 语义。
13. **哪些属于 LRAE/仿真工程问题？** Scene 2–4 world 加载、模型命名/兼容性嫌疑、启动时序，以及长期累计云热点。
14. **baseline 是否足够作为未来 DRL 对照组？** 足够作为 Scene 1 工程对照骨架；不足以作为正式跨场景论文对照。
15. **下一步是否应该进入 Learning Policy？** **不应该。** 先修复并补齐 Scene 2–4 的跨场景统计。

本轮到此停止，不进入学习策略或参数调优。
