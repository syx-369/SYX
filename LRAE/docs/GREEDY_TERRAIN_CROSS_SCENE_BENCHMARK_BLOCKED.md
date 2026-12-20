# Greedy-Terrain Cross-scene Benchmark（受阻中止）

> **后续状态（2026-09-19）：本报告记录的 Scout 控制器阻塞已由提交 `27fa629` 修复。**
> 手动驱动、Scene 1 120 s 闭环和 Scene 2～4 短回归均已完成；详见
> `SCOUT_CONTROLLER_EXECUTION_CHAIN_REPAIR.md`。本文件继续保留，作为旧失败 run 的原始审计记录，
> 其中“受阻”结论只适用于修复前的数据。
>
> **最终状态（2026-09-20）：修复后新的 12-run 正式 benchmark 已全部完成且 12/12 VALID。**
> 最终结果见 `GREEDY_TERRAIN_CROSS_SCENE_BENCHMARK.md`；旧失败 run 未混入新统计。

> 核验日期：2026-09-19
>
> 工作空间：`/home/ni/SYX/LRAE`
>
> 基线名称：`Greedy-Terrain-v1`
>
> benchmark 分支：`benchmark/greedy-terrain-v1`
>
> 冻结提交：`04569da`（源码纳管）、`f67da56`（benchmark 工具）
>
> **结论：版本冻结与 benchmark 基础设施已完成并通过实测；但 12 个正式 run 在完成 2 个后被主动中止，原因是发现 Scout 全部 5 个控制器加载失败、机器人无法行走。本轮没有产生可用的跨场景性能结论，也没有生成 `GREEDY_TERRAIN_CROSS_SCENE_BENCHMARK.md`。**

## 0. 本轮为什么不是一份完整 benchmark 报告

原计划输出 `GREEDY_TERRAIN_CROSS_SCENE_BENCHMARK.md`，包含 Scene 1～4 各 3 次、共 12 个
300 s 正式 run 的统计。实际执行到第 2 个 run 时确认：**执行链失效，机器人只能原地打转，
无法前进。** 在这种前提下，known area gain、travel distance、reach rate、path risk 等
所有核心指标描述的都是"一台原地旋转的机器人"，写成 benchmark 报告等于伪造基线。

因此本轮如实输出这份受阻报告，记录：

1. 已经完成且可复用的版本冻结；
2. 已经完成且已验证的 benchmark 基础设施；
3. 阻塞缺陷的完整定位证据；
4. 两个已完成 run 的原始数据（作为缺陷证据，不作为性能结论）；
5. 一个与该缺陷无关的独立发现（Scene 3 图不连通）。

失败 run 与全部诊断证据均已保留，没有删除，没有重跑覆盖。

## 1. Frozen Version

`terrain_graph` 此前整体未被 Git 跟踪，本轮已纳入明确版本控制。

| 项目 | 值 |
|---|---|
| 分支 | `benchmark/greedy-terrain-v1` |
| 源码纳管提交 | `04569da0a7c4bfb15aa698a2a6d0755013aa42a2` |
| benchmark 工具提交 | `f67da56234fcde73314f7bf8c8b77995f1153b5b` |
| scene repair commit | `e233be50342e7bddcd2a3c9e6ff497d3577c7e9c` |
| manifest SHA-256 | `67419089cac38c10620ae633b15c65310f5602d213f6fa02a699f7b9eaf38fc2` |
| 冻结文件校验 | 17 个文件，**0 mismatch** |
| 单元测试 | **47 passed**（`PYTHONPATH=src`，禁用 plugin autoload） |

`04569da` 纳入 51 个文件：`terrain_graph` 的源码、`msg`、`launch`、`config` 与 `test`。

新增 `.gitignore` 排除：`terrain_graph/artifacts/`、`qualification/`、
`simworld/qualification/`、`*.bag`、`logs/ros/`、`__pycache__/`。大型实验 artifacts、
rosbag 与 roslaunch 运行期日志都不进入仓库；统计结论以报告、CSV 摘要和 manifest 哈希为准。

提交前已扫描暂存内容，无 API key / token / password / credential 泄漏（唯一命中是凭据
剥离代码本身的变量名判断逻辑）。

## 2. 参数冻结核验

本轮**没有修改任何算法内容，没有任何调参，没有 per-scene 特殊参数**。四个场景使用同一组
参数，由 manifest 三层冻结：Git 提交、17 个关键文件 SHA-256、运行时 ROS 参数快照。

已冻结并逐 run 校验的参数（节选）：

| 分组 | 参数 |
|---|---|
| Graph | `node_resolution=2.0`、`edge_radius=4.5`、`sample_step=0.15`、`neighborhood_radius=0.9`、`update_rate=1.0` |
| Informative Graph | `frontier_radius=6.0`、`visited_radius=2.1`、`max_execution_unknown_ratio=0.3` |
| Greedy | `w_info=1.0`、`w_dist=0.3`、`w_risk=0.5`、`min_frontier_utility=0.1`、`max_target_terrain_risk=0.8`、`target_switch_margin=0.1` |
| Execution | `goal_tolerance=1.5`、`waypoint_lookahead_distance=3.0`、`base_timeout=20.0`、`timeout_per_meter=8.0`、`max_target_failures=2` |
| Local planner | `maxSpeed=0.25`、`autonomySpeed=0.25`、`autonomyMode=true` |

两个已完成 run 的 `rosparams.yaml` 与归档基线逐项 diff，**除输出文件路径外完全一致**。
这一点很重要：它排除了"参数漂移导致机器人不动"的可能。

`tie_epsilon=1e-9` 未写入参数服务器，由冻结源码默认值与文件哈希保证。

## 3. Benchmark 基础设施（已完成并验证）

以下工具全部为新增 benchmark 工具，不在 manifest 冻结范围内，未触碰 17 个算法文件。

### 3.1 `run_cross_scene_benchmark.py`

跨场景编排器：

- Scene 1→2→3→4 严格串行，禁止并行占用 Gazebo；
- 每个 run 之间强制清理 ROS/Gazebo 残留（先 SIGTERM 再 SIGKILL，并核验清理结果）；
- 每个 run 独立重启 roscore、Gazebo、terrain frontend、Graph、Greedy、manager 和 local planner；
- 计时在 READY 之后开始，Gazebo 加载时间不计入正式探索时间；
- 已有 `summary.json` 的 run 会跳过，避免覆盖既有结果；
- 失败 run 保留并记录到 `run_ledger.json`。

### 3.2 `sample_benchmark_resources.py`

资源采样 sidecar。冻结的 execution manager 只记录 sensor_conversion / fitplane CPU，
不记录 gzserver，因此用独立进程补足 gzserver CPU/RSS、各节点 CPU 与系统可用内存。

一个实现细节值得记录：**该 sidecar 刻意不引入 rospy**。最初版本用
`rospy.init_node` 订阅 `/clock`，但在 ROS master 就绪之前 `init_node` 会无限阻塞，而
sidecar 必须能先于 master 启动。改为按 `wall_timestamp` 与冻结 execution manager 已经
写出的 `runtime.csv(wall_timestamp, ros_timestamp)` 对齐，不需要自己订阅 `/clock`。

### 3.3 `summarize_greedy_benchmark.py`（扩展）

按协议要求补齐：

- **known area 的 end 与 peak 分别保留**，另记 `end_below_peak` 与 `peak_minus_end_m2`；
  动态地图末值可能小于峰值，不用 peak 代替 end；
- **分辨率从地图反推**（`sqrt(area/cells)`），不在分析代码里硬编码 0.3 m；
- **`ACTIVE_AT_END` 显式记录**为一行 goal cycle，计入 `selected_count` 但**不计为 FAILED**，
  也不进入 failure 统计；
- 失败按固定分类输出：`INFRASTRUCTURE_ERROR`、`TARGET_DISAPPEARED`、`PLANNER_FAILURE`、
  `TIMEOUT`、`WATCHDOG`、`TIME_LIMIT`；
- 新增长时退化分析（前半窗 vs 后半窗）与资源汇总；
- 每 run 输出 `version.json`、`launch_args.json`；
- **run 有效性与探索结果解耦**：`run_status` 只由基础设施与参数冻结决定，
  "整段窗口没有出现合格目标"单列为 `exploration_outcome`，避免把算法/场景结论
  伪装成基础设施失败；
- 基础设施失败的 run 也会写出分类失败证据与版本信息。

### 3.4 `aggregate_cross_scene_benchmark.py`

- `cross_scene_runs.csv`：统一 run CSV，列顺序按协议固定；
- `cross_scene_summary.csv`：场景级 mean/std/min/max；
- **macro 与 pooled 明确分开**：macro 先场景内平均再跨场景平均（每场景等权），
  pooled 为全部 valid run 混合，标注"场景难度不同，仅作参考"；
- `cross_scene_failures.csv`、`cross_scene_degradation.csv`；
- 5 张图表：known area gain、area gain per meter、goal outcomes、terrain change ratio、
  runtime health。

### 3.5 `benchmark_env.sh`

固定 ROS/Gazebo 解析路径，使所有 run 环境一致。两个踩到的坑已记录在脚本注释里：

1. `scout_v2.xacro` 依赖 `velodyne_description`，它在 LRAE 工作空间之外
   （`/home/ni/wildprom/src`）。catkin 的 `setup.bash` 不串联独立工作空间，必须显式追加
   `ROS_PACKAGE_PATH`，否则 Scout 的 URDF 无法生成，Gazebo 直接退出。
2. **不能把 `terrain_graph/src` 前置到 `PYTHONPATH`**：devel 空间才提供生成的
   `terrain_graph.msg`，源码目录会遮蔽该子模块，导致全部 4 个 Python 节点以
   `ModuleNotFoundError` 退出。只有单元测试才需要 `PYTHONPATH=src`。

### 3.6 安全处理

- 凭据类变量（含 `KEY`/`TOKEN`/`SECRET`/`PASSWORD`/`CREDENTIAL`）在子进程启动前
  从环境中剥离；
- **禁止把完整 `env` dump 写入 artifacts**；`launch_args.json` 明确标注
  `environment_dump_included=false`；
- 上一轮已发现的旧凭据日志没有复制进新 benchmark 目录。

### 3.7 基础设施验证结果

在正式 run 之前用短时长 pilot 逐项验证：

| 验证 | 结果 |
|---|---|
| Scene 1 端到端 25 s pilot | VALID，闭环进入 EXECUTING |
| Scene 2 / 4 短时 pilot | VALID |
| Scene 3 短时 pilot | 基础设施健康，但无 valid target（见第 6 节） |
| 资源 sidecar | 33 字段正常落盘，gzserver RSS ≈1550 MiB |
| summarizer | 分辨率反推 0.300、end/peak 并存、失败分类正确 |
| 聚合器 | 4 个 run 的 CSV、图表、macro/pooled 全部生成 |

## 4. 阻塞缺陷：Scout 控制器全部加载失败

### 4.1 现象

两个已完成的 300 s run 均为 reached = 0、全部 timeout，行程只有 4.7 m / 7.3 m。

`/cmd_vel` 全速率抓取 **7867 条消息**，结果是：

- `linear.x` **每一条都精确为 0.0**；
- `angular.z` 长期顶在 **±1.5708 rad/s**（即 `maxYawRate=90°/s` 上限）。

也就是机器人**一直原地打转，从未前进**。

### 4.2 根因

`controller_spawner` 日志显示 5 个控制器全部加载失败：

```
Failed to load scout_state_controller
Failed to load scout_motor_fr_controller
Failed to load scout_motor_fl_controller
Failed to load scout_motor_rl_controller
Failed to load scout_motor_rr_controller
Controller Spawner: Loaded controllers:      ← 空
Started controllers:                          ← 空
```

`rosservice call /controller_manager/list_controllers` 返回 `controller: []`。

### 4.3 判定性验证（绕开全部算法）

为了排除 Greedy / Graph / pathFollower 的嫌疑，做了一个只启动仿真、手动发布 `/cmd_vel`
的独立测试（`diagnose_manual_drive.py`）：

| 项目 | 值 |
|---|---:|
| 指令线速度 | 0.25 m/s |
| 持续时间 | 20 s |
| 期望位移 | 5.0 m |
| **实际位移** | **0.009 m** |
| `actuation_works` | **false** |

**结论：执行层本身失效，与 Greedy-Terrain-v1 算法无关。** 没有控制器，`/cmd_vel` 无论
由谁发布都无法驱动机器人。

### 4.4 与归档基线的对照

同一个 120 s 窗口、同一套参数、同一个 world、同一批二进制（自 09-18 未变）：

| | 行程 | 非零线速度帧 | known area |
|---|---:|---:|---:|
| 归档基线 scene1/run01 | 13.65 m | 58 / 121 | 394.3 m² |
| 本轮 scene1/run01 | 0.66 m | **0 / 121** | 102.9 m² |

`rosparams.yaml` 逐项 diff 仅差输出路径。因此**不是时长问题、不是参数漂移、不是算法问题**，
是环境层回归。

### 4.5 为什么上一轮 smoke 没有暴露这个缺陷

上一轮 Scene 1～4 的 A/B/C/D dry-run smoke 全部使用 `enable_execution:=false`，机器人
不进入自动目标执行，`/cmd_vel` 为 0 是**预期行为**。因此该缺陷在干跑资格测试中
**不可能被发现**。

另外需要修正一个此前过于乐观的判断：Scene 2～4 的"D 层 PASS"只证明收到了
`/terrain_graph/greedy_target` **消息**，并未证明该消息是 **valid** 的。Scene 3 在上一轮
的证据里其实已经是 `valid: False, reason: "all candidates unreachable"`。

### 4.6 待排查方向（本轮未修）

日志线索：

1. `gazebo_ros_control` / `controller_manager` 加载失败本身；
2. 可能的 spawn 时序竞态——同一日志中还有
   `Spawn status: SpawnModel: Entity pushed to spawn queue, but spawn service timed out
   waiting for entity to appear in simulation under the name scout/`；
3. `spawn_scout_v2.launch` 中 `controller_spawner` 与 `spawn_scout_model` 没有显式
   先后依赖，控制器可能在模型进入仿真之前就尝试加载。

按本轮"不改算法"的约束，也没有修改仿真启动链路；修复应单独一轮、单独 commit，
并对归档基线做回归。

## 5. 两个已完成 run 的原始数据（仅作缺陷证据）

**以下数字不构成任何性能结论**，它们描述的是一台无法行走的机器人。

| Run | 时长 | known gain | 行程 | selected | reached | timeout | 非零线速度帧 |
|---|---:|---:|---:|---:|---:|---:|---:|
| scene1/run01 | 301 s | 257.6 m² | 4.74 m | 4 | **0** | 3 | **0 / 302** |
| scene1/run02 | 301 s | 262.0 m² | 7.27 m | 6 | **0** | 4 | **0 / 302** |

值得注意的是 known area 仍在增长（257～262 m²）——因为原地旋转的 LiDAR 也会扫出新区域。
**这正说明 known area gain 单独不足以判断探索是否真的在进行**，必须与行程、reach rate
联合看。这是本轮一个有价值的方法论教训。

其他已记录但同样不可用作结论的量：

- Graph 生长正常（Scene 1 末期 44 节点 / 238 边 / 212 execution-safe 边）；
- Gazebo RTF ≈ 0.78，gzserver RSS ≈ 1550 MiB，300 s 内增长比例 ≈ 0.04%；
- registered cloud Hz 后半窗相对前半窗下降约 12.8%（5.00 → 4.36），
  属于 `sensor_conversion` 长时累计云的已知热点，本轮不修，仅记录。

## 6. 独立发现：Scene 3 图不连通

这是一个与控制器缺陷**无关**的独立问题。

| Scene | 可通行地图尺寸 | 末期 nodes | edges | execution-safe edges |
|---:|---|---:|---:|---:|
| 1 | 28.5 × 32.1 m | 17 | 63 | 39 |
| 2 | 32.7 × 32.7 m | 6 | 5 | 2 |
| **3** | **30.6 × 4.5 m** | **2** | **0** | **0** |
| 4 | 33.3 × 27.9 m | 7 | 12 | 10 |

Scene 3 的可通行区域是一条狭长条带，Graph 长期停在 2～3 个节点、**0 条 execution-safe 边**，
每一帧 Greedy 都返回 `all candidates unreachable`。即使跑满 120 s，也是
**0 个 valid target、known gain 仅 5.94 m²**。

原因是出生点 `(-18, -20)` 位于砖墙走廊内：12 m 范围内有 10 个
`brick_wall_hole_2_0_clone_*` 实例，最近的距离约 3.0 m。

**这是场景几何属性，不是 bug，本轮没有为此调参。** 但需要明确：即使控制器缺陷修复，
Scene 3 在当前出生点下仍然拿不到 goal-cycle 统计。后续要么接受 Scene 3 只提供
"无候选"这一类证据，要么单独讨论出生点（属于改变实验设定，需要显式决定）。

## 7. 本轮成功标准对照

| 项目 | 状态 |
|---|---|
| terrain_graph 正式纳入版本管理 | **完成** |
| Greedy-Terrain-v1 参数冻结 | **完成**（17 文件 0 mismatch，逐 run 校验） |
| Scene 1 3 runs | 未完成（2/3，且数据无效） |
| Scene 2 / 3 / 4 各 3 runs | **未开始** |
| 每 run 300 s simulation time | 部分（2 个 run 达成 301 s） |
| 失败 run 不删除 | **完成** |
| 所有核心指标自动记录 | **完成**（工具已验证） |
| counterfactual terrain influence 可统计 | **完成**（工具已验证） |
| runtime health 可统计 | **完成**（含 gzserver CPU/RSS 与长时退化） |
| 输出统一 run CSV | 工具完成，缺有效数据 |
| 输出 scene summary CSV | 工具完成，缺有效数据 |
| 输出最终 benchmark 报告 | **未输出**（数据无效，不伪造） |
| 不进行算法调参 | **遵守** |
| 不进入 learning | **遵守** |

## 8. 本轮能证明与不能证明什么

**能证明：**

- `terrain_graph` 已有明确、可复现的版本冻结，参数在四场景间一致且可逐 run 校验；
- 跨场景 benchmark 的编排、采集、统计、失败保留、安全处理基础设施已经就绪并通过实测；
- 当前工作区存在一个明确的执行层缺陷：Scout 控制器全部加载失败，机器人无法行走；
  该缺陷位于算法之外，已用绕开算法的手动驱动实验判定；
- Scene 3 在当前出生点下 Graph 不连通，Greedy 无合格候选。

**不能证明（本轮完全没有数据支撑）：**

- 任何跨场景探索性能；
- 任何 Scene 间效率、reach rate、path risk 差异；
- terrain 项在不同场景改变决策的比例；
- Greedy-Terrain-v1 是否足以作为 Learning Policy 的正式 baseline；
- 300 s 长时稳定性与统计重复性。

按协议要求同样强调：即使后续拿到完整数据，由于本轮只有 Greedy-Terrain-v1 真正闭环，
Frontier-only 与 Distance-aware 仅为离线反事实，最终**只能声称 terrain term 改变决策**，
**不能声称 terrain-aware 探索性能优于 frontier-only**。

## 9. 推荐下一步

**不应进入 learning、DRL、GAT、SAC、reward design，也不应调参。**

建议顺序：

1. **单独一轮修复 Scout 控制器加载失败**：定位 `gazebo_ros_control` /
   `controller_manager` 问题与可能的 spawn 时序竞态，修复形成独立 commit，
   并用 `diagnose_manual_drive.py` 作为验收门槛（手动 0.25 m/s × 20 s 位移应接近 5 m）；
2. 修复后对归档基线做回归，确认恢复到 120 s 行程约 13 m 的量级；
3. 明确 Scene 3 的处理方式：接受"无候选"结论，或显式决定是否调整出生点；
4. 然后复用本轮已完成的冻结参数与 runner，直接执行 12 个 300 s 正式 run；
5. 拿到有效数据后再生成 `GREEDY_TERRAIN_CROSS_SCENE_BENCHMARK.md`。

本轮到此停止。

## 10. 证据位置

| 内容 | 路径 |
|---|---|
| 两个已完成 run | `terrain_graph/artifacts/cross_scene_benchmark/scene1/run01`、`run02` |
| 编排日志 | `terrain_graph/artifacts/cross_scene_benchmark/orchestrator.log` |
| 协议记录 | `terrain_graph/artifacts/cross_scene_benchmark/benchmark_protocol.json` |
| 编排器 | `terrain_graph/scripts/run_cross_scene_benchmark.py` |
| 资源 sidecar | `terrain_graph/scripts/sample_benchmark_resources.py` |
| 聚合器 | `terrain_graph/scripts/aggregate_cross_scene_benchmark.py` |
| 统一环境 | `terrain_graph/scripts/benchmark_env.sh` |
| 执行链诊断 | `terrain_graph/scripts/diagnose_actuation.py` |
| 手动驱动判定 | `terrain_graph/scripts/diagnose_manual_drive.py` |
| RViz 截图工具 | `terrain_graph/scripts/capture_cross_scene_rviz.py`（本轮未使用） |

注：`terrain_graph/artifacts/` 已被 `.gitignore` 排除，属于本地证据，不进入仓库。
本轮未采集 RViz 截图——在机器人无法行走的情况下，截图不能提供有意义的定性证据。
