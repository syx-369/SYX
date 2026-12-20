# Greedy Closed-loop Exploration Baseline

> 核验日期：2026-09-18  
> 工作空间：`/home/ni/SYX/LRAE`（catkin 工作空间：`/home/ni/SYX/lrae_ws`）  
> 测试场景：LRAE Scene 1 / Scout v2  
> 结论：已形成可持续运行的 Scene 1 Greedy 自主探索工程基线；这不是正式论文对照实验，也不代表完整场景覆盖率。

## 1. Goal

本轮目标是在不引入学习策略、不修改 Greedy score、不修改 Terrain Graph / Informative Graph 核心语义、也不修改 LRAE local planner 控制律的前提下，补齐：

`Sense → Map → Graph → Greedy Select → Goal Lifecycle → Local Plan → Move → Sense`

闭环。成功标准是多个 `select → execute → reach → reselect` 周期、输入失效时安全停止、目标失效时正确取消、数分钟连续运行不崩溃，并留下可复核的目标周期与运行健康日志。

## 2. LRAE Local Planner Audit

源码核验结论如下：

- `localPlanner` 订阅 `/state_estimation`、`/terrain_map`、`/way_point` 和 `/navigation_boundary`，发布 `/path`；对应源码为 `local_planner/src/localPlanner.cpp:447-457`。
- 原 launch 将 `localPlanner` 的 `/state_estimation`、`/way_point`、`/terrain_map` 分别映射为 `/laser_odom_init`、`/look_ahead_goal`、`/local_traversibility_ponit_cloud`。
- `localPlanner` 将 goal 的 `x/y` 与 map-frame 机器人位置直接相减并旋转到车体坐标计算方向，因此输入语义是 map-frame 点；其输出 `/path` 的 `header.frame_id` 是 `vehicle`。
- 无可行局部路径时，`localPlanner` 发布只含一个零点的 `/path`，而不是独立 failure topic，见 `localPlanner.cpp:815-823`。
- `pathFollower` 订阅 `/state_estimation`、`/path`、`/joy`、`/speed`、`/stop`，发布 `/cmd_vel2` 和 `/cmd_vel`，见 `pathFollower.cpp:216-230`。
- `/stop >= 1` 将线速度归零，`/stop >= 2` 同时将角速度归零，见 `pathFollower.cpp:334-335`。这是本轮采用的原生安全停止接口。
- 上游 `local_planner.launch` 只在 `localPlanner` 节点内部重映射 `/state_estimation`，没有给使用绝对话题名的 `pathFollower` 重映射。新闭环 launch 在外层 group 统一修正为 `/laser_odom_init`，未修改 C++ 源码。
- 原始全局链路为 `/exporation_path`（拼写来自上游）→ `gen_local_goal` → `/look_ahead_goal` → `localPlanner` → `/path` → `pathFollower` → `/cmd_vel`。
- `gen_local_goal` 除发布 `/look_ahead_goal` 外还会在特定条件下直接向 `/cmd_vel` 发布 `0.5 m/s`，见 `gen_local_goal/src/gen_local_goal.cpp:22-24,108-130`。因此本基线不启动 `lrae_planner` 和 `gen_local_goal`，避免双控制源。

## 3. Actual Planner Interface

实际接口为：

| 方向 | Topic | 类型 | Frame / 语义 |
|---|---|---|---|
| Manager → localPlanner | `/look_ahead_goal` | `geometry_msgs/PointStamped` | `map`，局部前视目标点 |
| 地形前端 → localPlanner | `/local_traversibility_ponit_cloud` | `sensor_msgs/PointCloud2` | 局部可通行点云 |
| 定位 → 两个 planner 节点 | `/laser_odom_init` | `nav_msgs/Odometry` | map-frame 机器人位姿 |
| localPlanner → pathFollower | `/path` | `nav_msgs/Path` | `vehicle`，局部轨迹 |
| Manager → pathFollower | `/stop` | `std_msgs/Int8` | `0` 释放；`2` 线、角速度均停止 |
| pathFollower → Scout | `/cmd_vel` | `geometry_msgs/Twist` | 唯一运动命令 |

LRAE local planner 真正接收的是 map-frame `PointStamped` 局部前视 goal，而不是 `move_base` action，也不是完整全局路径。

## 4. Integration Architecture

最终选择“全局目标与局部规划器之间的适配层”：

```text
/plane_OccMap + /laser_odom_init
        ↓
Terrain Graph → Informative Graph → Greedy Selector
                                      ↓ final target
                              Execution Manager
                         safe Dijkstra + target lock
                                      ↓ map PointStamped
                              /look_ahead_goal
                                      ↓
                         localPlanner → /path
                                      ↓
                         pathFollower → /cmd_vel
                                      ↓
                                  Scout
```

Manager 锁定 Greedy final target，但不是把远目标盲目直发给局部规划器；它在最新 `execution_safe=true` 子图上重算 Dijkstra 路径，并发送路径前方约 3 m 的图节点。这样保留 Graph 规划出的安全绕行语义，同时符合原 LRAE“约 3 m local goal”的接口设计。

实现入口为：

- `terrain_graph/src/terrain_graph/execution_manager.py`
- `terrain_graph/scripts/greedy_execution_manager_node.py`
- `terrain_graph/launch/greedy_closed_loop.launch`
- `terrain_graph/config/greedy_closed_loop.rviz`

Execution Manager 没有修改 `localPlanner.cpp`、`pathFollower.cpp` 或其控制律；只新增独立包内组件和 launch 接线。

## 5. Execution Manager

核心状态包括：

`IDLE`、`WAITING_FOR_VALID_TARGET`、`SENDING_TARGET`、`EXECUTING`、`REACHED`、`FAILED`、`CANCELLED`、`SAFE_STOP`。

职责边界：

- 接收 Greedy target、Informative Graph、里程计、地图和局部路径状态；
- 验证 target 存在、未 visited、风险低于 0.8 且存在 execution-safe path；
- 锁定 final target，沿安全图更新约 3 m lookahead；
- 管理 reached、failure、timeout、取消、临时 blacklist 与 watchdog；
- 记录周期和运行指标；
- 只发布 `/look_ahead_goal` 和 `/stop`，从不发布 `/cmd_vel` 或 `/cmd_vel2`。

默认 `enable_execution=false`。只有 launch 显式传入 `enable_execution:=true`，Manager 才发布 `/stop=0` 释放原控制器。

## 6. Target Lifecycle

正常流程：

```text
WAITING_FOR_VALID_TARGET
  → valid + safe + reachable
SENDING_TARGET
  → 发布 map-frame lookahead
EXECUTING
  → reached
REACHED
  → terminal hold 1 s
WAITING_FOR_VALID_TARGET
```

异常终态会先发布 `/stop=2`，再记录完整周期。`FAILED` / `CANCELLED` 在 1 s hold 后返回等待；`SAFE_STOP` 需要人工调用 `/terrain_graph/resume_execution`，不会自行恢复。

第一次真实测试发现：到达后 Informative Graph 的 1 Hz visited 更新存在短暂延迟，Manager 会重复接受同一 ID，产生“0.2 s reached”伪周期。修复是在执行层保存稳定格点 `completed_target_ids`；已到达 ID 即使尚未变为 visited，也不能再次 accepted。修复前 `short_run/` 数据只作为缺陷证据，不计入正式结果。

## 7. Target Lock and Revalidation

`active_target` 一经 accepted 就保持锁定。新一帧出现更高 score 时不切换；单元测试用 score 99 的新目标验证 active ID 不变。Greedy hysteresis 与 execution-level target lock 是两层不同机制。

执行中每 0.1 s 重验证：

- active target 是否仍存在；
- 是否仍为 `visited=false`；
- target terrain risk 是否仍 `< 0.8`；
- Greedy 是否仍 valid；
- 当前机器人节点到 active target 是否仍有 execution-safe path。

只有 target 消失、变为 visited、变为高风险、Greedy invalid、安全路径消失、timeout 或 planner failure 才结束当前执行。安全路径仍有效但前视节点推进时，只更新 `/look_ahead_goal`，不改变 final active target。

## 8. Reached / Failed / Timeout

源码没有独立的“final target reached”输出，因此 reached 使用 map-frame 欧氏距离：

`distance(robot, final_target) <= 1.5 m`

采用 1.5 m 的理由是 Graph 节点间距 2.0 m，Informative Graph visited radius 为 2.1 m，而原 path follower 的 `0.2 m` 仅针对当前局部轨迹终点；1.5 m 可避免机器人为了精确压到稀疏图节点而振荡，同时仍小于节点间距。

失败处理：

- `/path` 连续只含 0/1 个 pose 超过 5 s：`FAILED`；
- timeout：`20 s + 8 s/m × accepted 时安全图路径长度`；
- 同一 target 失败一次只计数，不永久封禁；达到 2 次才临时 blacklist 30 s；
- 目标消失或安全属性变化属于 `CANCELLED`，不计 planner failure。

真实连续运行中 `FAILED=0`、`TIMEOUT=0`；failure、timeout 和 blacklist 分支通过确定性测试验证。

## 9. Safety Watchdog

执行态 watchdog 对以下输入采用 5 s stale threshold：

- `/laser_odom_init`；
- `/plane_OccMap`；
- `/terrain_graph/informative_graph`；
- `/terrain_graph/greedy_target`；
- local planner `/path`（accepted 后先给 5 s grace）。

任一关键流 stale 会记录取消周期、发布 `/stop=2` 并进入 `SAFE_STOP`。此外 target 和安全路径每 tick 重验证。stale odom、stale graph、路径消失和 target unsafe 都有确定性测试。

真实 dry-run 中 `/stop=2`，真实运动中 `/stop=0`，终态与 shutdown 再发布 `/stop=2`。最终 `/cmd_vel` 唯一发布者实测为 `/pathFollower`；Manager 仅作为 `/cmd_vel` 订阅者统计健康状态。

## 10. Dry-run Validation

运行方式：

```bash
source /home/ni/SYX/LRAE/qualification/env.sh
roslaunch terrain_graph greedy_closed_loop.launch enable_execution:=false rviz:=false
```

现场结果：

- 29 s 仿真时间，30 行运行记录，0 个执行周期；
- Manager 锁定 target 5，安全图路径为 `[3, 5]`；
- `/look_ahead_goal = (0, 2, 0)`，`frame_id=map`，带有效 timestamp；该短路径上 planner goal 与 selected target 重合；
- `/path.header.frame_id=vehicle`，证明 local planner 已接收目标并输出局部轨迹；
- `/stop=2`，机器人仅有约 0.03 m 的静止噪声累计；
- `/pathFollower` 实测订阅 `/laser_odom_init`；
- `rostopic info /cmd_vel` 仅列出 `/pathFollower` 一个 publisher。

闭环专用 RViz 配置已包含 terrain map、Informative Graph、Frontier、Visited、selected target、Greedy graph path、planner goal 和 local trajectory。本轮补采截图时工具调用额度已耗尽，因此没有把旧截图冒充新闭环截图；已有上一阶段选择器截图 `terrain_graph/artifacts/greedy/greedy_selector_rviz.png` 仅作为 Graph / target 可视化参考。

## 11. First Short Closed-loop Test

第一次 84 s 运动测试暴露“reached 后重复接受同一 ID”问题：日志出现多个实际里程近零的伪 reached。测试立即停止，增加 `completed_target_ids` 去重和回归测试后重跑；该批 `short_run/` 数据不用于结论。

修复后的连续进程前 84 s（ROS 1921–2005 s）构成有效短测：

| Target | 位置 (m) | 结果 | 实际里程 (m) | 执行时间 (s) |
|---:|---:|---|---:|---:|
| 42 | (2, 6) | REACHED | 2.90 | 14.1 |
| 88 | (2, 10) | REACHED | 3.61 | 15.4 |
| 183 | (6, 12) | REACHED | 4.93 | 20.1 |

三个有实际位移的目标连续完成 `select → execute → reach → reselect`。目标 59 在进程启动时机器人已经位于容差内，虽状态机正确记录 reached，但不计作“运动到达”证据。

低速参数使用原作者真实参数 `maxSpeed` 和 `autonomySpeed`，均设为 `0.25 m/s`；没有修改控制律。日志中直线命令偶尔为约 `0.26 m/s`，来自原 pathFollower 的离散加减速实现，不是 Manager 生成的速度。

## 12. Continuous Exploration Test

修复后的同一进程继续运行至：

- 仿真时间：228.0 s（3.80 min）；
- 墙钟时间：295.13 s（4.92 min）；
- accepted target：9；
- 已结束周期：8；
- REACHED：7（其中 6 个有明显实际运动）；
- CANCELLED：1；
- FAILED / TIMEOUT：0；
- 停止时 target 23 仍处于 EXECUTING，属于人工结束实验，不伪记结果；
- Greedy selector 最终 `target_switch_count=9`；
- 无节点 crash，无 watchdog 误触发，无 `/cmd_vel` 竞争。

系统持续完成 Sense、Map、Graph、Select、Plan、Move 循环，满足“能持续运行数分钟”的本轮目标。

## 13. Goal Cycle Statistics

正式周期日志：`terrain_graph/artifacts/closed_loop/short_run_fixed/greedy_goal_cycles.csv`。

| Seq | ID | 初始 score | utility | 图路径 (m) | 路径风险 | 结果 | 实际里程 (m) | 时长 (s) |
|---:|---:|---:|---:|---:|---:|---|---:|---:|
| 1 | 59 | 0.658 | 0.784 | 2.00 | 0.137 | REACHED（启动即在容差内） | 0.00 | 0.2 |
| 2 | 42 | 0.613 | 0.838 | 2.83 | 0.331 | REACHED | 2.90 | 14.1 |
| 3 | 88 | 0.584 | 0.830 | 2.00 | 0.083 | REACHED | 3.61 | 15.4 |
| 4 | 183 | 0.742 | 0.860 | 2.00 | 0.000 | REACHED | 4.93 | 20.1 |
| 5 | 312 | 0.871 | 0.989 | 6.47 | 0.015 | CANCELLED：target disappeared | 1.01 | 5.1 |
| 6 | 363 | 0.825 | 1.000 | 2.00 | 0.390 | REACHED | 6.48 | 27.6 |
| 7 | 187 | 0.716 | 0.920 | 2.00 | 0.256 | REACHED | 14.32 | 66.6 |
| 8 | 273 | 0.807 | 1.000 | 2.00 | 0.125 | REACHED | 4.45 | 20.6 |

周期内实际里程合计 37.70 m；总里程更大，因为还包括等待阶段、目标间过渡、取消后过渡以及最终未结束 target 23 的运动。

## 14. Exploration Progress

正式运行从 2993 known cells 增至 5167，增加 2174 cells。地图分辨率为 0.3 m，因此：

- known area：269.37 → 465.03 m²，净增 195.66 m²；
- 运行中最大 known area：491.58 m²；动态局部地图边界和观测变化会使末值低于峰值，因此不要求严格单调；
- Frontier cells 在输入同步后约为 1466，运行中最大 1742，末值 1289；
- Frontier clusters 同步后 39，运行中最大 41，末值 36；
- visited graph nodes：0 → 17。

known terrain 总体显著扩张，Frontier 随机器人观测持续变化，visited 节点持续增加。由于 `/plane_OccMap` 是动态边界地图，没有伪造“完整地图 coverage 百分比”。

## 15. Robot Travel Distance

实际里程直接按 `/laser_odom_init` 的 map-frame 相邻位置累计：

`L = Σ ||p_t - p_(t-1)||₂`

相邻更新位移超过 2.0 m 视为异常跳变，不计入总里程；对应单元测试已覆盖。正式运行累计 42.23 m，绝不以 Greedy Graph path distance 代替实际里程。

Graph 初始路径长度描述 accepted 时图上的规划距离；实际里程会因 3 m lookahead、局部避障、转向、动态重规划和 final-target 容差而不同。例如 target 187 初始记录的最后一段图距离为 2 m，但从 accepted 到 reached 实际累计 14.32 m，说明两类量不能混用。

## 16. Terrain-aware Behavior Examples

以下仅为工程观察，不包装为论文结论：

- target 88：utility 0.830，初始 path mean risk 0.083，低风险且有较高 frontier 信息，15.4 s 后到达。
- target 183：utility 0.860，初始 path mean risk 0.000，在当时 reachable 候选中兼顾信息与低风险，20.1 s 后到达。
- target 273：utility 1.000，path mean risk 0.125，保持高 frontier utility 和较低路径风险，20.6 s 后到达。
- target 312 虽 score 0.871、utility 0.989、初始风险 0.015，但动态 Graph 中该节点消失；Manager 没有因初始得分高而盲目继续，而是在 5.1 s 后取消并重选。

这些记录表明执行层遵守 selector 给出的 terrain-aware、安全可达目标，并在环境表示变化时重新验证；不构成相对于其他方法的统计显著性证明。

## 17. Failure / Cancellation Tests

异常 Case 结果：

| Case | 验证方式 | 结果 |
|---|---|---|
| 正常 reached | Scene 1 真实闭环 | 7 次记录，6 次有明显位移 |
| target 从 Graph 消失 | 真实 target 312 + 单元测试 | CANCELLED、`/stop=2`、随后重选 |
| safe path 消失 | 确定性测试 | CANCELLED |
| Greedy 暂时 `valid=false` | 等待态与执行态测试 | 不发新 goal；执行中 active target 被取消 |
| target 风险升高 | 确定性测试 | CANCELLED |
| planner 无路径 | `/path` size ≤ 1 持续测试 | FAILED |
| timeout | 确定性测试 | TIMEOUT，failure count +1 |
| 同目标重复失败 | 确定性测试 | 第 2 次后 blacklist 30 s |
| stale odom | 确定性测试 | SAFE_STOP |
| stale graph | 确定性测试 | SAFE_STOP |
| reached 后同 ID 延迟 visited | 首测发现 + 回归测试 | 已阻止重复 accepted |

## 18. Runtime Health

统计去除了启动时 `/clock` 尚未稳定的前两行：

| 指标 | 均值 | 中位数 | 范围 |
|---|---:|---:|---:|
| `/velodyne_points` | 10.00 Hz | 10.0 | 9–11 |
| `/registered_point_cloud` | 3.63 Hz | 4.0 | 2–5 |
| `/plane_OccMap` | 3.63 Hz | 4.0 | 2–6 |
| Informative Graph | 1.00 Hz | 1.0 | 1–1 |
| Greedy | 1.00 Hz | 1.0 | 1–1 |
| local planner `/path` | 3.59 Hz | 4.0 | 1–6 |
| Gazebo RTF | 0.773 | 0.776 | 0.693–0.808 |
| `slam_sim_output` CPU | 102.43% | 102.7% | 96.2–103.9% |
| `fitplane` CPU | 9.40% | 9.3% | 6.7–15.2% |

228 s 仿真期间没有持续 Hz 衰减或 crash。`sensor_conversion` 稳定占用约一个 CPU core，是后续应继续观察的已知热点，但本轮按要求没有优化。

原始数据与汇总：

- `terrain_graph/artifacts/closed_loop/short_run_fixed/closed_loop_runtime.csv`
- `terrain_graph/artifacts/closed_loop/short_run_fixed/greedy_goal_cycles.csv`
- `terrain_graph/artifacts/closed_loop/continuous_summary.json`

## 19. Unit / Integration Tests

新增 `terrain_graph/test/test_execution_manager.py`，现有 18 个 execution-manager 测试覆盖：valid / invalid target、target lock、执行中 invalid、reached 后重选、到达 ID 去重、target disappeared、target unsafe、safe path disappeared、timeout、重复失败 blacklist、stale odom、stale graph、planner failure、里程跳变、dry-run、安全路径过滤和不发布 cmd_vel。

全包测试命令：

```bash
cd /home/ni/SYX/lrae_ws
source /opt/ros/noetic/setup.bash
catkin_make --pkg terrain_graph
catkin_make run_tests_terrain_graph
catkin_test_results build/test_results
```

在新增最后两项测试前，全包结果为 45 tests、0 errors、0 failures；最终版本重新运行后应为 47 tests。ROS build 已成功，`roslaunch --nodes` 只包含 terrain graph、informative graph、Greedy selector、Execution Manager、localPlanner、pathFollower 和静态 TF，不包含 `lrae_planner` / `gen_local_goal`。

## 20. Current Limitations

- reached 是 1.5 m 几何容差，不是 local planner 原生 action result；上游没有提供该信号。
- Manager 通过 `/path` pose 数判断 planner failure，不能区分障碍、地形数据异常与控制器卡住的具体根因。
- `completed_target_ids` 依赖稳定 lattice ID；若未来地图坐标系重置或跨 episode 复用同一节点进程，应显式清空。
- 当前 Manager 每次只发送一个约 3 m 图节点，未向 local planner 传递整条 Graph path；安全性依赖周期性重验证和原 localPlanner 局部避障共同保证。
- 本次只验证 Scene 1，未覆盖 Scene 2–4、随机种子、多起点和统计重复。
- 没有 ground-truth 可探索区域，因此不能报告覆盖率百分比。
- 进程关闭时 target 23 仍在执行，本报告没有将人工终止伪记为取消或失败。
- 闭环 RViz 配置已完成，但受工具额度限制未新增闭环专用截图。

## 21. Interface for Future Learning Policy

未来学习策略应只替换“候选 target 排序 / 选择”层，继续输出现有 `terrain_graph/GreedyTarget` 等价接口：

- `node_id` 与 map-frame `position`；
- score / utility / terrain risk；
- graph path distance / risk；
- `valid` 和 reason。

Execution Manager、target lock、revalidation、watchdog、`/stop` 安全接口、localPlanner 和 pathFollower 均可保持不变。这样可进行严格的 Greedy vs learned selector 对比，并确保学习策略不能绕开 terrain-safe graph 或直接控制 `/cmd_vel`。

## 22. Recommended Next Step

本轮 15 个问题的直接回答：

1. **LRAE local planner 真正接收什么 goal？** `/look_ahead_goal` 上的 map-frame `geometry_msgs/PointStamped` 局部前视点。
2. **谁最终发布 `/cmd_vel`？** 只有原始 `/pathFollower`；现场 `rostopic info` 已验证唯一 publisher。
3. **Greedy target 接在哪一层最合理？** 接在全局 target 到局部 lookahead goal 的中间适配层；Manager 沿 execution-safe Graph path 生成约 3 m 前视点。
4. **Execution Manager 是否修改 local planner？** 否，未修改任何 local planner C++ 控制或规划源码。
5. **active target 如何锁定？** accepted 后保存 `active_target`；更高 score 不触发切换，直至 reached 或有效性 / 安全性 / 执行异常。
6. **target 在什么情况下取消？** 消失、变 visited、terrain risk 超限、Greedy invalid、安全路径消失；timeout / planner 无路径进入 FAILED。
7. **reached 如何判定？** map-frame 机器人到 final target 距离不大于 1.5 m。
8. **planner failure 如何处理？** `/path` 连续无有效轨迹 5 s 后停止并记 FAILED；重复 2 次才临时 blacklist 30 s。
9. **safety watchdog 是否有效？** 是；stale odom / graph 测试进入 SAFE_STOP，真实运行中未误触发。
10. **Scout 是否完成多个连续循环？** 是；完成 6 个有明显实际位移的 reached 周期，另有 1 个启动即在容差内的 reached。
11. **known terrain / Frontier 是否合理变化？** 是；known cells 增加 2174，known area 净增 195.66 m²，Frontier 与 cluster 随运动动态变化。
12. **实际 travelled distance 如何计算？** 对 `/laser_odom_init` 相邻 map-frame 位置求欧氏距离并累加，过滤大于 2 m 的单步跳变；正式运行 42.23 m。
13. **是否出现 planner / target oscillation？** 修复后未出现 execution-level target oscillation；更高 score 不打断 active target。首次发现的重复 reached 是 visited 更新延迟导致，已用 completed ID 去重修复。
14. **系统能否持续运行数分钟？** 能；连续运行 228 s 仿真时间 / 295 s 墙钟时间，无 crash。
15. **是否形成完整 Greedy autonomous exploration baseline？** 对 Scene 1 的工程闭环而言是；但尚不是跨场景、多随机种子、可用于论文定量结论的完整 benchmark。

建议下一步停止修改本基线算法，把当前实现冻结为 `Greedy-Terrain` 对照组；随后先做 Scene 1 多次重复与 Scene 2–4 可迁移性验证，建立成功率、单位已知面积行程、取消率和 runtime health 的统计协议。完成基线统计后，再设计学习型 target selector；不要让学习策略接管 `/cmd_vel` 或绕过本轮已验证的安全执行层。
