# Terrain-Graph-PPO 长时闭环实验修复报告

日期：2026-09-26

## 1. 当前结论

本轮已经修复并验证长时探索中的多项工程缺陷：

- rolling local map 不再被误当成累计覆盖地图；
- Frontier 和已知面积可以跨局部地图窗口持久累计；
- visited 不再只依赖当前图中的节点 ID，而是同时保留机器人轨迹邻域；
- 动态图重建导致目标节点短暂消失时，可以按空间位置重关联；
- 机器人长时间无目标进展时，会在 30 秒后提前失败，不再一直耗尽总超时；
- Local Planner 明确返回无路径后，可把失败的有向首跳反馈给 action mask，避免逐个尝试共享同一不可行入口的远端目标；
- ROS Noetic、Conda 用户包、Gazebo 保存世界 `/clock` 跳变和 Scout 实体名问题已经修复；
- RViz 默认关闭高负载显示，交互卡顿明显减少。

最终同 seed 在线回归在 850 秒仿真时间内完成 30 个 transition：28 次
`REACHED`、1 次 `FAILED`、1 次 horizon 截断，Action Mask 违规为 0。

但这还不是论文最终结果。最终回归使用的是在旧前端协议下训练的冻结 PPO-v2.2
checkpoint，而且只有 Scene 1、单 seed。与另一条 850 秒诊断轨迹相比，可靠性显著
提高，但覆盖效率和地形风险效率反而下降。因此目前只能确认“实验闭环修好并可继续
训练”，不能宣称 PPO 性能已经优于基线。

## 2. 根因与修复

### 2.1 局部地图被误当成全局覆盖

原 `/plane_OccMap` 是随机器人移动的局部窗口。直接统计当前消息中的 known cell 会
产生两个问题：

1. 已经探索过的区域离开窗口后被遗忘；
2. reward、coverage 和 Frontier 都可能随窗口移动而倒退或重复出现。

新增 `SparseTerrainMemory`，把每帧 `TerrainGrid` 按固定世界栅格坐标合并，发布：

```text
/terrain_graph/global_known_map
```

长时 launch 中，策略的面积 reward 与 episode summary 均改用该累计地图。本轮两次
长时实验的 `global_known_area_m2` 下降次数均为 0。

### 2.2 visited 只记节点 ID，无法表达真实轨迹

动态图重建后，单纯记录“最近节点 ID”不足以阻止机器人返回已经走过的区域。现在
额外保存按 0.5 m 采样的真实轨迹，并在 1.5 m 邻域内将当前图节点标记为 visited。
固定节点 ID 集合仍然保留，原逻辑没有删除。

### 2.3 活动目标在动态图中短暂消失

旧执行层把目标节点短暂消失直接解释为取消。现在先给图 2.5 秒恢复窗口；若稳定 ID
仍未出现，则在原目标坐标 2.1 m 范围内寻找可达替代节点。该替代只改变底层导航图
节点，不改变 PPO 动作、目标坐标或 reward 归属。

最终在线回归中空间重关联真实触发，并继续完成目标。

### 2.4 有运动但没有朝目标推进

新增 progress watchdog：

```text
progress_timeout = 30 s
progress_min_distance = 0.75 m
progress_grace_time = 10 s
```

只有机器人把历史最佳目标距离至少改善 0.75 m 才重置计时。这样可以识别原地振荡
或绕圈，而不是只看里程是否增加。

### 2.5 图可达与 Local Planner 可达不一致

长时诊断在第 28 步出现明确证据：19 个候选中有 17 个共享有向首跳
`115 -> 146`。第 28 个目标被 Local Planner 判为无路径后，旧逻辑继续把其余
16 个等价候选逐个试完，全部失败，约浪费 160 秒仿真时间。

新增可配置的失败入口边 mask：

```text
runtime/mask_failed_entry_edges = true
```

只在原因严格等于 `local planner has no path` 时记录当前动作路径的第一条有向边。
后续共享该首跳的候选不会再产生概率，其他方向仍保留。该功能默认关闭，保证历史
实验可复现；只在新的长时修复 launch 中默认开启。PPO-v2.2、PPO-v1 和 Legal
Random 都可以使用同一 mask，后续匹配评估不需要给予 learned policy 特权。

最终在线回归没有再次出现 `local planner has no path`，所以该 mask 的在线触发次数
为 0。其有效性目前由旧真实轨迹精确回放和单元测试支持，不能伪称已经完成闭环因果
A/B。

### 2.6 ROS/Gazebo 启动不稳定

已修复：

- 强制 `PYTHONNOUSERSITE=1`，避免 ROS Python 混入 Conda/用户 site-packages；
- 保存世界启动时先等待 `/clock` 连续可用，再调用 `spawn_model`；
- Scout Gazebo 实体名从非法的 `scout/` 改为 `scout`；
- 参数快照在 `policy_start.json` 生成后再保存，避免抓到尚未启动的空 namespace。

一次沙箱内复现因 `netifaces PermissionError` 在算法启动前失败，目录保留并标记
`INVALID`，没有计入任何实验结论。

## 3. 代码范围

主要修改包括：

- `terrain_graph/src/terrain_graph/frontier.py`
- `terrain_graph/src/terrain_graph/execution_manager.py`
- `terrain_graph/src/terrain_graph/drl_observation.py`
- `terrain_graph/src/terrain_graph/drl_environment.py`
- `terrain_graph/scripts/informative_graph_node.py`
- `terrain_graph/scripts/greedy_execution_manager_node.py`
- `terrain_graph/scripts/drl_policy_node.py`
- `terrain_graph/scripts/run_drl_episode.py`
- `terrain_graph/scripts/run_greedy_benchmark.py`
- `terrain_graph/launch/informative_graph.launch`
- `terrain_graph/launch/drl_closed_loop.launch`
- `terrain_graph/launch/ppo_closed_loop_v22.launch`
- `terrain_graph/launch/ppo_closed_loop_v22_long_horizon.launch`
- `terrain_graph/config/ppo_long_exploration.rviz`
- `scout_simulator/scout_gazebo_sim/launch/spawn_scout_v2.launch`
- `scout_simulator/scout_gazebo_sim/scripts/wait_for_clock_then_exec.sh`

原 PPO-v1/v2/v2.1/v2.2 模型结构、checkpoint 和历史 artifact 均未覆盖。

## 4. 实验结果

### 4.1 修复前可视化长跑

目录：

`terrain_graph/artifacts/ppo_v22_visual_demo/scene1_long_20260926_163510`

| 指标 | 结果 |
|---|---:|
| 仿真时间 | 1200.056 s |
| transition | 25 |
| REACHED / FAILED / TRUNCATED | 20 / 4 / 1 |
| 全局面积增益 | 当时未启用可靠全局记忆；保存值为 697.320 m² |
| 路径长度 | 216.281 m |
| area/path | 3.224 |
| terrain cost/path | 0.21808 |
| Action Mask 违规 | 0 |

### 4.2 第一轮长时诊断

目录：

`terrain_graph/artifacts/ppo_v22_long_horizon_eval/scene1_seed4777_20260926_2040`

该进程已经加载全局记忆、轨迹 visited 和 progress watchdog，但启动时尚未加载本轮
后续完成的活动目标重关联及失败入口边 mask，因此属于中间诊断，不是最终版本。

| 指标 | 结果 |
|---|---:|
| 仿真时间 | 1200.214 s |
| transition | 51 |
| REACHED / CANCELLED / FAILED / TRUNCATED | 27 / 1 / 22 / 1 |
| 全局面积增益 | 1028.790 m² |
| 路径长度 | 192.751 m |
| terrain cost/path | 0.19848 |
| episode reward | 9.788 |
| Action Mask 违规 | 0 |
| checkpoint 参数变化 | 0 |

该回合前 25 步为 23 次到达、1 次取消、1 次失败；随后在同一局部不可行方向连续
失败，暴露了共享首跳问题。

### 4.3 最终在线回归

目录：

`terrain_graph/artifacts/ppo_v22_long_horizon_repair/scene1_seed4777_entry_mask_20260926_2110_retry1`

配置：Scene 1、seed 4777、同一冻结 PPO-v2.2 checkpoint、确定性动作、全局地图、
轨迹 visited、目标重关联、progress watchdog 和失败入口边 mask。

| 指标 | 结果 |
|---|---:|
| 仿真时间 | 850.009 s |
| transition | 30 |
| REACHED / FAILED / TRUNCATED | 28 / 1 / 1 |
| 全局面积增益 | 919.080 m² |
| 路径长度 | 165.363 m |
| area/path | 5.558 |
| terrain cost | 36.288 risk·m |
| terrain cost/path | 0.21944 |
| episode reward | 42.682 |
| Action Mask 违规 | 0 |
| 失败入口边 mask 触发 | 0 |
| checkpoint 参数变化 | 0 |

唯一失败为 `execution stalled: no goal progress`，没有发生
`local planner has no path`。第 30 步因达到 850 秒 horizon 截断，不是执行失败。

### 4.4 同 850 秒对照

第一轮诊断截取相同的 850 秒，共完成 44 个 transition：24 次到达、1 次取消、
19 次失败。

| 指标 | 中间诊断 | 最终在线回归 | 变化 |
|---|---:|---:|---:|
| REACHED | 24 | 28 | +4 |
| FAILED | 19 | 1 | -18 |
| 面积增益（m²） | 991.170 | 919.080 | -7.27% |
| 路径长度（m） | 137.894 | 165.363 | +19.92% |
| area/path | 7.188 | 5.558 | -22.68% |
| terrain cost/path | 0.17766 | 0.21944 | +23.52% |
| reward | 28.604 | 42.682 | +49.22% |

这是两条闭环轨迹，不是只改变一个变量的严格 A/B。可以确认最终代码的执行可靠性
更好，但不能据此声称探索效率或地形风险更优。面积、路径和风险结果明确说明仍需
重新训练和正式匹配评估。

与最初 1200 秒可视化长跑相比，最终回归即使只运行 850 秒，面积增益仍高 31.80%、
路径短 23.54%、`area/path` 高 72.39%，失败从 4 次降至 1 次；但两者同样不是
严格单变量 A/B。

## 5. 测试与审计

- Frontier、全局记忆、DRL environment 与 Execution Manager：50 项通过；
- PTV3 图模型：3 项 `unittest` 通过；
- PTV3 PPO-v2.2：3 项 `unittest` 通过；
- 修改过的 Python 文件通过 `py_compile`；
- 相关 launch XML 均可解析；
- 最终回归参数快照明确记录全局地图、progress watchdog 和失败入口边 mask 已启用；
- 两次全局地图长跑的累计面积下降次数均为 0；
- 最终回归结束后无残留 ROS/Gazebo 进程；
- 冻结 checkpoint 的模型参数 SHA-256 在评估前后相同。

## 6. 不应宣称的内容

当前不能写成：

- “完成全场景探索”：项目尚无可靠 ground-truth 可探索区域 mask；
- “PPO-v2.2 已优于 v1/Random”：最终修复协议还没有三方法匹配评估；
- “失败入口边 mask 已被在线闭环证明”：本次在线回归没有触发它；
- “terrain-aware 安全性已提升”：最终回归的 `terrain cost/path` 并不理想；
- “训练已经适配新前端”：当前使用的是旧协议 checkpoint。

summary 中的 `success=true` 仅表示超过配置的 150 m² 面积增益代理阈值，不代表完整
覆盖。新代码已额外写入 `success_is_known_area_proxy` 和
`full_scene_coverage_ratio=null`，避免以后误读。

## 7. 下一步正式实验

最短且科学上可接受的路线是：

1. 冻结当前修复协议，不再继续改场景或网络结构；
2. 用全局覆盖 reward、轨迹 visited、目标重关联、progress watchdog 和相同失败入口
   mask 重新训练 PPO-v2.2；
3. 先做约 300～500 条 transition 的短训练，检查数值稳定、失败率、
   `area/path` 和 `terrain cost/path`；
4. 冻结新 checkpoint；
5. 在同一修复协议下对 PPO-v2.2、PPO-v1、Legal Random 做 Scene 1 匹配评估；
6. 只有同时满足执行稳定、面积效率不退化且风险指标出现改善，才扩展到 Scene 2、4
   和多 seed；
7. 如果重新训练后风险仍不优于 Random，停止增加训练步数，重新检查路径风险权重与
   Local Planner 可行性特征，而不是继续宣称 terrain-aware 成功。

因此，本轮的准确状态是：**实验基础设施和长时闭环已修到可以重新训练；论文效果
尚未完成。**
