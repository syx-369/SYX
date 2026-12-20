# Terrain-Graph-PPO-v2.2 冷启动修复与复测报告

日期：2026-09-25

## 1. 结论

本轮已经确认并修复 Execution Manager 的主要冷启动执行问题。修正冷启动就绪协议后，
全新 20 次测试达到 19/20，通过预设的 `至少 18/20（>=90%）`资格门槛。

三阶段结果如下：

| 阶段 | 通过数 | 通过率 | 主要失败模式 |
|---|---:|---:|---|
| 原始冷启动资格测试 | 7/20 | 35% | 目标/路径随图更新立即取消，以及无候选 |
| 执行层修复后 | 16/20 | 80% | 仅剩 4 次 `NO_CANDIDATE_TIMEOUT` |
| 冷启动安全阈值与 float32 边界修复后 | 17/20 | 85% | 仍有 3 次前端未产生合法首候选 |
| 修正固定静止等待协议后（全新种子） | 19/20 | 95% | 1 次真实无安全首候选 |

因此当前结论是：

> 执行层目标生命周期问题已经闭环到可进入评估的程度。唯一剩余失败发生在 PPO
> 决策前，不是 PPO 动作质量问题。当前冷启动资格测试判定为通过，可以启动冻结匹配评估。

## 2. 已完成的代码修复

### 2.1 图重验证防抖

Execution Manager 对 `target disappeared` 和
`execution-safe path disappeared` 增加 2.5 s 图恢复宽限。宽限期间保留当前目标并让
Local Planner 继续执行，不因单帧图抖动立即停车。

实现位置：

- `terrain_graph/src/terrain_graph/execution_manager.py`
- `ExecutionConfig.graph_revalidation_grace_time = 2.5`
- `_defer_graph_issue()`

持续超过宽限时间的异常仍然会取消目标，不会无限忽略真实不可达。

### 2.2 活动目标空间重关联

策略选出的语义目标 ID 保持不变；如果对应图节点短暂缺失或断连，执行层可在 2.1 m
范围内寻找未访问、地形风险合格且可达的图节点作为临时执行桥接点。该桥接不会修改
PPO 动作 ID 和 transition 的回报归属。

新增审计字段包括：

- `active_graph_target_id`；
- `active_target_present`；
- `active_target_nearest_node_id`；
- `active_target_nearest_distance_m`；
- `graph_validation_issue` 与持续时间；
- `target_reassociation_count`；
- `last_reassociation_distance_m`。

### 2.3 修正 visited 与目标锁语义

`visited` 是探索记账，不是导航完成条件。原配置中 `visited_radius=2.1 m` 大于
`goal_tolerance=1.5 m`，若看到 visited 就取消，会在机器人真正到达前终止目标。

现在：

- 活动目标变为 visited 后继续导航，直到满足 goal tolerance；
- Selector 后续发布的 invalid 只表示“当前没有新候选”，不再取消已经锁定的活动目标；
- 地形风险越界、持续路径消失、watchdog 和执行超时仍保留原安全语义。

### 2.4 冷启动阶段的局部未知比例阈值

正常执行边的未知比例阈值仍为 `0.30`。仅在以下条件同时满足时临时使用 `0.40`：

- 图节点数不超过 2；
- 尚未发生首次图扩张；
- 边未被判定 blocked。

图一旦扩张到 2 个以上节点，立刻永久恢复 `0.30`。该修改不会全局放宽后续探索的
安全边标准。

同时修复了 ROS float32 边界误差：`0.4` 经消息序列化后可能成为
`0.400000006`，原来的 `1e-9` 容差会把边界合法值误判为不安全；现改为 `1e-6`，并
添加了边界单元测试。

## 3. 测试与真实 Gazebo 证据

### 3.1 自动测试

- `catkin_make --pkg terrain_graph`：通过；
- `catkin_make run_tests_terrain_graph`：86 tests，0 errors，0 failures；
- 20 项 PyTorch 测试因系统 Python 环境不含 PyTorch 按既有规则跳过，非本轮新增失败；
- Execution Manager 专项测试：24/24 通过。

新增覆盖包括：

- 单帧目标消失后恢复；
- 持续目标消失超过宽限后取消；
- 安全路径短暂消失后恢复；
- 空间重关联；
- visited 不提前取消；
- 新 invalid Selector 输出不破坏活动目标；
- float32 的 `0.4` 阈值边界。

### 3.2 真实冒烟测试

目录：

`terrain_graph/artifacts/ppo_v22_coldstart_repair_v2/smoke02`

该回合真实出现了安全路径短暂消失和目标 ID 空间重关联，随后恢复并完成目标：

- outcome：`REACHED`；
- 执行时间：约 4.9 s；
- 移动距离：1.01 m；
- 已知面积增益：125.19 m²；
- 图节点：2 -> 23；
- Action Mask 违规：0；
- 重关联次数：1。

这说明修复实际覆盖了原来的失败链路，而不是只在离线测试中成立。

## 4. 中间 20 次资格测试：固定等待 10 s

目录：

`terrain_graph/artifacts/ppo_v22_coldstart_qualification/scene1_20x_seed8301_bootstrap_final`

结果：

- 通过：17/20；
- 通过率：85%；
- 首目标 `REACHED`：17/17；
- 执行中 CANCELLED：0；
- 瞬时 `local planner has no path`：0；
- Action Mask 违规：0；
- 通过回合平均移动距离：1.014 m；
- 通过回合平均已知面积增益：114.48 m²；
- 通过回合平均最大图节点数：22；
- 17 个通过回合中 7 个触发过一次空间重关联；
- 首目标平均执行时间：4.52 s。

### 4.1 三个失败回合

| run | seed | 最终图状态 | 直接原因 |
|---|---:|---|---|
| 10 | 8310 | 2 节点、1 边 | 唯一边 unknown ratio 最终为 0.75，高于冷启动上限 0.40 |
| 12 | 8312 | 从 2 节点退化为 1 节点 | 首个可选节点在策略开始前从图中消失 |
| 20 | 8320 | 2 节点、1 边 | 唯一边 unknown ratio 为 0.45，高于冷启动上限 0.40 |

三次失败均为：

- 0 transition；
- `NO_CANDIDATE_TIMEOUT`；
- 图未扩张；
- 无有效运动；
- PPO 没有获得可采样动作。

因此不能把这些失败归因于 PPO 的动作质量。

## 5. 就绪协议诊断与修正

固定 10 s 静止等待并没有让地图继续扩张，反而可能错过唯一安全边：

- run10 的唯一边在前 8 s 持续安全，约第 9 s 后才退化；
- run12 的唯一边早期安全，并在第 10 s 短暂恢复，但策略在下一帧才开始；
- run20 在约第 6 s 出现过安全候选；
- 三个回合使用 2 s 就绪等待定向复测后均成功 `REACHED`。

据此将资格协议改为：系统输入就绪后等待 2 s，使地图和图至少完成两轮稳定更新；随后
仍在 5 s 窗口内等待第一个合法候选。该修改没有绕过 Action Mask，也没有提高 0.40
冷启动阈值。

## 6. 最终 20 次资格测试：修正就绪协议

目录：

`terrain_graph/artifacts/ppo_v22_coldstart_qualification/scene1_20x_seed8401_settle2_final`

结果：

- 通过：19/20；
- 通过率：95%，达到 >=90% 门槛；
- 首目标 `REACHED`：19/19；
- 执行中 CANCELLED：0；
- 瞬时 `local planner has no path`：0；
- Action Mask 违规：0；
- spawn warning：0；
- 通过回合平均移动距离：1.052 m；
- 通过回合平均已知面积增益：119.60 m²；
- 通过回合平均最大图节点数：21.84；
- 空间重关联次数分布：11 回合为 0 次、6 回合为 1 次、2 回合为 2 次；
- 首目标平均执行时间：4.77 s。

唯一失败为 run07 / seed8407：图保持 2 节点、1 边，unknown ratio 从 0.45 上升到
0.50，始终高于冷启动上限 0.40。该回合保持 K=0 并安全停止，应保留为真实安全失败，
不应通过继续放宽未知边阈值掩盖。

## 7. 当前判断

本轮把通过率从 35% 提升到 95%，并把失败类型从“执行层随机取消 + 无候选”收敛为
一次可解释的安全无候选。通过回合中没有执行失败或非法动作，资格门禁通过。

不建议继续事后把 unknown ratio 阈值从 0.40 直接调到 0.70。这样可能提高本场景通过率，
但会把大量未观测边直接标为安全，不利于论文中的 terrain-aware 安全性解释。

## 8. 下一步建议

可以进入冻结匹配评估：

1. 比较 `PPO-v2.2 Full`、`PPO-v1`、`Legal Random`；
2. 初步每种 5 回合，采用相同 Scene 1、出生点、2 s 就绪等待、Action Mask、A*、
   Execution Manager 与 Local Planner 参数；
3. 冻结 checkpoint，评估期间不得更新模型；
4. 比较 reward、面积增益、路径长度、area/path、terrain cost/path、成功率、
   K 分布、目标取消与规划失败；
5. 5 回合结果只作为资格比较，不能宣称统计显著性。

冷启动仍应作为独立系统可靠性指标报告；唯一 K=0 失败不能删除或重跑替换。
