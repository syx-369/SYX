# Terrain-Graph-DRL-v0 实现与单场景过拟合报告

## 0. 当前结论

Terrain-Graph-DRL-v0 的代码闭环已经实现：Terrain-aware Informative Graph 可以转换为稳定索引的网络观测，图策略只能从合法候选节点中选取下一节点，选中节点复用现有 `GreedyTarget -> Execution Manager -> Local Planner` 接口驱动车辆，执行结束后使用实测地图面积、行驶距离、路径风险和执行结果计算奖励，并可跨独立 Gazebo 进程保存、加载 checkpoint。

最终状态（2026-09-21）：v3 已完成，严格 A–I 验收为 **FAIL**，唯一未通过项为 D。训练后 6 回合平均 reward 为 13.495，低于前 6 回合的 20.659。3 次确定性评估均成功，但不能据此宣布单场景可学习性通过。完整证据、限制和失败诊断见本文末尾 `Final v3 Evaluation`。

以下保留 2026-09-21 17:08 CST 的历史状态，非当前结论：

- 环境、reward、动态图等待和 action mask 单元测试 9 项通过；
- PTV3 环境中的图网络、训练、checkpoint 和 masked action 测试 2 项通过；
- catkin 中 Terrain Graph 原有测试与新增测试共 58 项，0 error、0 failure；其中系统 Python 因没有 PyTorch 跳过 2 项，这 2 项已在 PTV3 单独通过；
- 已完成一组 18 回合 v2 真实闭环实验，确定性评估优于随机基线，但审计发现 v2 执行期没有持续刷新锁定目标，个别长动作被 5 秒 watchdog 误判为 stale；该问题及取消奖励语义已经修复；
- 修复后 v3 实验尚待重新运行。v2 只作为发现问题和验证训练趋势的调试证据，不作为最终论文结果。

因此，验收项 `[1]` 至 `[4]` 已完成；验收项 `[5]` 已在 v2 出现正向证据，但必须以最终代码重新运行 v3 后才能正式签字。

## 1. 修改前的系统结构

原系统数据流为：

```text
Gazebo / LRAE 场景
  -> /velodyne_points、/laser_odom_init
  -> Traversibility_mapping、/plane_OccMap
  -> terrain_graph_node.py
  -> /terrain_graph/raw_graph
  -> informative_graph_node.py
  -> /terrain_graph/informative_graph
  -> greedy_selector_node.py
  -> /terrain_graph/greedy_target
  -> greedy_execution_manager_node.py
  -> /look_ahead_goal、/stop
  -> localPlanner / pathFollower
  -> Scout
```

已有 Terrain Graph 使用 2 m 的固定 map-frame lattice，并通过带符号格点的 Cantor pairing 生成稳定 `int32 node_id`。节点包含位置、地形风险、邻域风险、未知比例、frontier utility 和 visited；边包含距离、路径风险、未知比例、blocked 与 `execution_safe`。

已有 Greedy 只选择以下节点：未 visited、frontier utility 大于阈值、节点风险低于阈值、从当前节点经 `execution_safe` 子图可达。路径由 Dijkstra 计算。执行管理器负责目标锁定、动态重验证、超时、黑名单和 watchdog；底层规划与车辆控制未在本任务中改写。

## 2. 实际修改文件

| 文件 | 修改内容与原因 |
|---|---|
| `terrain_graph/src/terrain_graph/drl_observation.py` | ROS 无关的 Observation Adapter；稳定排序 node ID、构造特征、safe adjacency、Dijkstra 候选和 action mask。 |
| `terrain_graph/src/terrain_graph/drl_environment.py` | 标准 RL 环境核心；提供 `reset/get_observation/get_action_mask/begin_step/complete_step/step/compute_reward/is_done`。异步 begin/complete 对应真实 ROS 动作生命周期。 |
| `terrain_graph/src/terrain_graph/drl_model.py` | 最小 ARiADNE 风格图注意力 actor-critic：node embedding、graph attention encoder、current/global decoder、masked pointer、value head。 |
| `terrain_graph/src/terrain_graph/drl_training.py` | 单步 A2C、固定 seed、每条真实 transition 多次重算前向更新、原子 checkpoint 保存与恢复。 |
| `terrain_graph/scripts/drl_policy_node.py` | ROS 策略适配器；接收动态图和执行状态，选择合法 node，持续刷新同一锁定目标，等待终态，计算奖励并训练/评估。 |
| `terrain_graph/config/terrain_graph_drl_v0.yaml` | Observation、网络、训练、reward、episode 和 runtime 的唯一参数源。 |
| `terrain_graph/launch/drl_closed_loop.launch` | 启动图前端、原执行管理器、原 Local Planner 和 PTV3 策略节点；不启动 Greedy selector，避免争用 target topic。 |
| `terrain_graph/scripts/run_drl_episode.py` | 启动一个独立、headless 的 Scene episode；等待仿真和控制器就绪，保存日志、参数、CSV/JSON，并彻底停止进程。 |
| `terrain_graph/scripts/run_drl_overfit.py` | 串行编排 random/train/eval，跨 episode 延续 checkpoint，聚合指标，检查过拟合门槛和 action mask 违规。 |
| `terrain_graph/test/test_drl_environment.py` | 覆盖特征、mask、terrain 消融、reward、终止、失败语义、瞬时空候选和当前节点暂失。 |
| `terrain_graph/test/test_drl_model.py` | 覆盖图网络前向、A2C 更新、checkpoint 和非法动作屏蔽；在 PTV3 执行。 |
| `terrain_graph/CMakeLists.txt` | 安装新增节点/运行器并注册新增测试。 |

原 Greedy selector、Execution Manager、Local Planner、消息定义和场景文件均未修改，因此 Greedy-Terrain baseline 仍可独立运行。

## 3. RL Observation

Terrain-Graph-DRL 的节点特征为：

```text
[relative_x, relative_y, normalized_frontier_utility, visited, terrain_risk]
```

各维含义如下：

| 维度 | 来源 | 归一化 |
|---|---|---|
| `relative_x` | 节点 x 减机器人 x | 除以 20 m，并裁剪到 `[-1, 1]` |
| `relative_y` | 节点 y 减机器人 y | 除以 20 m，并裁剪到 `[-1, 1]` |
| `normalized_frontier_utility` | `TerrainNode.normalized_frontier_utility` | 裁剪到 `[0, 1]` |
| `visited` | `TerrainNode.visited` | bool 转为 `0/1` |
| `terrain_risk` | `TerrainNode.terrain_risk` | 已是归一化风险，再裁剪到 `[0, 1]` |

当前图没有与 `terrain_risk` 相互独立的 traversability 标量，所以没有为了凑维度重复加入同一信息。

Graph-DRL 消融使用前四维，隐藏 `terrain_risk`。为保持安全，terrain risk 仍参与动作合法性过滤；该消融回答的是“策略是否看见 terrain 特征”，不是“是否移除安全约束”。

图结构还包括：

- 按稳定 `node_id` 升序排列的节点数组；
- 只包含 `execution_safe` 边并含 self-loop 的 adjacency；
- 距机器人最近且不超过 3 m 的 current node；
- 当前 observation 内的 `candidate_indices`；
- 跨帧动作使用稳定 node ID，不保存易错位的数组下标。

## 4. Action 与 waypoint

动作严格定义为：

```text
action = next_graph_node
```

候选节点必须同时满足：

1. 不是 current node；
2. 本 episode 尚未尝试；
3. 未 visited；
4. normalized frontier utility 大于 0.1；
5. terrain risk 小于 0.8；
6. 经 `execution_safe` 子图从 current node 可达。

网络只为 `candidate_indices` 生成 pointer logits，非法节点没有 logit，无法被采样。策略节点选中 stable node ID 后重新用 `candidate_for_node()` 验证，再转换为已有 `GreedyTarget`。执行期间以 5 Hz 重发完全相同的锁定目标，只更新时间戳，不重新选点，避免 Execution Manager 的 stale watchdog 将长动作误判为失败。

每次选择都会增加 `action_mask_checks`；若选中 ID 不属于候选集合则增加 `action_mask_violations` 并立即使 episode 以策略错误终止。正式聚合器从各 episode 的真实计数求和，不再写死为 0。

## 5. Reward

最终 reward 为：

```text
R = 1.0 * max(delta_known_area, 0) / 10
    - 0.05 * actual_travel_distance
    - 0.20 * path_mean_risk * actual_travel_distance
    - 2.0 * execution_failure
    + 5.0 * success
```

数据来源：

- `delta_known_area`：动作前后 `/plane_OccMap` 中非 unknown cell 数乘地图分辨率平方；
- `actual_travel_distance`：原 Execution Manager 由连续 odometry 积分得到；
- `path_mean_risk`：动作选择时 execution-safe Dijkstra 路径的边风险长度加权均值；
- `execution_failure`：`FAILED`、`TIMEOUT`、`SAFE_STOP`，以及非正常原因的 `CANCELLED`；
- 正常动态图取消：`target became visited`、`target disappeared`、`greedy target became invalid` 不计执行失败，因为它们常表示探索后图结构更新；
- `success`：episode 累计新增已知面积达到代理阈值。

所有权重都位于 `terrain_graph_drl_v0.yaml`。CSV 同时保存总奖励和每个分项，便于检查 reward 是否与实际行为一致。

## 6. Episode 定义

真实 ROS 执行是异步的：

```text
reset
  -> build observation / mask
  -> begin_step(node_id)
  -> publish and refresh locked GreedyTarget
  -> Execution Manager + Local Planner + Scout
  -> wait REACHED / FAILED / CANCELLED / SAFE_STOP
  -> refresh graph/map/odometry
  -> complete_step(outcome, reason)
  -> reward + next observation
```

Scene 1 过拟合配置：

- 起点：`(-14.0, -14.0, 0.3)`；
- 固定 seed：4777；
- 最大 4 个 action；
- 最大 120 s 仿真时间；
- 成功：累计新增已知面积至少 150 m²；
- 动作结束后一帧暂时没有候选或 current node，不立即结束；等待最多 5 s 仿真时间的新 Informative Graph；
- 5 s 后仍无候选、达到 step/time 上限或达到成功阈值时结束。

150 m² 是 v0 的单场景过拟合代理目标，不是完整 ground-truth coverage。当前系统没有稳定的全场景可探索真值 mask，因此报告中不得把 `exploration_ratio = gain / 150` 描述为全场覆盖率。

## 7. Network 与训练

仓库原先没有 large-scale-DRL/ARiADNE 源码。实现前检查了官方 ARiADNE 代码的模型、worker、环境和 node manager；本项目只按其思想实现以下最小范围：

- linear node embedding；
- 3 层 multi-head graph attention encoder；
- current node 与 global mean graph context 组成 state decoder；
- masked pointer 输出候选节点分布；
- critic value head。

没有复制 ARiADNE 的地图、NodeManager、Ray、SAC 或整套训练框架。参考仓库：[marmotlab/ARiADNE](https://github.com/marmotlab/ARiADNE)。

默认网络参数：embedding 64、4 heads、3 layers、FFN 128。训练采用单步 A2C：学习率 `3e-4`、`gamma=0.99`、value coefficient 0.5、entropy coefficient 0.01、gradient norm 1.0。由于每个真实仿真 transition 成本高，每条 transition 重算前向并更新 8 次；没有复制或伪造 reward。网络初始化、Python、NumPy 和 Torch 均使用固定 seed。

## 8. ROS / Gazebo 接口

策略订阅：

- `/terrain_graph/informative_graph`：节点、边、utility、visited、terrain risk；
- `/laser_odom_init`：机器人 map-frame 位姿；
- `/plane_OccMap`：已知面积；
- `/terrain_graph/execution_state`：动作生命周期、原因和累计距离。

策略发布：

- `/terrain_graph/greedy_target`：复用已有目标消息；DRL launch 不启动 Greedy selector；
- `/terrain_graph/drl_policy_state`：episode summary JSON。

复用的下游接口：

- Execution Manager 发布 `/look_ahead_goal` 和 `/stop`；
- Local Planner/Path Follower 保持原实现；
- `/terrain_graph/resume_execution` 服务仍由原 Execution Manager 提供，DRL v0 不自动绕过 SAFE_STOP。

`drl_closed_loop.launch` 支持 `random`、`graph_drl`、`terrain_graph_drl`，以及 training/deterministic、seed、checkpoint、输出目录和 episode 上限等参数。PyTorch 节点通过 PTV3 的 Python 显式启动，其余 ROS 节点继续使用系统 Python 3.8。

## 9. 最小训练实验与复现命令

统一环境：

```bash
cd /home/ni/SYX/LRAE
source terrain_graph/scripts/benchmark_env.sh
```

单回合调试：

```bash
python3 terrain_graph/scripts/run_drl_episode.py \
  --scene 1 \
  --run-dir terrain_graph/artifacts/drl_v0_smoke/example \
  --policy-mode random \
  --seed 4777 \
  --max-steps 4 \
  --max-sim-time 120 \
  --success-known-area-gain 150
```

最终 v3 过拟合实验命令：

```bash
python3 terrain_graph/scripts/run_drl_overfit.py \
  --output-root terrain_graph/artifacts/drl_v0_overfit/scene1_seed4777_v3 \
  --random-episodes 3 \
  --train-episodes 12 \
  --eval-episodes 3 \
  --scene 1 \
  --seed 4777 \
  --max-steps 4 \
  --max-sim-time 120 \
  --success-known-area-gain 150 \
  --settle-seconds 2
```

每个 episode 使用全新的 ROS master/Gazebo 进程，串行运行，保存 controller ready 状态、launch 命令、rosparams、console/ROS logs、transitions、goal cycles、runtime 和 summary。训练 checkpoint 位于：

```text
terrain_graph/artifacts/drl_v0_overfit/scene1_seed4777_v3/checkpoints/terrain_graph_drl_v0.pt
```

## 10. Evaluation

### 10.1 v2 调试实验

v2 完成 3 random + 12 train + 3 deterministic eval，全部 18 个目录均为基础设施 `VALID`，评估阶段 checkpoint 更新数保持 224，说明 evaluation 没有继续训练。

| 阶段 | 回合 | 成功率 | 平均 reward | 平均探索代理比例 | 平均新增已知面积 | 平均路径长度 | 平均 terrain cost | 平均旧 failure count |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Random | 3 | 33.3% | 10.156 | 0.910 | 142.29 m² | 1.509 m | 0.405 | 2.00 |
| Train | 12 | 58.3% | 12.331 | 0.946 | 159.01 m² | 1.722 m | 0.470 | 2.17 |
| Eval | 3 | 100% | 15.030 | 1.000 | 165.36 m² | 2.006 m | 0.508 | 2.00 |

v2 的确定性评估相对 random：平均 reward `+4.874`，探索代理比例 `+0.0899`；训练后半段平均 reward 相对前半段 `+1.886`。这些结果说明网络、checkpoint 和训练闭环出现了可验证学习趋势。

但 v2 不能作为最终结果，原因有两项：

1. eval01/eval03 的长动作因目标消息没有持续刷新，被 Execution Manager 的 5 s stale watchdog 误判为 SAFE_STOP；
2. v2 将所有 `CANCELLED` 都计为 failure，错误惩罚了 `target became visited/disappeared` 这类正常动态图更新。

上述是 v2 调试阶段的结论。最终 v3 冻结前另发现取消原因字段读取错误并修正，详见末尾；v3 数字来自全新 18 回合，不复用 v2 数据或 checkpoint。

### 10.2 最终过拟合门槛

v3 同时满足以下条件才判定通过：

- 3 次 deterministic eval 均能生成有效 summary；
- eval 平均 reward 高于 random；
- eval 平均探索代理比例不低于 random；
- 训练后半段 reward 相对前半段呈正改善；
- `action_mask_violations == 0`；
- evaluation checkpoint 更新计数不变；
- goal cycle 不再出现由未刷新 DRL 目标导致的 `greedy target stale`。

## 11. 已知问题

1. 成功与 exploration ratio 使用“新增已知面积 / 150 m²”代理，不是全场 ground-truth coverage。
2. Informative Graph 是由局部已知地图动态重建的，冷启动第一步通常只有一个候选；策略真正的选择能力主要出现在第二步以后。
3. `visited_radius=2.1 m` 大于 Execution Manager 的 `goal_tolerance=1.5 m`，因此目标可能先变为 visited，再达到 REACHED；最终 reward 已将这种正常取消与真实执行失败分开，但底层状态命名仍是 `CANCELLED`。
4. 在线 A2C 和 12 个训练回合只用于验证可学习性，样本量不足以支持跨 seed、跨场景或论文级显著性结论。
5. v0 的 terrain 输入只有节点 risk；edge/path risk 只用于候选信息与 reward，没有进入复杂 edge encoder。
6. Scene 3 的冷启动连通问题不在本阶段修复范围内。

## 12. 下一步（v3 完成后更新）

进入正式论文实验前只做以下事项：

1. 全新 v3 18 回合及审计已完成，本轮停止，不追加 episode；
2. v3 未通过；本轮仅记录失败诊断。下一轮建议先定位冷启动候选可用性和训练 value/advantage 的波动来源，是否修改或补实验须另行确定；
3. 暂不进入 Graph-DRL（隐藏 terrain feature）与 Terrain-Graph-DRL 消融，不能把本轮结果包装为学习验收通过；
4. 明确构建 ground-truth explorable-area mask 后，才把当前探索代理比例替换为论文级 coverage 指标。

## Final v3 Evaluation

### 版本、测试与实际运行范围

本节是最终 v3 验收；上文 v2 仅为历史调试证据。正式结果目录为 [scene1_seed4777_v3](../terrain_graph/artifacts/drl_v0_overfit/scene1_seed4777_v3/)。**最终判定以 [overall_summary.json](../terrain_graph/artifacts/drl_v0_overfit/scene1_seed4777_v3/overall_summary.json) 的完整 A–I 为准**。原运行器的 `overfit_summary.json` 只执行较弱的初步比较，其通过标记不代表本次严格验收通过；保留原文件作为原始运行记录，不改写它掩盖差异。

冻结基线 commit 为 `57c501d653cc451148295369a0fed08aac6a6b92`，分支 `feature/terrain-graph-drl-v0`。工作树含未提交实现，不能仅靠 commit 复现实验；完整 git status/log/diff、逐文件 SHA256、源代码快照、配置、协议及测试日志位于 `/home/ni/SYX/drl_v0_v3_freeze/`。`source_audit.json` 核对结果：冻结源文件、原 Greedy baseline manifest 均无变化。

冻结前仅做必要 bug 修正及审计记录：执行管理器发布的取消原因字段实际为 `reason`，策略原先读取 `state_reason`，现已纠正；增加完整候选概率、观测、reward 分项、训练指标、目标刷新、参数哈希及 optimizer 计数记录，增加 evaluation 不更新测试。未修改 reward 权重、网络、学习率、每 transition 更新次数、场景、起点、前端、规划器或成功阈值。

测试结果：catkin 共 59 项，0 error、0 failure；系统 Python 缺少 Torch 跳过的 3 项已在 PTV3 单独通过。环境/reward/mask 9 项通过。PTV3 为 Python 3.8.20、PyTorch 2.1.0，CPU 执行。

Smoke 实际只执行 1 回合：`drl_v0_smoke/v3_final_started`，2 个动作，reward 22.763，新增面积 218.16 m²，checkpoint 更新 16 次。包含一个 17.3 s 的长动作，87 次目标发布，约 5 Hz、最大间隔 0.2 s，无 stale；奖励审计与 mask 均通过。此前 `drl_v0_smoke/v3_final` 是启动前发现源快照放在 ROS 包内导致重复 launch 的基础设施失败记录，未启动策略回合。将快照移至包外后才执行上述唯一 smoke；保留失败记录，没有重复 smoke 策略实验。

正式协议完全保持 Scene 1、起点 `(-14,-14,0.3)`、seed 4777、max_steps 4、max_sim_time 120 s、成功阈值 150 m²、settle 2 s，严格 3 random + 12 train + 3 deterministic eval。正式训练从更新计数 0 的随机初始化开始，未加载 smoke/v2 checkpoint。运行后未追加回合、调参或启动消融。

### 阶段结果与训练前后比较

下表均为每回合均值，失败与零动作回合全部保留。探索代理不是全场真实 coverage；terrain cost 单位为 risk·m，执行失败数不等于未达到面积成功阈值的回合数。

| 阶段 | 回合数 | reward | 新增面积 m² | 探索代理 | 成功率 | 路径 m | terrain cost | 执行失败数 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Random | 3 | 10.170 | 97.56 | 0.3359 | 1/3 | 3.014 | 1.030 | 0 |
| Train | 12 | 17.077 | 155.51 | 0.7505 | 9/12 | 3.269 | 0.961 | 0.167 |
| Eval | 3 | 24.590 | 216.75 | 1.0000 | 3/3 | 4.627 | 1.403 | 0 |
| Train 前 6 | 6 | 20.659 | 188.03 | 0.8337 | 5/6 | 4.275 | 1.272 | 0.167 |
| Train 后 6 | 6 | 13.495 | 123.00 | 0.6672 | 4/6 | 2.264 | 0.651 | 0.167 |

Eval 相对 Random 的平均 reward 为 +14.420；但训练后半相对前半为 **−7.164**。3 次 Eval reward 分别为 19.297、22.780、31.693，均达到面积成功阈值。只有 3 vs 3，不作统计显著性、泛化性或稳定优越性声明。

### A–I 严格验收

| 门槛 | 结果 | 证据 |
|---|---|---|
| A：3 次有效 Eval | PASS | 3/3 有效 summary |
| B：Eval reward > Random | PASS | 24.590 > 10.170 |
| C：Eval 探索代理 ≥ Random | PASS | 1.0000 ≥ 0.3359 |
| D：训练后 6 reward > 前 6 | **FAIL** | 13.495 < 20.659 |
| E：mask 无违规 | PASS | 在线/离线均 30 次检查、0 违规；独立连通性/阈值/ID 核对通过 |
| F：Eval 不训练 | PASS | 更新计数固定 168，模型与磁盘 checkpoint 哈希不变 |
| G：锁定目标刷新、无 stale | PASS | 12 个 >5 s 动作持续刷新；0 stale |
| H：reward 重算一致 | PASS | 30 条 transition，最大绝对误差 0 |
| I：基础设施不误算策略失败 | PASS | 18/18 基础设施有效，控制器与运行期 topic、终止原因交叉检查 |

最终 **FAIL**。这不是闭环无法运行，而是预先约定的学习趋势验收没有通过。

### 奖励、取消原因与动作审计

`reward_audit.csv` 按固定公式重算全部 30 条真实 transition，面积、距离、terrain、failure、success 五项齐全，最大误差为 0。30 条 terrain penalty 均非零。训练阶段面积正奖励合计 168.174、距离惩罚 −1.940、terrain 惩罚 −2.307、执行失败惩罚 −4、成功奖励 +45；面积项明显主导，terrain 惩罚约为面积项的 1.37%，但本轮不调整权重。

| 执行终止原因 | 次数 | 是否执行失败 | 平均 reward |
|---|---:|---|---:|
| target disappeared | 14 | 否 | 5.166 |
| target became visited | 2 | 否 | 9.470 |
| goal tolerance reached | 12 | 否 | 18.060 |
| execution-safe path disappeared | 2 | 是 | 0.614 |

正常动态图取消未扣 failure penalty，安全路径消失的两次取消各扣 2。`greedy target became invalid` 本轮没有实测样本，其不自动失败的分支仅由测试覆盖，不声称实际发生过。

随机阶段从合法 candidate_indices 均匀采样，不从全部 node 采样；独立审计用保存的观测检查 safe adjacency 可达、visited、utility/risk 阈值及稳定 ID 映射。Eval 的 7 次选择全部为 masked argmax。完整概率在 `audit_events.jsonl`，top-k 与选择概率、entropy、reward、outcome 在 `transition_summary.csv`。

全部 12 个长动作保持目标 ID/坐标不变、时间戳递增，刷新约 5 Hz，最大间隔 0.2 s；最长动作 36.9 s。有 EXECUTING 状态样本支持持续执行，未发现 `greedy target stale`。这里只确认本轮未复现，不能保证所有场景永不出现。

### Checkpoint 与基础设施审计

训练产生 21 条真实 transition，每条固定 8 次前向重算更新，合计 168 次；没有复制或合成 transition。Eval 前后磁盘 checkpoint 更新数与存储的 optimizer step 均为 168，文件 SHA256 均为：

```text
e7e9694ee67625c6668f5809a48681ade668c7461a24019b52ca0b69f96b3690
```

3 次 Eval 的内存参数哈希也各自前后相同，且跨回合相同；每条 transition 的 update_epochs 为 0。Eval 新建但不更新 optimizer，内存 optimizer step 为 0→0；磁盘保存的训练 optimizer step 为 168→168，两者口径不同，不是漏记。磁盘参数哈希采用含 dtype/shape 的编码，与在线参数哈希编码不同，应分别比较同一口径的前后值。原始前后证据见 `checkpoint_before_eval.json`、`checkpoint_after_eval.json`、`checkpoint_audit.json`。

18 个回合均有 5 个 running 控制器及运行期传感器、地图、图和 local planner topic。个别 spawn 服务报告等待超时，但后续控制器和传感器已就绪，回合实际执行；这些启动告警保留在 `infrastructure_audit.json`，不能等同于策略执行失败。未发现运行期策略崩溃或 stale，关闭阶段服务断开不计策略失败。最长策略回合仿真时长 41.801 s，未触及 120 s 上限。

### 失败诊断：只分析，不修改

1. **环境候选可用性是已观察到的干扰因素。** random02/03、train06/10/12 均以 `NO_CANDIDATE_TIMEOUT` 零动作结束，不是网络选错了节点。它们保留在正式统计中；控制器和图 topic 有输出并不保证有可达合法候选。21 个训练动作中有 10 个只有一个合法候选，无法提供候选之间的决策比较。
2. **不能把 D 失败全部归因于零动作。** 仅作补充诊断、排除零动作回合后，训练前半 5 个有动作回合平均 reward 24.791，后半 4 个为 20.242，仍下降。Random 唯一有动作回合 reward 30.509，高于 Eval 均值 24.590。因此 B 的优势部分受启动候选可用性影响，不能解释为纯策略改进；此补充分析不替换正式门槛。
3. **网络形成尖锐偏好，但尚未证明稳定改善。** Eval 的 3 个多候选动作分别在 6/5/18 个候选中选择节点 40/25/113，概率为 1.000/0.957/0.713，明显高于均匀概率；对应 entropy 约 0/0.185/0.646。不同状态下选不同 ID 是正常现象，不能将偏好集中直接等同于更好探索。
4. **训练确实更新，但 value 未呈现可信收敛。** 指标均有限，梯度不为零；记录的裁剪前 grad norm 为 1.144–1426.580，代码实际按 max_grad_norm=1.0 裁剪，不能把该数直接称为裁剪后梯度爆炸。记录的 value loss 范围 0.0068–368.226，最后一个 transition 为 292.642，说明仍有大预测误差；不同在线状态及目标不能简单作同一损失曲线比较。没有 NaN 或 checkpoint 停更证据，也不足以宣称 critic 收敛。
5. **奖励面积项主导，执行修复未表现为本轮主要瓶颈。** 正常取消不再误罚，目标刷新正常，仅两次安全路径消失属于真实执行失败。当前证据支持“候选/动态图条件与训练波动共同影响结果”，不支持断言唯一根因就是 policy 或基础设施。本轮不调 reward、不延长训练、不改网络。

### 最终 16 项回答

| 问题 | 回答 |
|---|---|
| 1. 18 回合是否基础设施有效？ | 是，18/18；包括正常记录的零动作环境失败。 |
| 2. mask violation 是否为 0？ | 是，30 次检查、0 违规。 |
| 3. stale 是否消失？ | 本轮 0 次，12 个长动作验证通过；不作全场景保证。 |
| 4. CANCELLED 语义是否正确？ | 实测正常取消不误罚，安全路径消失正确扣罚；无样本分支由测试覆盖。 |
| 5. reward 在线/离线是否一致？ | 是，最大误差 0。 |
| 6. 12 个训练回合是否总体改善？ | 未满足预定改善标准。 |
| 7. 后 6 是否优于前 6？ | 否，13.495 < 20.659。 |
| 8. Eval reward 是否高于 Random？ | 是，24.590 > 10.170，但有候选可用性混杂。 |
| 9. Eval 探索代理是否不低于 Random？ | 是，1.0000 > 0.3359。 |
| 10. Eval 成功率？ | 3/3，即本轮 100%。 |
| 11. Eval 是否没有继续训练？ | 是，计数和参数哈希不变，update_epochs=0。 |
| 12. 是否形成稳定 action preference？ | 多候选状态已形成明显偏好；稳定性能提升尚未证实。 |
| 13. terrain penalty 是否进入 reward？ | 是，30/30 非零，逐条离线核验一致。 |
| 14. 失败主要来自 policy 还是环境/执行？ | 零动作失败直接来自候选不可用；训练退化不能仅由此解释，执行 stale 已排除，不能唯一归因。 |
| 15. 是否可判单场景可学习？ | 否，本轮 A–I 严格验收 FAIL（D 未通过）。 |
| 16. 是否进入 terrain feature 消融？ | 否；本轮停止，先据上述证据决定下一轮诊断。 |

### 产物索引

正式目录保留 `random/`、`train/`、`eval/`、`checkpoints/`，以及 `episode_summary.csv`、`transition_summary.csv`、`reward_audit.csv`、`cancel_reason_summary.csv`、`training_curve.csv`、`evaluation_summary.csv`、`action_mask_audit.json`、`checkpoint_audit.json`、`stale_target_audit.json`、`overall_summary.json`。补充保存 `infrastructure_audit.json` 和 `source_audit.json`。

仅生成两张诊断图：[回合 reward 与新增面积](../terrain_graph/artifacts/drl_v0_overfit/scene1_seed4777_v3/episode_curves.png)、[选择概率与 entropy](../terrain_graph/artifacts/drl_v0_overfit/scene1_seed4777_v3/policy_preferences.png)。本轮仿真已结束，不自动启动新实验。
