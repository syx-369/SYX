# Terrain-Graph-PPO-v2 实现、门禁与运行记录

更新时间：2026-09-22（Asia/Shanghai）

## 1. 当前结论

PPO-v2 已完成独立实现并通过离线门禁与修正后的 Scene 1 Gazebo 冒烟测试。
当前已启动短资格训练，目标为 **400 条已经参与 PPO 更新的真实 transition**，处于
计划中的第四阶段。此时不能宣称 PPO-v2 已优于 PPO-v1；正式比较必须等短训练冻结
checkpoint 后进行。

## 2. 路径搜索修改

现有代码保留三种可配置模式：

- `distance_dijkstra`：原 v1 距离最短路径，仍是公共基类默认值，可直接回退；
- `terrain_astar`：当前 v2 使用的 terrain-aware A*；
- `risk_constrained`：过滤超过单边最大风险或未知率阈值的边，再做 terrain-aware A*。

当前 A* 广义边代价为：

```text
edge_distance × (
    1
    + 2.0 × edge_mean_risk
    + 1.0 × edge_max_risk
    + 0.5 × edge_unknown_ratio
)
```

启发函数使用到目标的欧氏距离。由于所有附加项均非负，广义边代价不小于几何距离，
因此该启发函数不会高估。搜索具有稳定的 node ID 次序作为等价路径的确定性裁决。

在确定性审计图中：

| 搜索 | 路径 | 距离 | 平均风险 | 积分风险 |
|---|---|---:|---:|---:|
| 原 Dijkstra | `0-1-4` | 2.0 m | 0.9 | 1.8 |
| terrain A* | `0-2-3-4` | 3.0 m | 0.1 | 0.3 |
| 风险约束搜索 | `0-2-3-4` | 3.0 m | 0.1 | 0.3 |

这个结果只验证搜索实现能够用 1 m 距离换取 1.5 risk·m 的积分风险下降，不代表
Gazebo 上已经获得同等收益。

一个重要修正是：候选生成器和 Execution Manager 现在使用同一种可配置搜索。
第一次冒烟中仅候选侧使用 A*、执行侧仍重算 Dijkstra，因此该回合只视为接口冒烟。
修正后 v2 launch 会给两侧同时传入相同 A* 和权重；v1 launch 不传参数，继续使用
原 Dijkstra。

## 3. PPO-v2 网络

v1 的图编码器、状态解码器、critic、reward、PPO 数学与主要超参数保持不变。v2
只在 actor 的每个合法候选表示中加入：

```text
path_distance
path_mean_risk
path_max_risk
path_integrated_risk
```

四维特征先归一化，再经过路径 MLP，得到与图节点 embedding 同维的 residual；随后
与对应候选节点的图 embedding 相加融合，再生成 pointer key 和目标概率。路径 MLP
末层初始为零，所以从 v1 导入 backbone 时，v2 初始行为与 v1 相同，不会由随机新
分支立即破坏已有策略。

v2 使用独立的：

- 模型：`drl_model_v2.py`；
- trainer：`ppo_training_v2.py`；
- ROS 节点：`ppo_policy_node_v2.py`；
- 配置：`terrain_graph_ppo_v2.yaml`；
- launch：`ppo_closed_loop_v2.launch`；
- checkpoint 版本：`Terrain-Graph-PPO-v2`；
- artifact 根目录：`artifacts/ppo_v2_*`。

v1 checkpoint 不能通过 v2 的常规 `load()` 加载。只有初始化脚本能显式读取
`Terrain-Graph-PPO-v1`，并且只导入名称和张量形状兼容的 48 个 backbone 参数；
四个新增路径 MLP 张量保持为 v2 新参数。生成的 v2 checkpoint 随即使用独立版本号。

## 4. 离线门禁结果

门禁文件：`terrain_graph/artifacts/ppo_v2_offline/offline_gate.json`。

已通过：

1. K=1、K=2、K=5 和变长图的候选路径特征形状、candidate ID/node index 对齐；
2. 1000 次随机采样只产生合法候选，非法节点没有概率项；
3. v1 checkpoint 被 v2 常规加载器明确拒绝；
4. 固定对称小图从交叉熵 0.6931 过拟合到 0；
5. 交换两个候选的路径风险后，v2 的概率从 `[1, 0]` 翻转为 `[0, 1]`；
6. 相同反事实下，v1 最大概率变化为 0，v2 为 1.0；
7. 将 terrain 输入置零后，v2 回到 `[0.5, 0.5]`，最大概率变化为 0.5；
8. 既有 v1 PPO 与 DRL 回归测试全部通过。

这些结果证明新 actor **有能力**使用路径风险，不能替代真实训练后的敏感性和性能
评估。

## 5. Gazebo 冒烟结果

有效的修正后冒烟目录：

```text
terrain_graph/artifacts/ppo_v2_smoke/scene1/smoke02
```

结果：

- 6 次连续目标决策，6 条 rollout；
- K>=2 决策 5 次；
- action-mask violation 为 0；
- reward 61.374；
- 已知面积增益 443.61 m²；
- 实际路径 19.995 m；
- terrain cost 5.610 risk·m；
- 无 NaN/Inf；
- 回合前后模型 SHA 相同，ROS 采集进程没有擅自训练或覆盖 checkpoint；
- runner 退出后无 ROS/Gazebo 残留进程；
- 每个目标刚被接受时，policy 保存的 A* `path_node_ids` 与 Execution Manager 的
  `active_path_node_ids` 一致；执行过程中会按机器人新位置和更新后的图正常重规划。

本回合有 2 次 `execution-safe path disappeared` 取消，随后系统恢复，另外 4 个目标
到达。它不是 action-mask 错误，但需要在短训练中统计取消率，判断 A* 权重是否使
动态重规划更敏感。

## 6. 当前短资格训练

运行根目录：

```text
/home/ni/SYX/LRAE/terrain_graph/artifacts/ppo_v2_qualification/scene1_seed4777
```

后台会串行运行真实 Scene 1 回合。每当缓存达到至少 64 条 transition 且其中至少
32 条是 K>=2 决策，才在回合之间执行一次 PPO rollout update。目标不是“采集到
400 条”就停止，而是至少 **400 条已经被 PPO 更新消费** 的 transition。

主要进度文件：

```text
progress.json
console.log
training_episode_summaries.json
updates/update_XXX.json
checkpoints/latest.pt
```

可使用：

```bash
watch -n 5 'cat /home/ni/SYX/LRAE/terrain_graph/artifacts/ppo_v2_qualification/scene1_seed4777/progress.json 2>/dev/null; tail -n 8 /home/ni/SYX/LRAE/terrain_graph/artifacts/ppo_v2_qualification/scene1_seed4777/console.log'
```

资格训练完成后才进入第五阶段：冻结 `latest.pt`，运行 PPO-v2 Full、PPO-v1 和
Legal Random 各 5 个匹配回合，并按 reward、面积、路径、area/path、terrain
cost/path、成功率、K 分布、取消和规划失败统一比较。

