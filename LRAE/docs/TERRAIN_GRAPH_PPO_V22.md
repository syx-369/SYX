# Terrain-Graph-PPO-v2.2 实现与运行记录

## 1. 修改动机

PPO-v2.1 完成 451 条 transition 短训练后，reward、数值稳定性和 `terrain cost/path` 趋势均通过审计，但真实状态反事实门禁失败：在 411 个 `K>=2` 状态上交换候选路径风险，只产生 0 次动作翻转，平均 Total Variation 为 0.00124。

进一步拆分反事实输入后发现：

- 清零节点 terrain 特征：85/411 次动作改变；
- 清零路径风险：0/411 次动作改变；
- 清零全部路径特征：0/411 次动作改变。

因此 v2.1 的 terrain 改善主要来自目标节点 terrain 特征，不足以证明 actor 使用了整条候选路径风险。

## 2. v2.2 最小修改

保持以下内容不变：

- LRAE terrain 前端；
- Terrain Graph 和候选动作；
- Terrain A*；
- Execution Manager 与 Local Planner；
- PPO 算法和主要超参数；
- v2.1 的一次性成功奖励；
- `w_terrain=1.0`；
- v2.1 图编码器、pointer、critic 和路径 MLP 权重。

只在原 pointer logits 上加入显式、固定最小强度的候选路径代价：

```text
path_cost = 0.25 * normalized_path_distance
          + 2.00 * path_mean_risk
          + 1.00 * path_max_risk
          + 0.50 * normalized_path_integrated_risk

final_logits = learned_pointer_logits - 0.25 * centered(path_cost)
```

中心化不改变 softmax 的相对结果，只改善数值表达。PPO 仍然训练图编码器、pointer 和路径 MLP；显式代价项用于保证路径分支不会再次被节点图表示完全淹没。

v1、v2、v2.1 的代码和 checkpoint 均未覆盖。v2.2 使用独立模型、trainer、配置、launch、checkpoint 和 artifact 目录。

## 3. 强度筛选

在 v2.1 保存的全部 411 个真实 `K>=2` 状态上离线扫描路径代价强度。选择 0.25 的原因：

- 相对 v2.1 仅改变 2.43% 动作；
- 路径风险交换产生 12/411 次动作翻转；
- 路径风险交换平均 Total Variation 从 0.00124 提高到 0.01022；
- 平均归一化熵从 0.29344 变为 0.29277，几乎不变；
- 最大概率超过 0.95 的状态比例从 23.84% 变为 23.60%。

因此 0.25 是当前扫描中满足路径敏感性门禁、同时对 v2.1 行为扰动较小的最小强度。

扫描原始结果：

`terrain_graph/artifacts/ppo_v21_qualification/scene1_seed4777/v22_path_fusion_prototype.json`

## 4. 离线门禁

以下门禁全部通过：

- `K=1`、`K=2`、`K=5` 和变长图路径特征对齐；
- 1000 次采样没有非法动作；
- v1/v2.1 checkpoint 不能误加载成 v2.2；
- 固定小图可以过拟合；
- 交换路径风险后动作排序随之改变；
- v1 对路径交换严格不敏感；
- v2.2 初始 checkpoint 在 411 个真实状态上通过路径敏感性门禁；
- 没有严重策略坍缩。

主要证据：

- `terrain_graph/artifacts/ppo_v22_qualification/scene1_seed4777/offline_gate.json`
- `terrain_graph/artifacts/ppo_v22_qualification/scene1_seed4777/pretraining_real_state_gate.json`

初始 checkpoint：

`terrain_graph/artifacts/ppo_v22_qualification/scene1_seed4777/checkpoints/initial.pt`

SHA-256：

`2ad1464a41891ab2e6886c143c6580745f3efebea55e4d8713d718e33c435911`

## 5. Gazebo 冒烟测试

有效冒烟回合位于：

`terrain_graph/artifacts/ppo_v22_smoke/scene1/smoke05_clean_wait15`

结果：

- 回合步数：6；
- `K>=2` 有效 PPO 决策：4；
- Action Mask 违规：0；
- 已知面积增益：493.20 m²；
- 路径长度：44.08 m；
- Terrain cost：4.0832；
- Terrain cost/path：约 0.0926；
- 成功奖励非零次数：1；
- checkpoint 参数在回合前后保持不变；
- ROS/Gazebo 正常清理。

该回合将候选等待窗口临时延长到 15 秒，只用于验证闭环。正式训练恢复原协议的 5 秒等待窗口。

此前的冷启动和仿真启动失败均原样保留，没有覆盖或伪装成成功结果。

## 6. 当前正式短训练

PPO-v2.2 短资格训练已经启动，目标约 400 条训练 transition：

`terrain_graph/artifacts/ppo_v22_qualification/scene1_seed4777_attempt2`

正式训练使用：

- Scene 1；
- 固定出生点；
- seed 4777；
- 最多 16 步、300 秒仿真时间；
- 5 秒无候选等待；
- 每批至少 64 条 transition 且至少 32 条 `K>=2` 决策；
- 只在回合之间执行 PPO 更新。

训练完成后必须再次执行真实状态路径敏感性审计和冻结匹配评估，不能用训练 reward 直接证明优于基线。

