# Terrain-Graph-PPO-v2.2 最终资格审计

## 1. 审计结论

PPO-v2.2 已完成 Scene 1 短资格训练，并通过全部离线资格门禁，可以进入冻结匹配评估。

这里的“通过”只表示模型、训练数据和地形路径分支具备继续评估的资格，不表示 PPO-v2.2 已经优于 PPO-v1 或 Legal Random。性能优劣必须由独立冻结评估给出。

审计原始结果：

`terrain_graph/artifacts/ppo_v22_qualification/scene1_seed4777_attempt2/qualification_audit.json`

最终 checkpoint：

`terrain_graph/artifacts/ppo_v22_qualification/scene1_seed4777_attempt2/checkpoints/latest.pt`

SHA-256：

`59436632415b2fa6cdae9abaf09bdbfbe3ee92f5108e36cf94e0066adbcf3e4f`

## 2. 训练完整性

- 完成回合：42；
- 采集并训练 transition：421；
- 有效 `K>=2` 决策 transition：386；
- rollout 更新：6；
- optimizer 更新：224；
- Action Mask 违规：0；
- 待训练 transition：0；
- 训练状态：`TRAINING_COMPLETE`。

42 个回合中有 9 个零 transition 冷启动回合，可用探索回合为 33 个。冷启动失败保留在原始结果中，没有删除或改写。

## 3. 数值稳定性

全部 6 次 rollout 更新的指标均为有限值，没有 NaN 或 Inf。

- explained variance：0.739～0.858；
- 最大 approximate KL：0.0667；
- 最大 clip fraction：0.35；
- 最终 value loss：8.62；
- 路径编码器累计参数变化 L2：0.4560。

因此 critic 没有明显失效，路径编码分支也确实参与了训练更新。

## 4. 路径风险反事实审计

在全部 386 个真实 `K>=2` 状态上进行反事实测试：

- 交换候选路径风险：10/386 个动作翻转，平均 Total Variation 为 0.01685；
- 将全部路径风险置零：5/386 个动作翻转，平均 Total Variation 为 0.01520；
- 将全部路径特征置零：4/386 个动作翻转，平均 Total Variation 为 0.01493；
- PPO-v1 交换路径风险：0 个动作翻转，Total Variation 为 0。

最终策略平均最大动作概率为 0.4900，平均归一化熵为 0.4436，最大概率超过 0.95 的状态占 16.32%，没有出现严重策略坍缩。

结果表明 PPO-v2.2 对整条候选路径风险具有可测但仍较温和的敏感性，并且这种敏感性不是 PPO-v1 原本就具有的行为。

## 5. 训练前后趋势

使用前 10 个与后 10 个可用回合进行趋势比较：

| 指标 | 前期均值 | 后期均值 | 相对变化 |
|---|---:|---:|---:|
| 已知面积增益 | 536.54 m² | 549.82 m² | +2.47% |
| 路径长度 | 64.03 m | 64.88 m | +1.32% |
| 面积/路径 | 8.470 | 8.567 | +1.14% |
| Terrain cost | 15.540 | 14.277 | -8.12% |
| Terrain cost/路径 | 0.2462 | 0.2216 | -10.02% |
| Reward | 46.12 | 44.05 | -4.49% |
| 执行失败数 | 1.2 | 1.2 | 0% |

地形代价和单位路径地形代价下降，同时面积效率没有退化。这是积极趋势，但训练 reward 略有下降，因此不能仅凭训练曲线宣称整体性能提升。

## 6. 冻结匹配评估

已启动全新的三方匹配评估：

`terrain_graph/artifacts/ppo_v22_matched_eval/scene1_5x3_settle10`

比较方法为：

- PPO-v2.2 Full；
- PPO-v1；
- Legal Random。

每种方法运行 5 个回合，并统一使用：

- Scene 1 与固定出生点 `(-14, -14, 0.3)`；
- Terrain A*；
- Execution Manager 与 LRAE Local Planner；
- 最多 16 步和 300 秒仿真时间；
- 相同 Action Mask 与候选生成规则；
- 首次决策前 10 秒仿真前端稳定时间；
- 冻结 checkpoint，不进行在线更新。

10 秒稳定时间只发生在 episode 初始化之前，不计入 300 秒策略预算；三种方法使用完全相同的设置。成熟图建立后若仍然 `K=0`，仍按真实失败保留。

## 7. 当前判断

PPO-v2.2 已满足进入冻结评估的必要条件。下一项关键证据不是继续增加训练步数，而是观察它能否在相同底层规划与控制条件下，相对 PPO-v1 和 Legal Random 降低 `terrain cost/path`，同时保持 `area/path`、成功率和执行稳定性。
