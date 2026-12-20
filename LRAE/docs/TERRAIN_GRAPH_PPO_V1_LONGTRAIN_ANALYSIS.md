# Terrain-Graph-PPO-v1 长训练结果分析

> 实验目录：`terrain_graph/artifacts/ppo_v1_longtrain/scene1_seed4777_long/`  
> 完成时间：2026-09-22 13:54（Asia/Shanghai）  
> 分析对象：Scene 1、seed 4777、固定网络/观测/reward/PPO 参数、1510 条真实 transition 训练与最终 5+5 评估

## 0. 核心结论

本轮给出了三个层次不同的结论：

1. **工程与训练管线通过。** 147 个训练 episode、5 个最终 deterministic episode、5 个 legal-random episode均完成；自动审计 `artifact_valid=true`，无 action-mask 错误、无 NaN/Inf，评估前后模型、checkpoint、optimizer step 和 update count 完全一致。
2. **策略确实学到了非均匀且具有安全/距离倾向的动作偏好。** 最终 57 个 `K>=2` 状态中，55 个状态的选中概率超过均匀概率至少 0.05；原 qualification 是 0/26。critic 也不再始终接近随机拟合，21 个长训练 batch 中 18 个 explained variance 为正、11 个超过 0.5。
3. **最终 5 vs 5 的名义结果明显偏向 PPO，但尚不足以证明 PPO 严格优于 Random。** PPO 平均 reward/new area/success 为 `105.08 / 383.94 m² / 4/5`，Random 为 `21.71 / 91.84 m² / 1/5`。然而 Random 有 4/5 回合在产生有效多候选决策前就进入 K=0，PPO 只有 1/5；这类冷启动差异不由策略动作导致，因此放大了组间差距。

对本轮原始问题——“qualification 失败主要因为训练量太少，还是 formulation 本身学不动？”——当前最合理的回答是：

> **130 条 transition 和 2 次 PPO update 明显不足，训练量不足是上一轮失败的重要原因；当前 formulation 可以形成可辨识的策略和 critic。但现有 reward 尺度、PPO 更新波动与 K=0 冷启动仍是实质问题，不能据此宣布 formulation 已经充分有效或具备跨场景泛化能力。**

## 1. 实验完整性

训练从 qualification checkpoint 继续，未修改 Graph Attention 网络、node feature、Terrain Graph、action mask、reward、PPO 算法或超参数。

| 项目 | 结果 |
|---|---:|
| 训练 episode | 147 |
| 长训练收集 transition | 1510 |
| 长训练 `K>=2` decision | 1378 |
| 最终累计 PPO rollout update | 23 |
| 最终累计 optimizer step | 852 |
| 最终 deterministic eval | 5 |
| 最终 legal-random | 5 |
| action mask | 0 违规 |
| 训练指标 | 全部有限，无 NaN/Inf |
| eval checkpoint 冻结 | 通过，前后 SHA256/count 完全一致 |
| 自动产物审计 | `artifact_valid=true` |

23 个 rollout update 包含 qualification 已完成的 2 个 update；本轮新增 21 个 update。最终收集的 1510 条 longtrain transition 中，1464 条进入 update，最后 46 条因不足一个合法 rollout batch 而保留在 `untrained_tail.json`，没有用小 batch 或单样本强行更新。加上 parent checkpoint 已使用的 130 条 qualification transition，最终模型实际经历了 1594 条真实训练 transition。

训练中发生过一次外部进程中断和一次恢复时旧 ROS 孤儿进程冲突。两份现场保存在 `interrupted/`，没有混入正式 episode；恢复后 147 个计入统计的训练 episode 均为 VALID。该事件属于运行恢复问题，不是 action mask、数值或策略失败。

## 2. Actor 是否真正离开均匀策略

这是本轮最强、最不依赖 Gazebo 冷启动的学习证据。

| 阶段 | 多候选状态 | 平均 `P(chosen)-1/K` | 最大值 | 超过 0.05 |
|---|---:|---:|---:|---:|
| Qualification final eval | 26 | 约 0.0217 | 0.0328 | 0/26 |
| Longtrain final eval | 57 | 0.2599 | 0.6149 | **55/57** |

最终 eval 的 policy bias 中位数为 0.2357，四分位范围约 `[0.1514, 0.3276]`，其中 37/57 个状态超过 0.20。所有 deterministic 动作均为 masked argmax，非法动作仍为 0。

长训练 batch 的平均 bias 也从 update 3 的 0.0108 上升到 update 23 的 0.4046；最大 bias 从 0.0598 上升到 0.9759。这说明模型不是仅因确定性 argmax 在近似均匀分布中做微小排序，而是已经对候选赋予显著不同的概率。

需要区分两件事：**非均匀策略证明发生了学习，但不自动证明学到的是最优策略。** 是否学对仍要结合选择特征、闭环收益和对照实验判断。

## 3. 策略实际偏向什么候选

在最终 PPO eval 的 57 个多候选状态中，将选中候选与该状态下“均匀随机候选的特征均值”比较：

| 特征 | 选中值 − 候选均值 | 处于期望一侧的状态 |
|---|---:|---:|
| frontier utility | **-0.0750** | 19/57 高于均值；仅 1/57 为最大 utility |
| node terrain risk | **-0.0817** | 33/57 低于均值；26/57 为最低 risk |
| path distance | **-5.10 m** | 37/57 低于均值；10/57 为最短 |
| path mean risk | **-0.0617** | 43/57 低于均值 |
| path max risk | **-0.1082** | 46/57 低于均值；22/57 为最低 |
| path integrated risk | **-1.5375** | 40/57 低于均值 |

对应的 legal-random 多候选动作只有 15 个，其 node terrain risk 相对候选均值为 `+0.0604`、path mean risk 为 `+0.0244`，接近或略高于均匀预期。

这组结果表明，当前 PPO 的主要行为倾向是：

- 偏向更近的候选；
- 偏向 node/path risk 更低的候选；
- 并不简单追逐最大即时 frontier utility。

因此网络确实使用了与 terrain/distance 有关的信息，而不是只记住 frontier utility 排序。不过 node feature 中没有直接输入完整 path risk，所观察到的低 path risk 可能来自 node terrain risk、相对坐标和 Graph 邻接的联合相关性；当前数据不能把贡献精确归因到某一个 feature。

## 4. Critic 学习情况

长训练新增的 21 个 PPO batch 指标如下：

- explained variance：均值 0.414，中位数 0.541；18/21 为正，11/21 超过 0.5；最后一个 batch 为 0.848；
- value loss：中位数 179.9，最后一个 batch 为 45.27，但最大达到 3100.72；
- 裁剪前 grad norm：1431～8745，实际均按原配置裁剪到 1.0；
- 3 个 batch 的 explained variance 为负，说明 critic 仍会阶段性失配。

相较 qualification 中 explained variance 接近 0，critic 已获得明显学习信号。但它不是稳定、平滑地收敛：update 13、17、19 出现负 EV 和很高 value loss，随后又恢复到 0.7～0.85。

这种振荡与当前任务的 return 分布有关：

- episode 长度和候选数量变化大；
- K=0 会产生零动作回合；
- 达到 success 阈值后，每个后续完成动作都会再次获得 +5 bonus；
- 不同 rollout 的 return 均值随策略行为显著变化。

因此可以说“critic 开始学习”，不能说“critic 已稳定收敛”。

## 5. PPO 更新稳定性

大部分 batch 的更新幅度正常，但存在少数明显尖峰：

| 指标 | 统计 |
|---|---:|
| approx KL 中位数 | 0.0095 |
| approx KL > 0.03 | 4/21 |
| approx KL > 0.10 | 3/21 |
| clip fraction 中位数 | 0.103 |
| clip fraction > 0.20 | 6/21 |
| clip fraction > 0.50 | 2/21 |
| update 23 approx KL | **0.3578** |
| update 23 clip fraction | **0.6736** |

最后一个 update 的 EV 很好，但 KL 和 clip fraction 同时偏高，说明“critic 在该 batch 上拟合较好”和“actor 更新稳定”不是同一件事。最终 checkpoint 是 update 23，因此当前策略虽然表现积极，仍带有一次较大策略更新带来的不确定性。

本报告不据此修改学习率、epoch 或 clip；这些属于下一阶段预先设计的稳定性实验，不能在看到结果后追调并混入本轮结论。

## 6. Milestone evaluation 应如何解读

聚合结果看起来持续改善：

| Update | Eval reward | New area / m² | Success | K=0 | Mean policy bias |
|---:|---:|---:|---:|---:|---:|
| 5 | 59.67 | 281.30 | 1/2 | 1 | 0.043 |
| 10 | 74.80 | 352.49 | 1/2 | 1 | 0.366 |
| 15 | 83.21 | 525.87 | 2/2 | 0 | 0.226 |
| 20 | 98.86 | 613.94 | 2/2 | 0 | 0.326 |

从 update 5 到 20，聚合 reward 增长约 65.7%，new area 增长约 118%。但每个 checkpoint 只有 2 个 episode，且 update 5/10 各有一个零动作 K=0，update 15/20 没有。因此一部分“单调提升”来自冷启动成功率差异。

只看有动作回合时：

- update 5：reward 119.35，area 562.95；
- update 10：reward 149.59，area 702.18；
- update 15：reward 83.21，area 525.87；
- update 20：reward 98.86，area 613.94。

active-only 指标并不单调。因此 milestone 可以支持“后期 checkpoint 能稳定地产生明显策略偏好并完成有效探索”，不能支持“每增加 5 个 update，闭环性能都持续提高”。

## 7. 最终 PPO 与 Legal Random

### 7.1 全部 5 回合的预定口径

| 指标 | PPO deterministic | Legal Random | 名义差值 |
|---|---:|---:|---:|
| 平均 reward | **105.078** | 21.705 | +83.373 |
| 平均 net known-area gain | **383.940 m²** | 91.836 m² | +292.104 m² |
| success proxy | **4/5** | 1/5 | +3 回合 |
| 平均路径 | 44.272 m | 13.283 m | +30.989 m |
| 平均 terrain cost | 9.200 | 3.943 | +5.257 |
| transition | 62 | 17 | +45 |
| K=0 终止 | 1/5 | 4/5 | -3 回合 |

从原始协议看，PPO 的 reward、area、success 均大幅高于 Random。但 Random 的 4 个低分回合中：

- 3 个为零动作 `NO_CANDIDATE_TIMEOUT`；
- 1 个只有一个 K=1 强制动作，随后 K=0；
- 这些回合没有发生真正的随机多候选决策。

也就是说，Random 组实际上只有 random02 提供了完整的多候选随机策略轨迹。初始 K=0 在策略选择前发生，不能归因于 Random 选错。因此当前 5 vs 5 的巨大均值差距同时包含“策略差异”和“冷启动可用性抽样差异”。

### 7.2 有动作/成功回合作诊断

PPO 有 4 个成功 active 回合，均值为：

- reward 131.35；
- new area 479.90 m²；
- path 55.34 m；
- terrain cost 11.50。

Random 只有 1 个成功且有多候选决策的完整回合：

- reward 107.36；
- new area 438.21 m²；
- path 66.28 m；
- terrain cost 19.69。

在这组极小样本的描述性比较中，PPO 同时获得更高 area、较短路径和较低 terrain cost，但 Random 只有 1 条完整轨迹，不能做统计推断。

### 7.3 按移动距离归一化

使用组总量比值作诊断：

| 指标 | PPO | Random |
|---|---:|---:|
| net area / path | **8.67 m²/m** | 6.91 m²/m |
| terrain cost / path | **0.208** | 0.297 |

这表明 PPO 的高 terrain cost 主要来自它实际移动得更多；单位路径 terrain cost 反而约低 30%。该结果与“最终策略偏向低风险、短路径候选”的动作级证据方向一致，但仍受 Random 有效轨迹太少限制。

## 8. Reward 差距由什么构成

最终每组 5 回合的平均 reward 分解为：

| 分量 | PPO | Random |
|---|---:|---:|
| 累计 area reward | +53.111 | +9.554 |
| distance penalty | -2.192 | -0.660 |
| terrain penalty | -1.840 | -0.789 |
| failure penalty | 0.000 | -0.400 |
| success bonus | **+56.000** | +14.000 |
| total | **105.078** | 21.705 |

PPO 与 Random 的 83.37 reward 差距中，约 42 分直接来自 success bonus 差异，约 43.56 分来自累计 area reward 差异，其余为距离、terrain 和 failure penalty。

PPO 的四个成功回合分别累积 65～75 分 success bonus。由于当前固定 horizon 下达到阈值后的每个完成动作都会再次获得 +5，reward 会奖励“较早达到阈值并继续执行更多动作”。所以 reward 不能单独解释为覆盖效率，必须同时报告 net area、路径和 terrain cost。

另一个口径差异是：PPO 平均 net known-area gain 为 383.94 m²，但动作级累计 area reward 对应的累计正增量约 531.11 m²。动态地图已知面积会波动，逐动作正增量之和不等于起终点净增量。论文中必须明确区分这两个量。

## 9. 与 Qualification 的关系

| 指标 | Qualification eval | Longtrain final eval |
|---|---:|---:|
| reward | 50.214 | **105.078** |
| net area | 279.558 m² | **383.940 m²** |
| success | 3/5 | **4/5** |
| mean policy bias | 0.0217 | **约 0.260** |
| 超过 +0.05 的多候选状态 | 0/26 | **55/57** |

策略偏好的变化是可靠的 pre/post 学习证据。闭环均值也改善，但不是严格配对实验；同一 Scene/start 下 Gazebo 冷启动仍非确定。最直接的反例是 Random baseline：qualification 时 Random 有 2/5 K=0，长训练最终对照有 4/5 K=0，reward 从 54.43 降到 21.71。这种大幅变化不可能由被冻结不变的随机策略“退化”解释，只能说明小样本冷启动方差很大。

训练 episode 自身也不是单调上升：前 30 回合平均 reward/area/success 为 `81.82 / 451.33 / 83.3%`，最后 30 回合为 `91.62 / 429.94 / 76.7%`。reward 略升但 area 和 success 未同步升高，再次说明训练 episode 均值受随机采样、K=0 和重复 bonus 共同影响，不能代替冻结 deterministic eval。

## 10. 当前能证明与不能证明什么

### 能证明

1. 自定义 PPO/GAE/动态 Graph/action mask 管线能在真实 Gazebo transition 上持续训练，不只是离线 bandit 能学习。
2. 130 transition、2 update 的 qualification 确实处于严重欠训练状态。
3. 长训练后 actor 明显离开均匀分布，旧资格门槛 J 已被大幅跨过。
4. critic 在多数 rollout 上获得正 explained variance，formulation 并非完全不可学习。
5. 最终策略在其访问到的状态中表现出短路径、低 node/path risk 的选择倾向。
6. 最终 5 回合的 PPO 原始均值明显高于本轮 5 回合 Random 原始均值。

### 不能证明

1. 不能以当前 5 vs 5 宣称 PPO 在统计意义上优于 Random；Random 只有 1 条完整多候选轨迹。
2. 不能把 PPO/Random 的 K=0 差异归因于策略，因为多数 K=0 在策略动作前发生。
3. 不能宣称 critic 或 PPO 已稳定收敛；EV、value loss、KL 和 clip fraction 均有尖峰。
4. 不能宣称 terrain feature 单独带来收益；本轮没有 Graph-PPO-without-terrain 的正式消融。
5. 不能宣称跨场景泛化；训练与评估均为 Scene 1、单 seed、固定出生点。
6. 不能把累计 reward 等同于覆盖效率，因为重复 success bonus 和累计正面积增量都会放大长轨迹收益。

## 11. 下一步建议

当前不建议立刻继续加训练量或调 PPO 参数。最优先的是修复“评估可比性”，否则更多 5-run 对照仍可能被 K=0 方差支配。

建议按以下顺序进行：

1. **冻结 final checkpoint 和 update 20 checkpoint。** final 作为预定最终模型；update 20 只作稳定性诊断，不事后挑选最好 checkpoint。
2. **设计候选就绪分层评估。** 对每种策略同时报告：全部启动的 unconditional 结果、进入至少一个 `K>=2` 状态后的 conditional 结果、以及 pre-policy K=0 率。门槛必须在新实验前固定并对所有方法一致。
3. **扩大 Scene 1 evaluation 数量。** 建议 PPO 与 legal-random 各至少 20 次，交替运行以平衡时间漂移；若资源有限，至少各 10 次。不要删除 K=0，而是单独分层报告。
4. **增加真实 Greedy-Terrain 对照。** Random 只能验证“优于无策略”；论文需要与现有 Greedy-Terrain、Frontier-only/Distance-aware 的真实闭环结果比较。
5. **在评估可比后再决定是否调 PPO。** 若 final 的 KL/clip 尖峰在更多评估中造成不稳定，再预先定义较小 learning rate、较少 epoch 或 target-KL 的独立 v2；不能回写本轮参数。
6. **最后才做多场景。** Scene 1 的匹配对照稳定后，再进入 Scene 2/4；Scene 3 必须把冷启动连接失败作为独立系统指标，而不是混入策略性能。

## 12. 最终判定

| 判定对象 | 结论 |
|---|---|
| PPO 工程实现 | **PASS** |
| 长训练数据完整性 | **PASS** |
| Actor 是否发生学习 | **PASS** |
| Critic 是否获得学习信号 | **PASS，但有振荡** |
| 当前 formulation 是否完全学不动 | **否** |
| 训练量不足是否是 qualification 失败的重要原因 | **是** |
| 最终策略是否已被严格证明优于 Random | **尚未证明** |
| 是否可直接进入论文多场景正式结论 | **否，先补匹配且足量的 Scene 1 对照** |

本轮最重要的科研价值不是“105 大于 21”这一组容易受 K=0 影响的数字，而是建立了完整证据链：**随着真实训练量增加，策略从近似均匀变成稳定的非均匀选择，并在动作层面形成低风险、短路径倾向；critic 也从接近无解释力变为多数 batch 可解释 return。** 下一步需要通过更公平的闭环评估确认这些已学到的偏好是否稳定转化为探索效率优势。

## 13. 证据入口

- `terrain_graph/artifacts/ppo_v1_longtrain/scene1_seed4777_long/overall_longtrain_summary.json`
- `terrain_graph/artifacts/ppo_v1_longtrain/scene1_seed4777_long/longtrain_audit.json`
- `terrain_graph/artifacts/ppo_v1_longtrain/scene1_seed4777_long/training_metrics.csv`
- `terrain_graph/artifacts/ppo_v1_longtrain/scene1_seed4777_long/training_episodes.csv`
- `terrain_graph/artifacts/ppo_v1_longtrain/scene1_seed4777_long/milestone_eval.csv`
- `terrain_graph/artifacts/ppo_v1_longtrain/scene1_seed4777_long/final_eval.csv`
- `terrain_graph/artifacts/ppo_v1_longtrain/scene1_seed4777_long/final_random.csv`
- `terrain_graph/artifacts/ppo_v1_longtrain/scene1_seed4777_long/checkpoints/final.pt`

