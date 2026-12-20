# 已知远目标导航：PPO 示范初始化与短训练资格核验

日期：2026-10-10。本文是 Scene 1 固定起终点的**工程资格报告**，不是论文正式统计结果。任务是已知终点、未知环境的在线探索导航：策略从当前 Terrain Graph 的合法候选中选择子目标，Execution Manager、Terrain A* 和 Local Planner 负责执行；PPO 不直接输出速度命令。终点 world 坐标为 `(12, 12)`，出生点为 `(-14, -14)`，到达判定为真值误差不超过 1.5 m 且连续停留 2 s。真值仅由独立监视器判定结果，不进入选点。

## 问题定位

原目标条件 PPO 训练目录 `terrain_graph/artifacts/known_goal_ppo_v1/scene1_qualification_rosfix/` 已有 4 个训练回合、79 条用于更新的 transition、2 次 PPO rollout 更新，但 4 回合均未到达终点。对 75 条 `K≥2` 的原训练观测，使用**完全相同的在线候选集**分别计算原 PPO 动作和现有目标引导风险启发式动作，只有 1 条选择相同。启发式分数为

```text
-候选到终点的直线余距 - 0.35×图上路径长度
- 0.70×路径积分风险 + 1.0×frontier utility
```

这不能证明启发式全局最优，但说明原 PPO 尚未学会这条基本的目标推进规律。原 checkpoint 的独立冻结 Gazebo 回合进一步复现失败：36 次 `episode_steps`、151.68 m 行驶、850.02 s 仿真上限，终点真值误差仍为 16.64 m，9 次子目标失败；在明显绕行前，多数已选子目标仍能被执行器到达。因此主要问题首先是选点，执行失败会进一步放大损失。

## 最小修正及离线门禁

新增 [`warmstart_known_goal_ppo.py`](../terrain_graph/scripts/warmstart_known_goal_ppo.py)：**不改图前端、Terrain A*、执行器、奖励或 PPO 算法**，仅用既有在线 rollout 观测和上述启发式产生合法候选的伪标签，对原目标条件 PPO actor 做短暂行为克隆初始化。原 checkpoint 不覆盖。四个原训练回合中，episode001–003 的 57 个多候选观测用于拟合，episode004 的 18 个用于选 epoch；12 个 epoch 中按留出交叉熵选第 8 个。

| 离线检查 | 初始化前 | 初始化后 |
| --- | ---: | ---: |
| 训练观测与伪标签 top-1 一致率 | 0/57 | 48/57 |
| 留出观测与伪标签 top-1 一致率 | 0/18 | 13/18 |
| 79 个原观测的非法动作 | — | 0 |

留出 episode004 的状态**已被父 checkpoint 在原 PPO 训练中见过**，因此它只用于检查伪标签拟合是否跨回合保持，不能称为真正独立泛化测试。伪标签只使用已知目标和当前在线图的候选、路径长度及风险；不读取完整真值地图。行为克隆本身不是一次 PPO 更新，也不能单独证明到达率。

原 checkpoint SHA-256：`65a9fadf9845aded9f2fced0eee18e01890b574a50f708ed53e98b41c6ffd923`。行为克隆初始化 checkpoint 位于 `terrain_graph/artifacts/known_goal_ppo_v1/scene1_heuristic_warmstart_20261010/checkpoints/latest.pt`，SHA-256 为 `b5bac51689514d71ccb0c368a34015ca100de398dcb61b411de6228738880062`。源文件哈希、逐 epoch 指标和门禁结果见同目录 `warmstart_audit.json`。四回合的 rollout 与目标日志还独立逐行核验过目标 ID，对齐错误数均为 0。

## Gazebo 真实回合与 PPO 更新

所有下列回合使用相同 Scene 1、起终点、目标半径、850 s 上限、Terrain Graph、执行器与 Local Planner；`goal_ppo` 的冻结评估 seed 均为 8801，基线脚本并不使用该 seed 做随机化。四个 `run_metadata.json` 均为 `VALID`，但任务几何仍标记 `PROVISIONAL_TARGET_GEOMETRY_AUDIT`，所以 `formal_eligible=false`。表中“步数”来自 `episode_summary.episode_steps`，可能与 `goal_decisions.jsonl` 中包含终止时待执行目标的发布条数差 1。

| 策略 | 到达 | 步数 | 路径 m | 仿真 s | 子目标失败 | 末端真值误差 m |
| --- | :---: | ---: | ---: | ---: | ---: | ---: |
| 原 PPO 冻结 | 否，超时 | 36 | 151.68 | 850.02 | 9 | 16.64 |
| 行为克隆初始化 PPO 冻结 | 是 | 8 | 42.92 | 195.81 | 0 | 1.15 |
| 初始化后再做一次 PPO 更新，冻结 | 是 | 8 | 41.31 | 184.40 | 0 | 1.00 |
| 现有目标引导启发式基线 | 是 | 9 | 40.97 | 188.20 | 0 | 1.28 |

证据目录依次为：

- [原 PPO 独立评估](../terrain_graph/artifacts/known_goal_ppo_v1/scene1_frozen_eval_20261010/episode001/)
- [初始化 PPO 独立评估](../terrain_graph/artifacts/known_goal_ppo_v1/scene1_warmstart_eval_20261010/episode001/)
- [PPO 更新后独立评估](../terrain_graph/artifacts/known_goal_ppo_v1/scene1_ppo_updated_eval_20261010/episode001/)
- [匹配启发式评估](../terrain_graph/artifacts/known_goal_ppo_v1/scene1_matched_baseline_eval_20261010/episode001/)

短 PPO 训练从**初始化模型的独立复制件**开始，目录为 `terrain_graph/artifacts/known_goal_ppo_v1/scene1_warmstart_ppo_short_rosenvfix_20261010/`。前 4 个 Gazebo 训练回合均到达终点，分别收集 7、8、9、9 条 transition，路径约 40.20、40.09、43.57、40.45 m。这些回合在参数更新前采集，不能冒称“更新后四次成功”。累计 33 条 transition、其中 29 条为 `K≥2` 决策后，发生 **1 次** PPO rollout 更新；`progress.json` 为 `TARGET_REACHED`，新 checkpoint 哈希与初始化 checkpoint 不同。更新日志：`approx_kl=0.0322`、`clip_fraction=0.2813`、critic `explained_variance=-0.0105`；裁剪前梯度范数和 value loss 较高，价值函数尚不稳定，不宜据此长训。更新后的独立冻结回合确实再次到达，说明这一次更新没有破坏闭环，但只是一回合资格验证。

首次启动短训练曾因 `conda run` 改写 PATH，使 ROS `xacro` 缺少系统 `rospkg` 而在 Gazebo 启动前失败；失败目录 `scene1_warmstart_ppo_short_20261010/` 保留，**零有效采样、零参数更新**。重试只用 `PTV3` 的绝对 Python 路径运行训练协调器，保持 ROS 子进程使用系统 Python；没有改算法或丢弃失败证据。所有已完成 Gazebo 回合退出后均无残留 ROS/Gazebo 进程。

## 地形风险结论与论文边界

PPO 回合的风险来自在线 `/plane_OccMap` 对**实际里程计轨迹**的采样，不是候选图上预测风险。对应“风险积分 / 已知路段风险每米 / 已知比例”分别为：原 PPO `27.59 risk·m / 0.184 / 0.988`，初始化模型 `10.32 / 0.256 / 0.941`，PPO 更新后 `9.33 / 0.242 / 0.932`。新模型总风险积分下降主要伴随路径大幅缩短；**每米已知路段风险并未优于旧失败回合**。旧回合未到终点、地图已知比例不同，二者不能用来证明风险最优。现有启发式评估节点也未记录同口径的实际轨迹风险，暂不能做有效的 PPO/基线安全性对比。

本次证明的是“最小示范初始化 + 一次真实 PPO 更新能够在固定任务中到达”，而不是 PPO 优于启发式、跨场景泛化、地形风险优势或论文实验完成。现有 Terrain A* 已含路径风险代价和显式候选路径风险特征；**未移植 TRG-Planner 的方向相关风险模型**。

## 最短的下一步

1. 固定并核验目标几何与评估口径，解除 `PROVISIONAL_TARGET_GEOMETRY_AUDIT` 前不把这些回合标为正式结果。
2. 给启发式基线补同口径的在线实际轨迹风险审计，然后冻结当前 PPO checkpoint；先在少量**不同且可达的起终点任务对**做配对评估，报告到达率、时间、路径长度、风险积分、风险/已知米及未知路段比例。
3. 若目标是论文中的“地形感知”贡献，再做一个同架构、同任务预算的无地形风险输入/代价消融；没有稳定的风险收益前，不扩展网络或长训，也不声称安全性提升。
