# LRAE Terrain-Graph-PPO 项目进度与论文对比

> 更新时间：2026-09-22  
> 对比论文：*Terrain-aware graph-based deep reinforcement learning for autonomous exploration in uneven environments*，Control Engineering Practice, 2026

## 1. 当前项目定位

当前系统是在 LRAE 的地形感知和运动执行基础上，加入 Terrain-aware Informative Graph 与 PPO 高层目标选择策略：

```text
Gazebo / Scout
  → LRAE 地形可通行性地图
  → Terrain-aware Informative Graph
  → PPO 选择可达探索目标
  → Dijkstra 图路径
  → Execution Manager
  → Local Planner / Path Follower
  → 机器人运动并更新地图
```

PPO 只负责高层目标选择，不直接输出速度或转向控制。当前采用“远端探索目标宏动作”：PPO 选择一个可达目标，Dijkstra 生成中间图路径，Local Planner 负责实际运动。

## 2. 已完成工作

- LRAE 四个 Gazebo 场景及地形前端已核验；
- 修复并回归验证了 LRAE `FitPlane()` 质心初始化问题；
- 完成固定 2 m 格点的 Terrain Graph；
- 节点已包含地形风险、Frontier utility 和 visited；
- 边已包含距离、平均风险、最大风险、unknown ratio 和 execution-safe；
- 完成 Greedy-Terrain 目标选择与真实闭环；
- 完成 Terrain-Graph-DRL-v0 和 PPO-v1；
- 完成 PPO checkpoint、rollout、action mask 和训练审计；
- 完成 Scene 1 长训练、PPO/Random公平评估与地形敏感性审计；
- 完成 PPO 可视化闭环，验证高层动作确实由 PPO 决策。

## 3. PPO-v1主要结果

### 3.1 长训练

| 指标 | 结果 |
|---|---:|
| 训练回合 | 147 |
| 新收集 transition | 1510 |
| `K>=2` 决策 transition | 1378 |
| PPO rollout update | 23 |
| optimizer update | 852 |
| action-mask违规 | 0 |
| NaN/Inf | 0 |

训练管线、checkpoint延续、冻结评估和真实Gazebo闭环均已通过工程验收。

### 3.2 Scene 1公平评估

进入至少一次 `K>=2` 多候选决策后的条件结果：

| 指标 | PPO，n=8 | Legal Random，n=9 | PPO相对变化 |
|---|---:|---:|---:|
| 平均reward | 135.20 | 92.41 | +46.3% |
| 已知面积增益 | 507.25 m² | 500.25 m² | +1.4% |
| 路径长度 | 57.98 m | 67.89 m | -14.6% |
| 面积/路径 | 8.75 m²/m | 7.37 m²/m | +18.7% |
| terrain cost/路径 | 0.213 | 0.171 | +24.4%（较差） |
| success proxy | 100% | 100% | 相同 |

当前PPO的主要优势是路径更短、单位路径探索面积更高；现有结果不能证明PPO降低了地形风险。

### 3.3 地形特征敏感性

- 真实 `K>=2` 状态：115个；
- terrain输入全部置零：仅3/115个动作改变；
- terrain状态内置乱3680次：动作翻转率5.76%；
- 策略概率与path distance的平均Spearman相关：`-0.509`；
- 策略概率与node terrain risk的平均Spearman相关：`+0.084`。

结论：PPO-v1主要依赖距离和图结构，节点terrain通道对最终动作影响较弱。主要原因是actor只能直接看到目标节点风险，而reward惩罚的是整条路径风险。

## 4. 与2026年Terrain-aware Graph DRL论文的对比

| 项目 | 论文方法 | 当前项目 |
|---|---|---|
| 地形前端 | LRAE traversability | LRAE `/plane_OccMap` |
| 图采样 | 平坦区4 m、复杂区2 m非均匀采样 | 固定2 m格点 |
| 图稳定机制 | 到达区域后冻结 | 固定坐标格点和稳定node ID |
| 节点特征 | 位置、terrain与frontier融合utility、visited | 位置、frontier utility、visited、node risk |
| 边特征 | 主要表达连接关系 | distance、mean/max risk、unknown ratio、safe |
| 动作 | 选择当前节点的一个邻接节点 | 选择任意safe可达探索目标 |
| 路径形成 | 连续选择邻接节点 | PPO选目标，Dijkstra生成中间路径 |
| 学习算法 | 离散SAC、双Q网络、Replay Buffer | PPO、on-policy rollout |
| 图encoder | 6层 | 3层 |
| 最大决策步数 | 128 | 16个宏动作 |
| 训练 | 300回合，约21小时，随机出生点 | 147回合，1510条transition，固定出生点 |
| 主要指标 | 探索时间、路径长度 | 面积、路径、reward、terrain cost |

两者都是高层目标选择系统，都需要传统底层路径规划和控制，并非传感器到电机的端到端控制。

## 5. 论文结果摘要

论文在三个未参与训练的不平地形中，相对LRAE取得：

- 探索时间减少约7.9%～11.6%；
- 路径长度减少约10.5%～12.9%；
- 每个场景进行10组配对实验；
- 在平坦场景中与LSDRL接近，但略低于LSDRL；
- 真实机器人完成三个不平地形探索演示，但没有同平台定量baseline。

论文明确指出其当前限制：图的边没有显式编码节点间路径的地形代价和风险，路径过渡难度主要由底层规划和执行反馈间接处理。

## 6. 当前项目的机会与主要问题

当前系统已经拥有论文缺少的路径级证据：

```text
path_distance
path_mean_risk
path_max_risk
path_integrated_risk
```

但PPO-v1没有直接使用这些特征。因此当前最明确的问题不是训练量不足，而是策略输入与reward之间存在信息错位：

```text
actor看到目标节点风险
reward惩罚整条路径风险
```

## 7. 建议的PPO-v2最小方案

保持以下部分不变：

- LRAE地形前端；
- 固定Terrain Graph；
- Frontier、visited和action mask；
- Dijkstra与Execution Manager；
- Local Planner；
- PPO算法、reward和episode定义。

只为每个候选动作增加路径描述：

```text
[normalized_path_distance,
 path_mean_risk,
 path_max_risk,
 normalized_path_integrated_risk]
```

用一个小型MLP编码路径特征，再与候选节点embedding融合后计算pointer logits。PPO-v1代码、checkpoint和实验产物保持不变，v2使用独立文件与目录。

建议比较：

- Full-v2：策略看到节点和路径terrain信息；
- NoTerrain-v2：保持相同action mask，但向策略隐藏节点及路径terrain信息；
- Greedy-Terrain；
- Legal Random。

## 8. 最近实验顺序

1. 实现PPO-v2候选路径特征编码；
2. 完成shape、mask、candidate对齐和checkpoint单元测试；
3. 完成固定图小样本过拟合，确认交换路径风险会改变动作排序；
4. 在Scene 1收集300～500条真实transition进行短资格训练；
5. 冻结checkpoint，进行Full-v2、v1和Random短评估；
6. 若terrain敏感性提高且路径效率不退化，再进入约1500条transition正式训练；
7. 正式训练通过后，再补NoTerrain-v2、Greedy和跨场景实验。

## 9. 暂时不做

为避免同时改变过多变量，当前暂不：

- 重写为论文的非均匀图；
- 将PPO替换为离散SAC；
- 将动作改成只选择邻接节点；
- 同时修改网络、reward和episode；
- 直接启动300回合、多seed、多场景长训练；
- 立即复现论文全部六项消融；
- 进入真实机器人实验。

## 10. 当前结论

当前系统已经完成从地形感知、图构建、高层决策到真实Gazebo执行的完整闭环。PPO-v1能够学习出优于Legal Random的路径效率策略，但尚未有效利用terrain输入，也没有表现出更低的单位路径地形风险。

当前最优先、改动最小的任务是PPO-v2候选路径特征编码与短资格实验，而不是推翻现有闭环或完整复刻论文系统。
