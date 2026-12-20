# Terrain-Graph-PPO-v1 地形特征敏感性审计

> 审计时间：2026-09-22  
> 对象：Scene 1 公平评估中 Terrain-PPO 的真实 K≥2 状态  
> 性质：冻结 checkpoint 的离线反事实输入审计，不启动 Gazebo，不训练模型

## 0. 核心结论

本轮审计的结论比较明确：

1. **审计数据与模型复现通过。** 共读取115个真实多候选状态；冻结checkpoint重新推理的最大概率误差为5.28e-6，115/115的argmax动作与在线日志一致，checkpoint文件和模型参数哈希未变化。
2. **当前actor对terrain输入的功能敏感性很弱。** 将所有节点terrain输入置零或替换为状态均值，都只改变3/115个动作，即2.61%；概率分布的平均total variation只有约0.03。
3. **置乱实验得到相同方向。** 对每个状态独立置乱terrain输入32次，共3680次反事实推理；只有212次改变动作，平均翻转率5.76%。115个状态中有28个至少在一次置乱中翻转，但多数状态的动作对terrain排列保持不变。
4. **原策略确实经常选到较短、较低路径风险的候选，但不能把这一现象主要归因于terrain输入。** 策略概率与路径距离的状态内Spearman相关均值为-0.509，明显强于概率与节点风险的+0.084、概率与路径平均风险的-0.194。terrain输入被移除后，选中节点及路径风险的平均变化几乎为零。
5. **当前formulation存在直接的信息错位。** Actor直接看到的是节点terrain_risk，但reward中的terrain cost由 path_mean_risk × travel_distance 计算；path_mean_risk、path_max_risk和path_integrated_risk没有作为actor的直接输入。

因此，目前最准确的判断是：

> 当前PPO主要学到了距离/图结构相关的策略，terrain通道只对少量边界状态产生小幅影响。现有证据不足以把路径风险表现称为terrain feature带来的因果收益。

## 1. 数据和冻结对象

- checkpoint：terrain_graph/artifacts/ppo_v1_longtrain/scene1_seed4777_long/checkpoints/final.pt
- checkpoint SHA256：4c104f914ac9582470a3184b8bfe3bab72220a37b4f0bd6dc623ccfb9fb87540
- 模型参数 SHA256：3a5509a1ec37cb1f80f449e971cd5903557373e0f211ead724a6f751728fe267
- checkpoint update count：852
- 数据来源：正式10+10公平评估中的10个PPO回合
- PPO真实动作状态：127个
- 其中K≥2状态：115个
- 反事实置乱：32次/状态，共3680次
- 训练更新：0

只分析K≥2状态，因为K=1不存在动作选择自由度，无法衡量特征对策略排序的影响。

## 2. 审计完整性

| 检查项 | 结果 |
|---|---:|
| 重新推理状态 | 115 |
| 在线概率最大复现误差 | 5.28e-6 |
| argmax不一致 | 0 |
| checkpoint文件变化 | 否 |
| 模型参数哈希变化 | 否 |
| Gazebo/ROS启动 | 否 |
| optimizer更新 | 0 |

每次反事实只改变node_features中名为terrain_risk的通道，以下内容保持不变：

- 节点坐标、frontier utility和visited；
- 图邻接关系；
- 当前节点；
- 候选集合及action mask；
- 候选的真实node/path风险记录；
- checkpoint和网络参数。

## 3. 原始策略表面上选择了什么

原始PPO选中候选相对同状态候选均值的差异：

| 特征 | 选中值 − 候选均值 |
|---|---:|
| node terrain risk | -0.0675 |
| path mean risk | -0.0681 |
| path max risk | -0.1037 |
| path integrated risk | -1.6248 |
| path distance | -5.0298 m |
| frontier utility | -0.0027 |

从argmax结果看，策略经常选中更短、风险更低的路径。但这只是相关性，不能说明terrain输入造成了这个选择。

状态内Spearman相关进一步显示：

| 相关对象 | 平均Spearman相关 |
|---|---:|
| 策略概率 vs path distance | **-0.509** |
| 策略概率 vs node terrain risk | +0.084 |
| 策略概率 vs path mean risk | -0.194 |
| path distance vs path mean risk | +0.188 |
| node risk vs path mean risk | +0.415 |

最明显的直接策略关系是“距离越短，概率越高”。较短路径在当前数据中又与较低path risk存在一定相关，因此一部分低风险选择可以由距离偏好间接产生。

此外，action mask已经删除node terrain risk大于等于0.8的目标，策略看到的候选本身经过terrain安全过滤。这会降低actor继续依赖terrain通道的必要性，也是解释结果时必须保留的系统因素。

## 4. 反事实敏感性结果

### 4.1 terrain全部置零

| 指标 | 结果 |
|---|---:|
| 动作翻转 | 3/115（2.61%） |
| 平均total variation | 0.0316 |
| 中位total variation | 0.0296 |
| P95 total variation | 0.0558 |
| 平均KL | 0.00388 |
| 选中node risk平均变化 | -0.00089 |
| 选中path mean risk平均变化 | +0.00072 |
| 选中path distance平均变化 | -0.052 m |

### 4.2 terrain替换为状态节点均值

| 指标 | 结果 |
|---|---:|
| 动作翻转 | 3/115（2.61%） |
| 平均total variation | 0.0289 |
| 中位total variation | 0.0284 |
| P95 total variation | 0.0481 |
| 平均KL | 0.00305 |
| 选中node/path risk平均变化 | 接近0 |

均值替换避免把零风险作为特殊分布外输入，结果仍与全零基本一致，因此全零结果不是单纯由输入尺度异常造成的。

### 4.3 状态内随机置乱terrain

| 指标 | 结果 |
|---|---:|
| 反事实推理 | 3680 |
| 动作翻转 | 212/3680（5.76%） |
| 至少一次翻转的状态 | 28/115 |
| 平均total variation | 0.0404 |
| 平均KL | 0.00586 |
| 选中node risk平均变化 | -0.00123 |
| 选中path mean risk平均变化 | +0.00018 |
| 选中path distance平均变化 | -0.047 m |

置乱比全零产生更多翻转，但总体仍很低，而且改变terrain排列后，最终选中候选的真实风险几乎没有系统变化。

## 5. 三个确定性翻转状态

全零和均值替换都只在以下三个状态改变argmax：

- block002_ppo_step10；
- block003_ppo_step09；
- block005_ppo_step13。

这三个状态的候选数分别为41、67和54。翻转发生在大量候选中概率接近的边界排序上，而不是terrain通道系统性地把策略从高风险目标切换到低风险目标。三个状态的path mean risk变化方向也不一致。

## 6. 能证明和不能证明什么

### 能证明

1. 当前checkpoint读取terrain通道后会产生非零概率变化；该输入并非在数学上完全断开。
2. terrain通道对最终argmax的实际影响很小，绝大多数真实状态移除terrain信息后动作不变。
3. 策略对path distance的关系明显强于对node terrain risk的关系。
4. 原始策略选择到低path risk目标，至少有相当部分可由距离、图结构、特征相关性和terrain action mask解释。

### 不能证明

1. 本审计不是重新训练的NoTerrain消融，不能替代正式闭环训练对照。
2. 同一批访问状态上的敏感性不能直接预测NoTerrain策略重新训练后的状态分布。
3. 动作翻转率低不能单独证明terrain特征毫无价值；它仍可能影响少量关键状态。
4. 当前结果不能用于统计显著性或跨场景结论。

## 7. 对下一阶段的影响

原计划是直接投入约12～16小时训练PPO-NoTerrain。根据本审计，若目标是尽快形成有说服力的terrain-aware论文，直接复制v1做长时间NoTerrain训练的优先级应下降，因为v1 actor本身几乎没有直接使用terrain通道。

更合理的下一步是先形成一个小而明确的v2设计：

1. 将path_mean_risk、path_max_risk、path_integrated_risk和path_distance作为候选级输入直接提供给actor；
2. 保持现有Terrain Graph、action mask、Execution Manager和PPO算法不变；
3. 不回写v1，建立独立checkpoint和artifact；
4. 完成离线单元测试和固定图过拟合，确认actor能根据path risk改变排序；
5. 再训练一个Full-v2和一个风险输入置零的NoTerrain-v2，做正式因果消融。

如果时间要求必须先完成v1消融，也可以训练5维网络、terrain通道恒为0的NoTerrain-v1；但预期它与Full-v1的差异可能很小，且即使得到阴性结果，也无法解决actor看不到path risk的问题。

## 8. 产物

- 汇总：terrain_graph/artifacts/terrain_feature_sensitivity/scene1_finalpt_20260922/summary.json
- 每状态结果：terrain_graph/artifacts/terrain_feature_sensitivity/scene1_finalpt_20260922/state_sensitivity.csv
- 3680次置乱明细：terrain_graph/artifacts/terrain_feature_sensitivity/scene1_finalpt_20260922/shuffle_trials.csv
- 冻结协议：terrain_graph/artifacts/terrain_feature_sensitivity/scene1_finalpt_20260922/protocol.json
- 可复现脚本：terrain_graph/scripts/audit_terrain_feature_sensitivity.py
