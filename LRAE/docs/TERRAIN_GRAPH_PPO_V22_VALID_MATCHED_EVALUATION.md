# Terrain-Graph-PPO-v2.2 有效启动匹配评估报告

日期：2026-09-26

## 1. 结论

本轮已排除“策略首次决策前 Terrain Graph 尚未展开”造成的伪失败，并补齐
PPO-v2.2、PPO-v1、Legal Random 各 5 个有效 Scene 1 回合。

三种方法均达到 5/5 成功，Action Mask 违规均为 0。PPO-v2.2 相比 PPO-v1：

- 平均探索面积提高 4.55%；
- 平均 `area/path` 提高 1.19%；
- 5 个配对 block 的探索面积全部更高；
- 但平均 `terrain cost/path` 高 1.70%，没有证明路径风险更低。

PPO-v2.2 相比 Legal Random 的探索效率更高，但 `terrain cost/path` 高
77.56%。因此当前可以确认 v2.2 有探索效率信号，但不能宣称已实现优于基线的
terrain-aware 安全收益。

## 2. 启动无效判定

只有同时满足以下条件，回合才记为基础设施启动无效并自动重试：

1. `finish_reason == NO_CANDIDATE_TIMEOUT`；
2. `episode_steps == 0`；
3. `transitions == 0`；
4. `decision_transition_count == 0`；
5. 出现一次 `K=0`；
6. Terrain Graph 最大节点数小于 3。

首次有效决策以后发生的 `K=0` 不会被删除，仍然计为策略真实失败。原始启动
无效目录也不会被覆盖，重试写入独立目录。

实现位置：

- `terrain_graph/scripts/run_ppo_v2_matched_evaluation.py`
- `terrain_graph/test/test_ppo_v2_matched_evaluation.py`

## 3. Gazebo 启动冒烟

产物目录：

`terrain_graph/artifacts/ppo_v22_coldstart_smoke/scene1_5x_seed8701_settle2_validity_gate`

结果：

| 项目 | 结果 |
|---|---:|
| 有效启动 | 5/5 |
| 首目标到达 | 5/5 |
| 瞬时无路径失败 | 0 |
| Action Mask违规 | 0 |
| 最大图节点数 | 16～21 |

其中 3 次出现非致命 spawn warning，但控制器正常就绪、图正常扩展、机器人完成
首个目标并产生有效 transition，不影响本门禁结论。

## 4. 5×3有效匹配结果

产物目录：

`terrain_graph/artifacts/ppo_v22_matched_eval/scene1_5x3_valid_startup_refill`

本轮复用上一轮 13 个非启动异常回合，只重跑两个决策前 `K=0` 的 v2.2 回合。
两个补跑回合均完成 16 步并成功。冻结 checkpoint 哈希保持不变。

| 指标 | PPO-v2.2 | PPO-v1 | Legal Random |
|---|---:|---:|---:|
| 有效回合 | 5 | 5 | 5 |
| 成功率 | 100% | 100% | 100% |
| 平均已知面积增益（m²） | **540.774** | 517.230 | 514.890 |
| 平均路径长度（m） | 65.810 | **63.944** | 69.396 |
| 平均 area/path | **8.198** | 8.101 | 7.420 |
| 平均 terrain cost | 13.737 | 13.157 | **8.189** |
| 平均 terrain cost/path | 0.20927 | 0.20577 | **0.11786** |
| Action Mask违规 | 0 | 0 | 0 |

原始 reward 不做横向优劣判断，因为 v1 与 v2.2 的 terrain reward 权重不同。

### 4.1 v2.2相对v1

| 指标 | 相对变化 |
|---|---:|
| 已知面积增益 | +4.55% |
| 路径长度 | +2.92% |
| area/path | +1.19% |
| terrain cost | +4.41% |
| terrain cost/path | +1.70% |

逐 block 比较：

- 面积增益：v2.2 为 5/5 更高；
- area/path：v2.2 为 4/5 更高；
- terrain cost/path：v2.2 仅 3/5 更低，且均值略高。

### 4.2 v2.2相对Legal Random

| 指标 | 相对变化 |
|---|---:|
| 已知面积增益 | +5.03% |
| 路径长度 | -5.17% |
| area/path | +10.48% |
| terrain cost/path | +77.56% |

v2.2具有更高探索效率，但当前路径风险明显高于Random，不能忽略这一结果。

## 5. 路径风险是否测错

对保存的 rollout 与实际 transition 逐条对齐后，候选路径的
`path_mean_risk` 与实际执行得到的 `terrain_cost/path` 完全一致，相关系数为
1.0。`path_integrated_risk` 与实际总 terrain cost 的相关系数在三种策略上为
0.90～0.96。

因此当前问题不是风险观测失真，而是 learned pointer logits 仍然压过了强度仅
0.25 的显式路径代价。

## 6. 路径代价强度离线扫描

使用 173 个真实 `K>=2` 决策状态进行固定状态反事实，不改变 checkpoint 权重。
完整结果：

`terrain_graph/artifacts/ppo_v22_matched_eval/scene1_5x3_valid_startup_refill/path_strength_sensitivity_wide.json`

在来自 v2.2 轨迹的 63 个状态上：

| strength | 相对0.25动作变化率 | 被选路径平均风险 | 被选路径平均距离 |
|---:|---:|---:|---:|
| 0.25 | 0.0% | 0.20796 | 7.266 |
| 0.50 | 3.17% | 0.20088 | 7.490 |
| 1.00 | 7.94% | 0.19387 | 7.458 |
| 2.00 | 15.87% | 0.18316 | 7.806 |
| 4.00 | 30.16% | 0.16518 | 7.911 |
| 8.00 | 38.10% | 0.16011 | 7.862 |

0.5和1.0对实际动作影响很小；2.0开始产生可见变化；4.0把预测平均路径风险降低
约20.6%，距离增加约8.9%，是下一轮最值得做Gazebo短A/B的候选。该离线结果
不包含动作改变后的轨迹分布变化，不能替代闭环实验。

## 7. 工程与离线门禁

- 新增启动有效性4项测试，全部通过；
- v2.2完整离线门禁通过；
- 1000次Action Mask采样无非法动作；
- 变长候选 `K=1/2/5` 对齐通过；
- v1 checkpoint隔离通过；
- 固定图过拟合与路径风险交换排序通过；
- 实验结束后无残留ROS/Gazebo进程。

## 8. 下一步

不建议立即长训练，也不建议此时切换Large-scale DRL。最快的下一步是：

1. 保持当前checkpoint冻结；
2. 增加仅用于评估的显式 `path_cost_strength` override，不修改v2.2原始配置；
3. 在Scene 1分别测试 strength=2.0和4.0，每档先跑3个回合；
4. 与本报告中的0.25结果比较terrain cost/path和area/path；
5. 若4.0能稳定降低风险且效率下降可控，再固定为候选v2.3并进入Scene 2、4；
6. 若增强后仍不优于Random，则停止调强度，检查训练目标与候选分布，而不是继续堆训练步数。

本轮5回合仍属于资格比较，不构成最终统计显著性结论。最终论文结果至少需要
多场景、多seed和更大的重复次数。
