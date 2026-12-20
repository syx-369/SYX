# Goal-PPO-v3 更新前后诊断（2026-10-11）

## 结论状态

本文件记录**诊断实验**，不是论文正式结果。Scene 1 的终点几何状态仍为 `PROVISIONAL_TARGET_GEOMETRY_AUDIT`；训练回合和可视化回合不能当作冻结模型的多种子成功率。

本文件保留早期诊断快照；后续 seed 6102 配对、保守更新短训及冻结评估已完成，请以同目录的 GOAL_PPO_V3_CONSERVATIVE_UPDATE_20261011.md 为准。seed 6103 实际未运行。

## 已核验事实

- 训练动作由 `Categorical(logits).sample()` 产生；冻结评估动作由 `argmax(logits)` 产生。两者使用同一个概率网络，但评估不是随机抽点。
- 原始 v3 更新使用 35 条真实且哈希一致的 on-policy transition，其中 31 条具有至少两个合法候选；`4 epoch × minibatch 8` 实际执行 20 次参数优化。原训练记录的 `approx_kl=0.839272`、`clip_fraction=0.65625`、`value_loss=288.095`、更新前梯度范数均值 `172.106`。独立离线重放精确复现前两项。
- 在后来可视化回合的 12 个多候选状态上进行**只读、同状态**推理：更新前模型平均归一化熵 `0.39385`、平均最高候选概率 `0.56062`；更新后分别为 `0.99934`、`0.03909`，12/12 个状态的 argmax 候选改变。该状态集来自更新后模型的轨迹，因此这不是更新前模型的导航表现评估。
- 在首批 8 个多候选训练状态上分项求梯度：policy loss 的全局梯度范数约 `5.63`，已乘 `value_coef=0.5` 的 critic 梯度范数约 `307.31`，熵项梯度约 `0.051`。这支持“critic 梯度明显主导共享参数更新”的怀疑，但不单独证明全部失败原因。

## Scene 1，seed 6101 首组配对

| 冻结 checkpoint | GUI | 到达终点 | 子目标决策 | 路径长度 | 最终终点误差 | 结束原因 |
| --- | --- | --- | ---: | ---: | ---: | --- |
| 更新前 `pretrained_init.pt` | 关 | 是 | 7 | 46.51 m | 1.00 m | `GOAL_REACHED` |
| 原更新后 `latest.pt` | 开 | 否 | 13 | 164.52 m | 20.81 m | `TIME_LIMIT` |

两个回合使用相同 Scene 1、出生点、终点、seed、任务配置与冻结 v3 模型，均为非训练模式。更新后回合是先前供用户观看的 GUI 回合，因此是否显示 GUI 不一致；这一对只作初步诊断，后续 `6102/6103` 两种模型均关闭 GUI 才能减少该混杂。

证据：`terrain_graph/artifacts/ppo_v3/matched_prepost_seed6101_initial_20261011/` 与 `terrain_graph/artifacts/ppo_v3/visual_scene1_pretrained_seed6101_20261011/` 的 `run_metadata.json`、`episode_summary.json`、`known_goal_result.json`、`policy_start.json`。

## 不重新采集 Gazebo 的保守更新测试

同一初始 checkpoint、同一批 35 条 on-policy rollout、同一组 12 个探针状态；每个候选配置从初始参数重新开始，checkpoint 单独保存。详情见 `terrain_graph/artifacts/ppo_v3/offline_update_diagnostic_full_20261011/summary.json`。

| 配置 | 更新平均 KL | 裁剪比例 | 探针归一化熵 | 探针最高概率 | argmax 改变 |
| --- | ---: | ---: | ---: | ---: | ---: |
| 原始：`lr=3e-4, epoch=4, batch=8, value_coef=0.5` | 0.83927 | 65.63% | 0.99934 | 0.03909 | 12/12 |
| `lr=1e-4, epoch=1, batch=32, value_coef=0.5` | 0.00015 | 0% | 0.42897 | 0.52311 | 0/12 |
| `lr=3e-5, epoch=2, batch=32, value_coef=0.5` | 0.00011 | 0% | 0.41489 | 0.53772 | 0/12 |
| `lr=3e-5, epoch=1, batch=35, value_coef=0.5` | ≈0 | 0% | 0.39922 | 0.55461 | 0/12 |
| `lr=1e-4, epoch=2, batch=16, value_coef=0.01` | 0.00555 | 5.21% | 0.47492 | 0.46644 | 2/12 |
| `lr=1e-4, epoch=1, batch=16, value_coef=0.02` | 0.00087 | 0% | 0.43587 | 0.51065 | 2/12 |

以上只说明更新幅度与输出分布，不说明哪个配置导航更好。现阶段**不把任一离线候选 checkpoint 直接当作论文结果**，也不把随机采样评估当作修复。

## 下一道门禁

完成 `6102/6103` 更新前后同配置冻结配对，先看终点到达率、最终距离、路径长度、选点回摆及底层执行失败。若更新前稳定优于更新后，再隔离出一条“保守更新”训练线，明确记录学习率、epoch、mini-batch、critic 权重和 KL 门禁；新训练线须重新收集与当前参数一致的 on-policy rollout。旧 v3 checkpoint、原训练记录和 v1/v2 产物全部保留。
