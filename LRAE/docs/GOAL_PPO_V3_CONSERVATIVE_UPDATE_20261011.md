# Goal-PPO-v3 保守更新与冻结评估（2026-10-11）

## 一句话结论

原 v3 PPO 更新使策略在两个测试种子上由“到达终点”变为“超时未到达”；改为独立的保守更新后，累计 71 条真实 transition 的短训没有重现这种崩溃，训练后冻结模型在两个种子上均到达终点。**这不是论文正式成功率，也不能证明保守更新优于更新前模型或降低了实际地形风险。**

## 任务与证据边界

任务是 Scene 1 未知环境中的已知目标导航：出生点 `(-14,-14)`，终点 `(12,12)`，直线距离约 36.77 m，到达半径 1.5 m，仿真时限 850 s。冻结评估关闭 GUI，用相同任务配置、场景、出生点、终点、底层执行器与确定性 `argmax` 选点。训练阶段依然从 PPO 类别分布采样，不是改成随机评估。

所有回合的 `formal_eligible=false`，任务配置仍标记 `PROVISIONAL_TARGET_GEOMETRY_AUDIT`。两种子只用于工程诊断，不代表跨场景泛化或论文统计结论。训练回合与冻结评估分开统计。

## 原始更新为何被停止

原更新用 35 条哈希一致的 on-policy transition（31 条多候选决策）执行 20 次优化；`approx_kl=0.839272`、裁剪比例 `0.65625`。独立重放复现了这两个异常值。在 12 个固定探针状态上，更新前策略的平均归一化熵为 `0.39385`，更新后为 `0.99934`，最高候选概率由约 `0.561` 降至 `0.039`。critic 项对共享网络的梯度远大于 actor 项，是值得警惕的原因线索，但不能据此单独证明因果。

原更新前后冻结评估：seed 6101 更新前到达（46.51 m，7 次决策），原更新后超时（164.52 m，13 次决策）；该更新后回合启用了 GUI，存在显示模式差异。seed 6102 两者均无 GUI：更新前到达（44.53 m，7 次决策），原更新后超时（169.81 m，18 次决策）。详细的原始诊断见 `GOAL_PPO_V3_PREPOST_DIAGNOSTIC.md`；该文件是较早时间点快照，其中“6102/6103 正在运行”已过时，6103 实际未运行。

## 独立保守训练线

保留 v1/v2/v3 原 checkpoint 和实验目录，另建 `terrain_graph/artifacts/ppo_v3/safe_continuation_seed4777_20261011/`。显式 `--update-profile conservative` 设置学习率 `1e-4`、1 个 PPO epoch、mini-batch 16、`value_coef=0.02`；每次更新前后在同批 rollout 状态上检查：近似 KL ≤ 0.03、裁剪比例 ≤ 0.2、最终完整动作分布 KL ≤ 0.05。任何门限失败时不保存新权重。

第一份保守候选利用原来的 35 条 on-policy rollout 从初始权重独立更新，并核对来源、模型哈希和 optimizer 状态后提升到新训练线。随后在 Gazebo 新收集 episode006–009：36 条 transition，其中 32 条为多候选决策；累计 71 条 transition、63 条多候选决策、2 次 rollout 更新。新采样的四个训练回合均到达，但**训练回合不算冻结评估**。第二次更新的近似 KL 为 `0.000691`、裁剪比例 `0`、同状态最终分布 KL 为 `0.004211`，通过门禁。critic 解释方差仅 `0.0308`，价值学习仍弱，不适合直接延长为正式训练。

## 冻结模型的同任务结果

| 模型 | seed 6101 | seed 6102 | 解释 |
| --- | --- | --- | --- |
| 更新前 v3 | 到达；46.51 m；7 次决策 | 到达；44.53 m；7 次决策 | 基准线 |
| 原始大幅更新后 | 超时；164.52 m；13 次决策 | 超时；169.81 m；18 次决策 | seed 6101 开 GUI，seed 6102 关 GUI；出现明显回摆 |
| 第一次保守更新后 | 到达；39.44 m；7 次决策 | 首次冷启动 `NO_CANDIDATE_TIMEOUT`、0 决策；独立重试到达，43.53 m、10 次决策 | 冷启动失败须计入端到端失败，不能用重试覆盖 |
| 第二次保守更新后 | 到达；53.12 m；10 次决策 | 到达；40.73 m；7 次决策 | 冻结无 GUI；与更新前相比一长一短 |

第一次保守更新的 seed 6102 首次失败发生在产生候选点之前，并非 PPO 选错点；它仍是系统级失败。第二次保守更新的两个回合都出现了候选点并到达，但样本量不足以确认冷启动问题已修复。当前训练后模型的同种子路径长度总和为 `93.84 m`，更新前为 `91.04 m`，因此不能宣称路径更短。

`goal_cycles.csv` 中的 `initial_path_risk × actual_travel_distance` 只能构成选中目标路径风险的诊断代理，不是机器人实际足迹的地形暴露量。该代理在第二次保守更新的 seed 6101、6102 分别约为 `10.31`、`8.15`；更新前分别约为 `11.22`、`8.44`。这个数字没有处理段内重规划、风险地图更新与局部轨迹偏离，不能当作“已证明更安全”的结论。

## 复现位置与下一步门禁

- 训练脚本：`terrain_graph/scripts/train_known_goal_ppo_v3.py`，保守配置必须显式指定 `--update-profile conservative`；原默认配置不变。
- 离线重放：`terrain_graph/scripts/probe_goal_ppo_v3_update.py`，结果在 `terrain_graph/artifacts/ppo_v3/offline_update_diagnostic_full_20261011/summary.json`。
- 保守 checkpoint 来源与提升记录：`terrain_graph/scripts/promote_goal_ppo_v3_safe_candidate.py`、`terrain_graph/artifacts/ppo_v3/safe_continuation_seed4777_20261011/promotion.json`。
- 新短训进度与 checkpoint：`terrain_graph/artifacts/ppo_v3/safe_continuation_seed4777_20261011/progress.json`、`checkpoints/latest.pt`。
- 训练后冻结评估：`terrain_graph/artifacts/ppo_v3/safe_after_update2_seed6101_20261011/` 与 `safe_after_update2_seed6102_20261011/`，各目录的 `run_metadata.json`、`episode_summary.json`、`goal_decisions.jsonl` 为原始证据。

下一步先固定训练后 checkpoint，补更多预先列明的种子并保留所有冷启动失败；同时单独核验目标几何与实际足迹风险指标。只有稳定的到达率、可接受的路径长度和风险口径都成立后，才值得增加训练预算。此时不建议仅因原更新失败就改用随机采样评估，或立刻更换整个算法。
