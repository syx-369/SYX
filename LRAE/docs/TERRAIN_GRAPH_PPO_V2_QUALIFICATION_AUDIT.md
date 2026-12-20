# Terrain-Graph-PPO-v2 短资格训练审计

更新时间：2026-09-23（Asia/Shanghai）

## 1. 审计结论

PPO-v2 的 436 条真实 transition 短训练已经正常完成。网络确实学到了非零的路径
风险依赖，工程链路和 action mask 正常，也没有策略坍缩；但训练后期的
`terrain cost/path` 没有下降，因此 **不允许直接进入 1500 transition 长训练**。

当前 checkpoint 仍具有做冻结小样本匹配评估的价值。三方各 5 回合评估已经启动，
用于判断 PPO-v2、PPO-v1 和 Legal Random 在同一 A* 与底层执行条件下的实际差异。

原始机器可读结果：

```text
terrain_graph/artifacts/ppo_v2_qualification/scene1_seed4777/qualification_audit.json
```

## 2. 训练与数值结果

- 36 个 Gazebo 回合；
- 436 条已参与 PPO 更新的 transition；
- 402 次 K>=2 决策；
- 6 次 rollout update；
- 232 次 optimizer update；
- action-mask violation 为 0；
- 所有更新指标均为有限数，没有 NaN/Inf；
- 路径编码器六次更新的累计参数变化 L2 为 0.4554。

数值上存在一次明显波动：

- 最大 value loss：3349.80（第 5 次更新）；
- 最大更新前梯度范数：9333.09；
- 第 5 次 explained variance：-0.052；
- 第 6 次 value loss 恢复到 43.74；
- 第 6 次 explained variance 恢复到 0.842。

梯度在 optimizer step 前受到既有 `max_grad_norm=1.0` 裁剪，因此没有产生数值崩溃；
但该波动说明 reward/critic 尺度仍不理想。

## 3. 真实状态反事实结果

使用 402 个真实 K>=2 Gazebo 状态，以最终冻结 checkpoint 重新推理：

| 反事实 | 动作翻转 | 翻转率 | 平均概率总变差 |
|---|---:|---:|---:|
| PPO-v2：只交换候选路径风险 | 12/402 | 2.99% | 0.00799 |
| PPO-v1：只交换候选路径风险 | 0/402 | 0% | 0 |
| PPO-v2：所有 terrain 输入置零 | 93/402 | 23.13% | 0.09616 |

因此可以确认：

1. v1 完全看不到路径风险；
2. v2 的路径 MLP 已经进入决策，但路径风险影响仍偏弱；
3. v2 当前较强的 terrain 敏感性中，仍有较大部分来自节点 terrain 特征，而不是整条
   路径特征。

最终策略没有坍缩：

- 平均归一化熵：0.7246；
- 平均最大动作概率：0.2233；
- 最大动作概率超过 0.95 的状态比例：0。

## 4. 回合趋势

比较最早和最晚各 10 个可用回合：

| 指标 | 前 10 回合 | 后 10 回合 | 变化 |
|---|---:|---:|---:|
| reward | 124.85 | 116.97 | -7.88 |
| 已知面积增益 | 516.49 | 490.10 | -26.40 |
| 路径长度 | 62.66 m | 57.98 m | -4.68 m |
| area/path | 8.23 | 20.25 | +12.02 |
| terrain cost | 15.94 | 16.66 | +0.72 |
| terrain cost/path | 0.25385 | 0.28025 | +10.4% |
| 每回合失败数 | 0.6 | 0.1 | -0.5 |

`area/path` 的回合均值容易被短路径回合放大，只能作为辅助指标。可靠的未通过项是
`terrain cost/path` 从 0.25385 上升到 0.28025，超过预设 5% 容忍范围。

## 5. Reward 尺度诊断

436 条 transition 的 reward 累计组成：

| 项目 | 累计值 | 每 transition 平均值 |
|---|---:|---:|
| exploration | +1979.77 | +4.541 |
| success bonus | +1985.00 | +4.553 |
| distance penalty | -94.32 | -0.216 |
| terrain penalty | -103.67 | -0.238 |
| failure penalty | -32.00 | -0.073 |

397/436 条 transition 获得了 `+5` success bonus。原因是 PPO 环境达到 150 m²
success proxy 后不会提前终止，但基础 reward 会在后续每一步重复添加 finish bonus。
这虽然沿用了 v1 公式，却导致：

- success bonus 与 exploration 几乎同量级；
- terrain penalty 只约占两项正奖励之和的 2.6%；
- critic return 接近 500；
- 路径风险优化信号很容易被探索与重复 bonus 淹没。

另外，`path_integrated_risk` 当前除以 40：真实候选的原始均值为 2.65、P95 为
5.62，归一化后均值只有约 0.066、P95 约 0.140。这会进一步降低积分风险通道的
直接幅度，但不是唯一原因，因为 mean/max risk 通道没有同样缩小。

## 6. 执行结果与取消

436 条 transition 的结果：

- `REACHED`：316；
- `CANCELLED`：98；
- `TRUNCATED`：19；
- `FAILED`：3。

主要取消原因：

- target disappeared：72；
- target became visited：13；
- execution-safe path disappeared：13。

前两类是动态图更新中的正常取消，不按执行失败处罚；第三类会被计为执行失败。取消率
较高会增加训练噪声，但并不是本次 terrain 趋势失败的唯一原因。

## 7. 当前冻结匹配评估

评估目录：

```text
/home/ni/SYX/LRAE/terrain_graph/artifacts/ppo_v2_matched_eval/scene1_5x3
```

对照为：

- PPO-v2 Full：5 回合；
- PPO-v1：5 回合；
- Legal Random：5 回合。

三者统一使用：Scene 1、出生点 `[-14,-14,0.3]`、16 步/300 秒、terrain-aware
A*、Execution Manager 和 LRAE Local Planner。PPO-v1 的策略侧和执行侧均已核验
加载 `terrain_astar`，避免用不同搜索算法制造伪差异。

冻结 checkpoint SHA256：

```text
PPO-v2  366d2881a114ffb86328420ab88d8fb596f0d11923113bde9caccd6ad57230bc
PPO-v1  4c104f914ac9582470a3184b8bfe3bab72220a37b4f0bd6dc623ccfb9fb87540
```

查看进度：

```bash
watch -n 5 'cat /home/ni/SYX/LRAE/terrain_graph/artifacts/ppo_v2_matched_eval/scene1_5x3/progress.json 2>/dev/null; tail -n 8 /home/ni/SYX/LRAE/terrain_graph/artifacts/ppo_v2_matched_eval/scene1_5x3/console.log'
```

评估完成后再决定 v2.1。当前首选诊断方向是修正重复 success bonus 的语义，并适当
提高 terrain penalty 的相对尺度；不建议在同一轮同时更换网络结构，否则无法判断
改进来自 reward 还是融合方式。

