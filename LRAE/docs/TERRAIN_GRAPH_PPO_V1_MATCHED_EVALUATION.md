# Terrain-Graph-PPO-v1 Scene 1 公平分层评估

## 1. 目的

本实验冻结长训练最终 checkpoint，不再训练或修改 PPO，用新的独立回合比较：

- Terrain-Graph-PPO-v1 deterministic masked argmax；
- Legal Random，即只在同一套 action mask 给出的合法候选中均匀随机选择。

本阶段首先解决旧 `5 vs 5` 结果中冷启动分布不均的问题。旧结果里 PPO 只有 1/5 回合以 `K=0` 结束，而 Random 有 4/5；多数 Random 低分回合在产生多候选策略决策前已经终止，不能全部归因于策略质量。

## 2. 冻结对象

- checkpoint：`terrain_graph/artifacts/ppo_v1_longtrain/scene1_seed4777_long/checkpoints/final.pt`
- checkpoint SHA256：`4c104f914ac9582470a3184b8bfe3bab72220a37b4f0bd6dc623ccfb9fb87540`
- 模型参数 SHA256：`3a5509a1ec37cb1f80f449e971cd5903557373e0f211ead724a6f751728fe267`
- checkpoint update count：`852`
- 评估期间训练更新：`0`

每个 PPO 回合都核对进程内部 `audit_start == audit_end`，整个批次前后还会再次核对 checkpoint 文件 SHA256。

## 3. 预先固定的协议

- 场景：Scene 1；
- 声明出生点：`[-14.0, -14.0, 0.3]`；
- 每回合最多 16 步或 300 秒仿真时间；
- 成功代理阈值：已知面积净增益 150 m²；
- 第一阶段：PPO 与 Legal Random 各 10 回合；
- 奇数 block：`PPO → Random`；
- 偶数 block：`Random → PPO`；
- 每个 run 都完全重启 ROS、Gazebo 与地图前端；
- 不删除、不重试有效的低分、`K=0` 或 `K=1` 回合；基础设施错误则保留现场并停止。

需要明确：这是**运行块匹配评估**，用于平衡执行顺序和时间漂移；它不是 Gazebo 状态快照复放，因此不能声称同一 block 的两个回合具有逐节点完全相同的初始图。

## 4. 三种统计口径

### 4.1 无条件结果

保留全部有效启动，包括动作前 `K=0`。该口径衡量整个探索系统从出生到终止的真实可靠性。

### 4.2 动作前冷启动失败

定义为：

```text
transition 数量为 0，且回合以 K=0 结束
```

这类失败发生在策略实际选择动作之前，单独报告为系统前端就绪指标。

### 4.3 进入多候选决策后的条件结果

定义为回合中至少发生一次 `K>=2` 的真实动作选择。只有该层结果才能直接用于诊断 PPO 与 Random 的策略选择质量。

只有 `K=1` 强制动作、随后 `K=0` 的回合保留在无条件结果中，但不会进入多候选条件比较。

## 5. 扩展规则

第一阶段 10+10 完成后，只依据“有效策略机会是否充足”决定是否扩展，不依据哪一方得分高低挑选结果：

> 若任一方法进入 `K>=2` 的回合少于 5 个，则两种方法都再增加固定 10 回合，扩展为 20+20。

该规则用于避免 Random 再次只有一两条有效决策轨迹，同时避免看到性能结果后单方面补样本。

## 6. 冒烟测试

目录：`terrain_graph/artifacts/ppo_v1_matched_eval/scene1_smoke_20260922_02/`

- 2/2 回合有效；
- checkpoint 与模型哈希冻结核验通过；
- PPO：进入 `K>=2`，16 步，面积增益 562.86 m²，reward 144.55；
- Random：先执行 1 个 `K=1` 强制动作，随后 `K=0`，未进入多候选决策；
- 冒烟结果只验证工程链路，不计入正式统计。

## 7. 正式评估结果

正式目录：`terrain_graph/artifacts/ppo_v1_matched_eval/scene1_finalpt_10x2_20260922/`

实验于 2026-09-22 18:27:55（Asia/Shanghai）完成：

- 20/20 回合有效；
- 10/10 block 完成；
- 退出码为 0；
- checkpoint SHA、模型参数 SHA 和 update count `852` 全程不变；
- PPO 有 8/10 回合进入 `K>=2`，Random 有 9/10；两组都超过预定的 5 回合门槛，因此不触发 20+20 扩展；
- PPO 与 Random 各有 1 次动作前 `K=0`，均保留在无条件结果中；
- 实验结束后无残留 ROS/Gazebo 进程。

### 7.1 无条件结果

| 指标 | PPO，n=10 | Legal Random，n=10 |
|---|---:|---:|
| 平均 reward | **108.53** | 83.17 |
| 平均已知面积净增益 | 409.56 m² | **450.21 m²** |
| 平均路径长度 | **46.41 m** | 61.10 m |
| 平均 terrain cost | **9.90** | 10.48 |
| success proxy | 8/10 | **9/10** |
| 动作前 `K=0` | 1/10 | 1/10 |
| 进入 `K>=2` | 8/10 | 9/10 |

无条件结果衡量整个系统可靠性。PPO 的 reward 更高、路径更短，但面积和成功率低于 Random；其中 PPO 另有一个只执行强制动作、未进入多候选决策的低分回合。

### 7.2 进入 `K>=2` 后的条件结果

| 指标 | PPO，n=8 | Legal Random，n=9 | PPO 相对变化 |
|---|---:|---:|---:|
| 平均 reward | **135.20** | 92.41 | +46.3% |
| 平均已知面积净增益 | **507.25 m²** | 500.25 m² | +1.4% |
| 平均路径长度 | **57.98 m** | 67.89 m | -14.6% |
| 平均 terrain cost | 12.36 | **11.64** | +6.2% |
| success proxy | 8/8 | 9/9 | 相同 |
| 面积/路径 | **8.75 m²/m** | 7.37 m²/m | +18.7% |
| terrain cost/路径 | 0.213 | **0.171** | +24.4% |

PPO 在获得真实多候选决策机会后，主要优势是路径更短和单位路径探索面积更高；净面积只提高 1.4%。但 PPO 的绝对 terrain cost 和单位路径 terrain cost 都更高，这与“地形风险更低”的预期不一致，是后续 terrain 消融和奖励设计必须正面检查的结果。

### 7.3 同一运行块内双方都进入 `K>=2`

共有 7 个 block 满足双方都进入多候选决策。PPO 相对 Random 的平均描述性差值为：

- reward：`+44.03`；
- 面积净增益：`+8.56 m²`；
- 路径长度：`-10.90 m`；
- terrain cost：`+1.16`；
- success proxy：无差异。

这7组仍不是逐状态快照配对，只能作为运行时间块内的描述性证据，不能直接声称统计显著。

## 8. 当前结论

本轮比旧 `5 vs 5` 更公平：两组的动作前 `K=0` 都是 1/10，并且分别获得 8 和 9 个多候选有效回合。结果支持以下有限结论：

1. 当前 PPO 不是随机策略；在进入决策状态后，它能以更短路径取得近似相同、略高的探索面积。
2. PPO 的主要可见收益是路径/探索效率，不是显著扩大最终面积或提高成功率。
3. 当前数据不支持“PPO 降低地形风险”；相反，条件样本中的单位路径 terrain cost 更高。
4. 单 Scene、单训练 seed、10+10 样本仍不足以声称统计显著、跨场景泛化或 terrain feature 的因果贡献。
5. 下一步应做 `PPO-NoTerrain` 消融，并加入 Greedy-Terrain 对照；不应仅凭 reward 差距继续堆训练。

后续离线敏感性审计发现：terrain通道置零后只改变3/115个多候选动作，说明当前actor主要依赖距离/图结构，而不是直接依赖terrain输入。详见 `TERRAIN_FEATURE_SENSITIVITY_AUDIT.md`。

读取最终结果：

```bash
python3 -m json.tool \
  /home/ni/SYX/LRAE/terrain_graph/artifacts/ppo_v1_matched_eval/scene1_finalpt_10x2_20260922/summary.json
```

逐回合明细为 `episodes.csv`。`progress.json` 是逐回合最后快照，字段仍显示 `RUNNING`；最终状态以 `runner.json`、`summary.json` 和 `exit_code=0` 为准。
