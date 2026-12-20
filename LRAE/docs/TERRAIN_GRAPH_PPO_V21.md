# Terrain-Graph-PPO-v2.1 Reward 修正与运行记录

更新时间：2026-09-23（Asia/Shanghai）

## 1. 修改动机

PPO-v2 在探索稳定性、面积增益和 area/path 上优于对照，但真实冻结评估中的
`terrain cost/path` 为 0.3437，高于有效 PPO-v1 的 0.2477 和 Legal Random 的
0.2344。短训练审计发现原 reward 中 terrain 信号被探索奖励和重复 success bonus
淹没，因此不继续 v2 长训练，建立独立 PPO-v2.1。

## 2. v2.1 的最小修改

保持不变：

- Terrain Graph、Frontier、visited 和 action mask；
- terrain-aware A*、Execution Manager 和 Local Planner；
- PPO-v2 图网络、路径 MLP 与融合方式；
- PPO 算法、学习率、GAE、clip、entropy、batch 和 epoch 参数；
- 16 步/300 秒固定 horizon。

只修改：

1. success bonus 从“达到 150 m² 后每步重复 +5”改为“首次跨过 150 m² 时只 +5
   一次”；
2. `w_terrain` 从 0.2 提高到 1.0；
3. reward 尺度改变后，actor/graph encoder 继续继承冻结 v1，critic 使用固定 seed
   重新初始化，避免沿用约 480 的旧 value 尺度。

v2.1 使用独立的环境类、ROS 节点、配置、launch、checkpoint 版本
`Terrain-Graph-PPO-v2.1` 和 artifact 目录。v2 与 v2.1 checkpoint 会互相拒绝加载。

## 3. 离线门禁

以下测试已经通过：

- success bonus 首次跨阈值为 5，下一步仍处于 success 状态但 bonus 为 0；
- 固定 horizon 不因 success proxy 提前终止；
- `w_terrain=1.0` 的 terrain penalty 数值正确；
- PPO-v2 与 PPO-v2.1 checkpoint 双向版本隔离；
- 原 PPO-v1、PPO-v2 测试全部回归通过；
- ROS launch XML 和 Python 编译通过。

## 4. Gazebo 冒烟

目录：

```text
terrain_graph/artifacts/ppo_v21_smoke/scene1/smoke01
```

结果：

- 6 条真实 transition；
- action-mask violation 为 0；
- A* 在策略侧和执行侧均生效；
- ROS 实际参数 `reward/w_terrain=1.0`；
- 6 条 transition 中 success bonus 只出现 1 次，序列为
  `[0, 0, 0, 0, 5, 0]`；
- 无 NaN/Inf，checkpoint 未被 episode 进程修改；
- runner 正常清理全部进程并以 0 退出。

旧 reward critic 在该回合输出约 467～487，而新 reward 的回合总和为 36.5，因此未
将旧 critic 用于正式训练。新的 reward-compatible 初始 checkpoint 在相同真实状态
上的 value 为约 39.6。

## 5. 当前短资格训练

当前已启动新的 Scene 1 短资格训练，目标仍为 400 条已经参与 PPO 更新的真实
transition：

```text
/home/ni/SYX/LRAE/terrain_graph/artifacts/ppo_v21_qualification/scene1_seed4777
```

查看进度：

```bash
watch -n 5 'cat /home/ni/SYX/LRAE/terrain_graph/artifacts/ppo_v21_qualification/scene1_seed4777/progress.json 2>/dev/null; tail -n 8 /home/ni/SYX/LRAE/terrain_graph/artifacts/ppo_v21_qualification/scene1_seed4777/console.log'
```

训练完成后必须重新执行相同资格审计。只有 `terrain cost/path` 趋势改善、风险反事实
敏感性不退化且探索效率不崩溃，才进行 v2.1 的冻结对照评估。

