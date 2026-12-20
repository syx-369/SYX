# PPO-v2.2 修复协议短资格训练运行记录

日期：2026-09-27；最终审计更新：2026-09-28

## 当前状态

Scene 1 的 PPO-v2.2 修复协议短资格训练已完成。下文保留启动及恢复时的原始运行记录；最终结果以文末“完成与审计结论”为准。

- 正式运行目录：
  `terrain_graph/artifacts/ppo_v22_repaired_qualification/scene1_seed4777_400t_run3`
- 目标：训练约 400 条真实 transition；
- 最大回合数：30；
- 单回合上限：100 个决策或 850 秒仿真时间；
- 固定出生点：`(-14, -14, 0.3)`；
- 固定随机种子：4777；
- 策略动作：训练态随机采样，不使用确定性 argmax；
- Gazebo GUI 与 RViz：关闭，以减少训练墙钟时间；
- 初始 checkpoint：PPO-v2.2 初始权重，不覆盖历史 v2.2 训练结果。

启动后的首轮检查已经观察到 2 条有效 transition，均为 `REACHED`，Action Mask
尚无违规。该结果只用于确认工程链路已运行，不能作为训练效果结论。

## 已启用的修复协议

- 全局累计 Frontier/覆盖地图；
- 1.5 m 轨迹邻域重访屏蔽；
- 动态图目标空间重关联；
- 30 秒无目标进展 watchdog；
- Local Planner 无路径后的失败有向首跳屏蔽；
- Terrain A*；
- 全局累计已知面积 reward。

ROS 参数快照位于每个回合目录的 `rosparams.yaml`，策略参数快照位于
`policy_start.json`。

## 查看进度

训练总进度文件会在第一个完整回合结束后生成：

```bash
python3 -m json.tool \
  /home/ni/SYX/LRAE/terrain_graph/artifacts/ppo_v22_repaired_qualification/scene1_seed4777_400t_run3/progress.json
```

首回合尚未结束时，可以直接查看当前 transition 数：

```bash
find /home/ni/SYX/LRAE/terrain_graph/artifacts/ppo_v22_repaired_qualification/scene1_seed4777_400t_run3/train \
  -name transitions.csv -exec wc -l {} +
```

查看主日志：

```bash
tail -n 50 \
  /home/ni/SYX/LRAE/terrain_graph/artifacts/ppo_v22_repaired_qualification/scene1_seed4777_400t_run3/console.log
```

## 无效启动记录

`run1` 和 `run2` 只是在确定后台托管方式时被执行容器终止的无效启动，没有完成
episode，也没有进行 PPO 更新。两个目录都保留了 `INVALID.md`，不得计入训练或论文
统计。正式训练从 `run3` 开始。

## 完成后的门禁

训练结束后需要审计：数值是否有限、Action Mask 违规是否为 0、失败率、
`area/path`、`terrain cost/path`、策略地形反事实敏感性，以及是否仍出现共享失败入口
的重复尝试。通过后再冻结 checkpoint，运行 PPO-v2.2、PPO-v1 和 Legal Random
匹配评估。

## 2026-09-27 20:43 恢复记录

第 8 回合在 18:30 完成并写出完整 summary、19 条 rollout 和 19 行 transition，
但外层训练进程在登记回合前退出，仿真进程一度残留。经核对三类产物、checkpoint
哈希及无 Action Mask 违规后，将该回合登记为 `VALID`；只向该回合残留的
roslaunch 进程组发送 SIGINT，现已确认 ROS/Gazebo 进程全部退出。

续训从最新 checkpoint 恢复模型、optimizer 和随机数状态。checkpoint 已消费回合
1～6；回合 7、8 共 44 条 transition 保持待训练，只会在下一次 rollout 更新时
消费一次。续训脚本新增协议一致性检查，避免恢复时悄悄改写原协议。

第一次用户级服务因缺少 `ROS_DISTRO` 未启动仿真；第二次因缺少
`ROS_HOSTNAME=localhost`，第 9 回合在 ROS 初始化阶段失败。该无效
`train009` 目录保留，重试使用 `train009_retry1`，不覆盖历史数据。
旧退出码与故障记录分别保存为 `exit_code.resume1_failed` 和
`failure.resume1.json`。

当前训练由用户级 systemd 服务托管：

```bash
systemctl --user status lrae-ppo-v22-repaired-run3-resume2.service --no-pager
```

截至本节记录，第 9 回合重试已经进入 `RUNNING` 并产生真实 transition。
总进度为已采集 182 条、已用于 PPO 更新 138 条、rollout 更新 2 次；
第 9 回合结束后总进度文件会再次更新。后台服务会继续执行至 400 条训练数据，
实际完成情况以 `progress.json`、`exit_code` 和服务状态三者共同核对。

## 完成与审计结论（2026-09-28）

正式训练于 2026-09-28 00:22（北京时间）完成，`exit_code=0`：20 个有效回合、421 条真实 transition（其中 401 条为有效决策）、6 次 rollout 更新、224 次优化器更新；Action Mask 违规为 0，且结束后没有残留 ROS/Gazebo 进程。最终 checkpoint 位于 `run3/checkpoints/latest.pt`，所有产物仍保留。

离线审计文件为 `run3/qualification_audit.json`，总门禁为 **未通过**。唯一未通过的单项门禁是 `terrain_cost_per_path_not_worse`：前 10 回合的地形代价/路径长度均值为 0.22172，后 10 回合为 0.25707（约上升 15.9%）。同期面积增益/路径长度从 5.628 降至 5.575，平均失败次数从 3.5 增至 5.0。这些是随机采样训练轨迹的前后比较，不等同于冻结策略的因果对比。最后一次 PPO 更新的 `approx_kl=0.6044`、`clip_fraction=0.6449`，提示更新幅度偏大。

网络确实利用了地形输入，但尚未证明能降低真实闭环风险：在 401 个真实 `K≥2` 状态上，交换候选路径风险导致 40 次动作改变（约 10.0%）；仅将路径风险置零导致 22 次改变（约 5.5%），仅将节点地形风险置零则导致 190 次改变（约 47.4%）。因此路径风险特征有作用，但策略更依赖节点风险；不能把反事实敏感性直接解释成地形性能改善。

由于门禁未通过，暂不启动昂贵的三方法正式匹配评估。下一步先诊断中期 `update_003.pt` 和最终 `update_006.pt`：在相同 Scene 1、相同出生点、相同两枚独立种子（5777、5778）下，各运行一个冻结、确定性闭环回合，并交错运行顺序。记录目录为 `terrain_graph/artifacts/ppo_v22_repaired_checkpoint_pilot/scene1_seed5777_5778`，查看 `progress.json` 和 `summary.json`。这 4 个回合只是 checkpoint 诊断；即使某个 checkpoint 在两个种子上较好，也需要新的独立种子和预先固定的正式协议验证，不能直接写作论文结论。
