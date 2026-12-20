# PPO-v2.2 修复协议并行匹配资格评估

日期：2026-09-28。本文记录新种子资格评估的预先固定协议和启动状态；最终结论以运行目录中的 `summary.json`、各回合证据及完成后的复核为准。

## 为什么并行

此前 4 个冻结试验回合各约 18.6～18.8 分钟，单回合仿真 850 秒，Gazebo 实时倍率约 0.78。瓶颈主要在 Gazebo/ROS 闭环和传感器转换，不在 PPO 的小批量网络前向或优化。RTX 3090 存在，但仅把策略搬到 GPU 不会使仿真等待消失。

并行冒烟将两个 Scene 1 短回合分别放在独立 ROS master 端口 11321/11322、Gazebo master 端口 11351/11352。两个回合都有效，均无 Action Mask 违规；各运行 60 秒仿真约花 80 秒回合墙钟，未观察到明显单回合降速，结束后端口均释放。另对 PPO-v1 修复版长时启动和 Legal Random 分别进行了短回合冒烟，均有效。以上短测不计入正式统计，也不能保证 15 个长回合必然线性提速。

## 固定协议

- 场景：Scene 1；出生点 `(-14, -14, 0.3)`；新种子 6777～6781。
- 方法：冻结 PPO-v2.2 `update_003.pt`、冻结 PPO-v1 `final.pt`、Legal Random；各 5 回合。`update_003` 是此前两个种子试验筛出的候选，这一批新种子不能再用来重新挑选 checkpoint。
- 每回合上限：100 次目标决策或 850 秒仿真；首次观测稳定等待 2 秒；候选等待 20 秒；墙钟保护上限 1500 秒。
- 共享前端和执行：全局 Frontier/覆盖地图、1.5 m 轨迹重访屏蔽、失败首跳屏蔽、30 秒进展 watchdog、Terrain A*、Execution Manager、Local Planner；Gazebo GUI/RViz 关闭。
- 两个 worker 各用独立 ROS/Gazebo 端口，回合目录独立；checkpoint 复制冻结并核对 SHA-256。
- 仅将首次决策前、零 transition 且图节点数小于 3 的 `NO_CANDIDATE_TIMEOUT` 判为基础设施冷启动无效并重试；已有决策后的 K=0 不得删除。
- 主要比较：已知面积增益、路径长度、`area/path`、`terrain cost/path`、失败次数、候选 K 分布和 Action Mask 违规。`success` 只是已知面积代理阈值，不代表完整场景覆盖。PPO-v1 与 v2.2 的 reward 语义不同，因此不直接比较总 reward。

PPO-v1 新启动文件为 `terrain_graph/launch/ppo_closed_loop_v1_repaired_long_horizon.launch`；其共享前端、规划、执行、观测、基础奖励和回合参数已与 v2.2 修复版短测 `rosparams.yaml` 逐项核对一致。模型网络仍为原 PPO-v1，不改其 checkpoint。

## 运行和查看

调度脚本：`terrain_graph/scripts/run_ppo_v22_repaired_matched_parallel.py`。

输出目录：`terrain_graph/artifacts/ppo_v22_repaired_parallel_eval/scene1_seeds6777_6781`。

用户级服务：`lrae-ppo-v22-repaired-parallel-eval.service`，于 2026-09-28 15:42（北京时间）启动。可查看：

```bash
systemctl --user status lrae-ppo-v22-repaired-parallel-eval.service --no-pager
python3 -m json.tool /home/ni/SYX/LRAE/terrain_graph/artifacts/ppo_v22_repaired_parallel_eval/scene1_seeds6777_6781/progress.json
```

`progress.json` 在首个完整回合结束后生成；最终产物为 `summary.json`。这一批 5 种子的比较属于资格证据，不应单独宣称统计显著性或跨场景泛化。

## 完成与结果复核（2026-09-28 19:28）

15/15 个回合已于 18:06（北京时间）完成；全部 `VALID`，服务退出码 0，checkpoint 保持冻结，Action Mask 违规总数为 0，未发现残留 ROS/Gazebo 进程或端口。自 15:42 启动到完成约 2 小时 24 分钟，低于按 15 个串行回合估算的约 4.7 小时。14 回合以 `HORIZON` 结束，1 回合以 `NO_CANDIDATE_TIMEOUT` 结束；后者保留为 Legal Random 的真实评估失败，不能按启动异常删掉。

| 方法 | 平均 area/path | 平均 terrain cost/path | 平均失败次数 | 平均已知面积增益（m²） |
|---|---:|---:|---:|---:|
| PPO-v2.2 `update_003` | 5.4584 | 0.2061 | 3.6 | 896.17 |
| PPO-v1 `final` | 5.6329 | 0.2404 | 4.8 | 935.46 |
| Legal Random | 4.6608 | 0.1956 | 5.6 | 671.76 |

配对看，v2.2 的 `area/path` 仅在 1/5 个种子高于 v1；`terrain cost/path` 在 4/5 个种子低于 v1，但只在 2/5 个种子低于 Random。种子 6778 的 v2.2 回合出现 10 次失败，`terrain cost/path=0.2937`，是必须进一步诊断的反例。因此目前只能说 v2.2 在此协议下呈现相对 v1 的**风险—效率折中迹象**，不能声称同时优于 v1 或比 Random 更安全。5 个 Scene 1 种子仍不足以证明跨场景泛化或统计显著性。

完整逐回合数据位于 `terrain_graph/artifacts/ppo_v22_repaired_parallel_eval/scene1_seeds6777_6781/summary.json`，所有运行目录和 ROS 参数快照保留。下一步先诊断 6778 失败的行动/规划原因，并检查地形风险度量与训练 reward 是否一致；在明确问题前，不建议继续盲目加长 PPO 训练。
