# 第二轮：全局目标引导的动态子目标决策图

本目录来自 2026-10-29 新运行的完整 Gazebo 导航回合。保留第一轮，第二轮使用新种子 7602；起终点、场景、冻结权重、PPO 与底层控制参数相同。

## 可直接使用的图片

- [中文高清单图](global_goal_dynamic_subgoals.png) / [SVG](global_goal_dynamic_subgoals.svg)：固定全局目标、历次子目标、机器人、已执行轨迹和当前图路径。选取约 149 秒、第 6 个子目标的真实时刻。
- [起步—途中更新—到达三阶段合图](dynamic_subgoals_three_stages.png) / [SVG](dynamic_subgoals_three_stages.svg)：一张图体现观测和子目标随时间变化，更适合解释“动态决策”。
- [实时 RViz 截图](rviz_dynamic_subgoal_live.png)。
- [后期 RViz 截图](rviz_dynamic_subgoal_live_later.png)：完整回合结束后的实际画面。
- [结束画面备份](rviz_navigation_final.png)。
- [图片证据说明](figure_evidence.json)与 `snapshots/`：地图、节点、机器人位置、历史决策和时刻信息均有原始记录。

## 本轮结果

场景一，出生点世界坐标 `(-14,-14)`，终点 `(12,12)`，初始直线距离约 36.77 m；目标到达半径 1.5 m，并连续停留 2 s。任务运行时不加载先验全场地图。

使用 `goal_ppo_v3`、`map_fusion=cross`、冻结的 v3.1 checkpoint。终点改选规则关闭，没有训练更新；8 条决策的模式均为 `goal_conditioned_ppo`，8 条 rollout 与决策逐项对齐，action-mask 违规为 0。全局终点相对坐标作为节点特征进入策略；图中示意线不参与计算动作。

| 项目 | 第一轮 seed 7601 | 第二轮 seed 7602 |
| --- | ---: | ---: |
| 到达终点 | 是 | 是 |
| 高层决策数 | 19 | 8 |
| 策略记录实际路径 / m | 86.70 | 47.38 |
| 策略回合仿真时长 / s | 386.88 | 219.83 |
| 子目标失败计数 | 1 | 0 |
| 独立终点监视器末次误差 / m | 0.92 | 0.91 |

第二轮确实减少了第一轮的大量往返，但仍有局部回绕，不是最短路径。两轮的任务 SHA256 与策略参数哈希一致；本表是两个可视化回合的描述，**不代表修改算法后获得的性能提升**，也不能用较好的一轮替代正式多回合统计。

策略里程来自 `episode_summary.json`；独立 Gazebo 监视器第二轮记录为约 47.50 m，采样、坐标与终止时刻不同造成小幅差异。正式统计应统一来源。

## 图例和来源

粉色星标为全局目标，橙色编号为真实选中子目标，蓝色三角为机器人，青色为实际轨迹，黄色为执行器当时保存的图路径；粉色虚线表示机器人到终点的几何方向，仅用于说明，不是穿越未知区域的规划路径。子目标编号代表选中顺序，不表示机器人经过每一个点的精确中心。

底图只使用当时在线累计观测的 `/terrain_graph/global_known_map`，灰色保留为未知，背景风险颜色以固定规则淡化以突出轨迹；没有用全场模型填充未知区域。全程轨迹取自独立监视器 CSV，使用同一回合的坐标校准转回 map 系，绘制每个时刻时仅截取该时刻之前的记录。独立监视器真值仅用于结果核验和绘图，未输入 PPO 或控制器。早期截图节点启动晚于第一条决策，高清图通过独立监视器日志恢复完整实际轨迹；原始截图保留原样。

建议图注：**全局目标引导的动态子目标决策可视化。机器人在在线观测地图上依次选择子目标并执行，在地图更新后重新决策；固定全局目标以星标表示。编号圆点、实线和虚线分别表示所选子目标、实际/图规划路径与目标几何方向。三个时间截面来自同一完整到达回合。**

原始回合：`LRAE/terrain_graph/artifacts/paper_goal_subgoal_scene1_20261029_run2/`。策略身份与权重哈希见 `policy_start.json`，到达真值见 `known_goal_result.json`，实际决策见 `goal_decisions.jsonl`，冻结 rollout 见 `rollout.jsonl`。

图形脚本：`terrain_graph/scripts/visualize_goal_subgoal_decisions.py`；RViz 配置：`terrain_graph/config/goal_dynamic_subgoal_paper.rviz`。显示脚本只读消息、日志和执行路径 ID，不修改导航策略或目标。
