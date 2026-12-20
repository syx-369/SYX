# 第一轮：全局目标引导与动态子目标的真实导航图

本轮保留原始过程，作为截图来源和运行记录。用户观察到重复绕行后，已要求另跑第二轮；本目录不被第二轮覆盖。

- [中文高清图](global_goal_dynamic_subgoals.png) / [SVG](global_goal_dynamic_subgoals.svg)：使用本轮第 6 个子目标期间的真实在线地图、决策和轨迹绘制。
- [实时 RViz 截图](rviz_dynamic_subgoal_live.png)：截图时包含第 7 次决策。
- [起步—途中—结束三阶段图](dynamic_subgoals_three_stages.png)。
- [结束时 RViz 截图](rviz_navigation_final.png)。
- [Gazebo 场景截图](gazebo_navigation_live.png)。
- [图片来源记录](figure_evidence.json)及 `snapshots/`：每个时间点独立保存原始栅格、已观测图节点、机器人位置、历史子目标和实际轨迹。

场景一，起点世界坐标 `(-14,-14)`，全局目标 `(12,12)`，种子 7601。使用冻结 PPO-v3.1 权重，运行入口为 `goal_ppo_v3`，`map_fusion=cross`；关闭终点改选规则。全局目标以相对坐标进入策略节点特征。截图脚本只读观测和执行状态、发布显示标记，不修改策略或控制命令。

本轮完整运行后到达：19 次决策，策略记录路径约 86.70 m、回合仿真时间约 386.88 s；独立 Gazebo 监视器确认到达，结束误差约 0.92 m。过程中有明显重复和绕行，不能以该图宣称路径最优或效率改善。GUI 回合仅用于演示，不作为正式基线统计。

原始回合：`LRAE/terrain_graph/artifacts/paper_goal_subgoal_scene1_20261029_run1/`。策略身份见 `policy_start.json`，到达见 `known_goal_result.json`，决策见 `goal_decisions.jsonl`，训练样本格式的冻结记录见 `rollout.jsonl`；本轮没有训练更新。

图中粉色星标表示固定全局目标，橙色编号表示真实选择的子目标，青色线表示已执行轨迹，黄色线表示执行器当前图路径。粉色虚线仅画出机器人到终点的几何方向，**不是穿越未知区域的可执行规划路径**。子目标编号表示被选中，不表示机器人严格经过每个点中心。
