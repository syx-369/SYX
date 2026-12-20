# 小论文代码索引

按[中文初稿](TERRAIN_GRAPH_GOAL_NAV_PAPER_DRAFT_CN.md)和 2026-11-06 演示配置整理。链接相对于 LRAE/paper。主线是已知终点、未知地图的子目标导航。v3.1 是训练与验证阶段的名称，在线策略参数仍为 `goal_ppo_v3`。

## 先看一次完整回合

- [launch_visual.sh](../terrain_graph/artifacts/video_demo_20261106/launch_visual.sh) 记录了演示参数，使用 [known_goal_scene1_v1.yaml](../terrain_graph/config/known_goal_scene1_v1.yaml)、种子 7602、cross 融合和 [after.pt](../terrain_graph/artifacts/known_goal_v31_guard_hold_qualification_20261013/frozen/after.pt)。权重目录名称含 guard，演示选择的是纯 PPO。脚本固定输出目录，重跑前应换新目录保留原记录。
- [run_known_goal_episode.py](../terrain_graph/scripts/run_known_goal_episode.py) 选择任务、场景和策略，启动仿真并保存回合结果。场景入口为 [benchmark_scene.launch](../terrain_graph/launch/benchmark_scene.launch)。
- 常规启动链为 [known_goal_closed_loop.launch](../terrain_graph/launch/known_goal_closed_loop.launch) → [drl_closed_loop.launch](../terrain_graph/launch/drl_closed_loop.launch) → [informative_graph.launch](../terrain_graph/launch/informative_graph.launch) → [terrain_graph.launch](../terrain_graph/launch/terrain_graph.launch)。场景二另走 [known_goal_closed_loop_scene2_1p5.launch](../terrain_graph/launch/known_goal_closed_loop_scene2_1p5.launch)。

## 第 III.A–C 节　地形感知、图和路径代价

| 环节 | 实现与核对位置 |
| --- | --- |
| 点云前端 | [FitPlane.cpp](../fitplane/src/FitPlane.cpp)、[World.cpp](../fitplane/src/World.cpp) 和 [plane.cpp](../fitplane/src/plane.cpp#L195)。坡度与均方残差组合见 plane.cpp 第 205–208 行，风险地图发布见第 366 行。 |
| 图构建 | [terrain_graph_node.py](../terrain_graph/scripts/terrain_graph_node.py) 调用 [core.py](../terrain_graph/src/terrain_graph/core.py#L103)。从 TerrainGrid.line_statistics 看沿边采样，再看 build_graph 如何生成节点和边。 |
| 消息 | [TerrainGraph.msg](../terrain_graph/msg/TerrainGraph.msg)、[TerrainNode.msg](../terrain_graph/msg/TerrainNode.msg)、[TerrainEdge.msg](../terrain_graph/msg/TerrainEdge.msg)、[GreedyTarget.msg](../terrain_graph/msg/GreedyTarget.msg)。边消息已有距离、均值、峰值、未知比例和安全标记。 |
| 可执行候选 | [informative_graph_node.py](../terrain_graph/scripts/informative_graph_node.py) 和 [frontier.py](../terrain_graph/src/terrain_graph/frontier.py) 处理前沿与安全信息。[goal_ppo.py](../terrain_graph/src/terrain_graph/goal_ppo.py) 增加相对目标特征和终点附近候选，另查 [known_goal_core.py](../terrain_graph/src/terrain_graph/known_goal_core.py)。 |
| 策略侧路径 | [drl_observation.py](../terrain_graph/src/terrain_graph/drl_observation.py#L170) 中的 _edge_search_cost、_astar、_path_details 和 build_observation 决定选点前看到的路径与风险。 |
| 执行侧路径 | [execution_manager.py](../terrain_graph/src/terrain_graph/execution_manager.py#L208) 的 safe_shortest_path 为选中节点重新求路。注意检查两侧搜索模式和权重是否一致。 |

## 第 III.D–F 节　模型、训练与执行

| 环节 | 实现与核对位置 |
| --- | --- |
| 地图输入 | [map_v3.py](../terrain_graph/src/terrain_graph/map_v3.py) 裁剪地图、生成三通道张量。 |
| 模型继承链 | [drl_model.py](../terrain_graph/src/terrain_graph/drl_model.py) → [drl_model_v2.py](../terrain_graph/src/terrain_graph/drl_model_v2.py) → [drl_model_v22.py](../terrain_graph/src/terrain_graph/drl_model_v22.py) → [drl_model_v3.py](../terrain_graph/src/terrain_graph/drl_model_v3.py#L104)。依次涉及图指针策略、路径特征、显式代价先验和地图交叉注意力。地图编码器与遮挡重建也在 v3 文件。 |
| 模型构造 | [goal_ppo_training_v3.py](../terrain_graph/src/terrain_graph/goal_ppo_training_v3.py#L10) 设置节点维度、注意力头数、路径先验权重和训练批次。 |
| 在线策略 | [known_goal_ppo_v3_policy_node.py](../terrain_graph/scripts/known_goal_ppo_v3_policy_node.py) 继承 [known_goal_ppo_policy_node.py](../terrain_graph/scripts/known_goal_ppo_policy_node.py)，后者负责基础观测与交互记录。 |
| 奖励与采样 | [goal_ppo.py](../terrain_graph/src/terrain_graph/goal_ppo.py#L69)、[trajectory_risk.py](../terrain_graph/src/terrain_graph/trajectory_risk.py)、[goal_rollout_finalizer.py](../terrain_graph/src/terrain_graph/goal_rollout_finalizer.py)。区分候选预计风险与实际里程积分。 |
| 参数更新 | [ppo_training_v3.py](../terrain_graph/src/terrain_graph/ppo_training_v3.py) 复用 [ppo_training_v2.py](../terrain_graph/src/terrain_graph/ppo_training_v2.py)、[ppo_training.py](../terrain_graph/src/terrain_graph/ppo_training.py) 和 [ppo_buffer.py](../terrain_graph/src/terrain_graph/ppo_buffer.py) 的配置、损失及优势估计。 |
| 训练入口 | [pretrain_goal_map_v3.py](../terrain_graph/scripts/pretrain_goal_map_v3.py)、[initialize_goal_ppo_v3.py](../terrain_graph/scripts/initialize_goal_ppo_v3.py)、[train_known_goal_ppo_v3.py](../terrain_graph/scripts/train_known_goal_ppo_v3.py)。阶段一参数见 [start_known_goal_v31_formal_stage1_background.sh](../terrain_graph/scripts/start_known_goal_v31_formal_stage1_background.sh)，短训练见 [train_known_goal_ppo_v31_short.py](../terrain_graph/scripts/train_known_goal_ppo_v31_short.py)。 |
| 执行和控制 | [greedy_execution_manager_node.py](../terrain_graph/scripts/greedy_execution_manager_node.py) 调用执行管理器，底层为 [localPlanner.cpp](../local_planner/src/localPlanner.cpp) 与 [pathFollower.cpp](../local_planner/src/pathFollower.cpp)。节点名含 greedy，纯 PPO 同样使用它。 |
| 到达判定 | [known_goal_monitor_node.py](../terrain_graph/scripts/known_goal_monitor_node.py) 负责独立监视，[goal_dwell_hold.py](../terrain_graph/src/terrain_graph/goal_dwell_hold.py) 处理到达邻域停留。 |

## 第 IV 节　对照、验证和制图

- 非学习基线用 [known_goal_policy_node.py](../terrain_graph/scripts/known_goal_policy_node.py) 和 [goal_navigation.py](../terrain_graph/src/terrain_graph/goal_navigation.py)。终点改选组用 [known_goal_ppo_v3_terminal_guard_node.py](../terrain_graph/scripts/known_goal_ppo_v3_terminal_guard_node.py) 和 [goal_terminal_guard.py](../terrain_graph/src/terrain_graph/goal_terminal_guard.py)。另一个路径规则变体为 [goal_path_guard.py](../terrain_graph/src/terrain_graph/goal_path_guard.py)，统计时分组。
- 训练前后对照见 [run_goal_ppo_v3_prepost_matched.py](../terrain_graph/scripts/run_goal_ppo_v3_prepost_matched.py)。阶段一验证见 [run_known_goal_v31_stage1_validation.py](../terrain_graph/scripts/run_known_goal_v31_stage1_validation.py)。表 4 对应 [run_known_goal_v31_terminal_guard_qualification.py](../terrain_graph/scripts/run_known_goal_v31_terminal_guard_qualification.py) 和 [KNOWN_GOAL_V31_TERMINAL_GUARD_QUALIFICATION_20261013.md](../docs/KNOWN_GOAL_V31_TERMINAL_GUARD_QUALIFICATION_20261013.md)。
- 图 3 由 [build_full_scene_costmap_figure.py](../terrain_graph/scripts/build_full_scene_costmap_figure.py) 离线制图。动态子目标图查 [visualize_goal_subgoal_decisions.py](../terrain_graph/scripts/visualize_goal_subgoal_decisions.py) 与 [goal_dynamic_subgoal_paper.rviz](../terrain_graph/config/goal_dynamic_subgoal_paper.rviz)。演示输出样例见 [episode_summary.json](../terrain_graph/artifacts/video_demo_20261106/episode/episode_summary.json) 和 [rosparams.yaml](../terrain_graph/artifacts/video_demo_20261106/episode/rosparams.yaml)。
- 现有测试入口包括 [test_terrain_graph_core.py](../terrain_graph/test/test_terrain_graph_core.py)、[test_execution_manager.py](../terrain_graph/test/test_execution_manager.py)、[test_goal_ppo.py](../terrain_graph/test/test_goal_ppo.py)、[test_ppo_v3.py](../terrain_graph/test/test_ppo_v3.py)、[test_trajectory_risk.py](../terrain_graph/test/test_trajectory_risk.py)、[test_goal_terminal_guard.py](../terrain_graph/test/test_goal_terminal_guard.py)。

## 第 III.C.2–5 节　方向风险与三维导航演示

[方向几何计算](../terrain_graph/src/terrain_graph/directional_risk.py)使用椭圆采样、法向量投影和横坡占比调节风险。参考 [TRG 的连边实现](../../TRG-planner/cpp/trg_planner/core/trg_planner/src/graph/trg.cpp#L164)。[图发布节点](../terrain_graph/scripts/terrain_graph_node.py)在 LRAE_DIRECTION_KAPPA 为正时订阅配准点云，保留 ROS 消息格式，向选点和执行两侧的 A* 传递方向修正后的均值和峰值。纵横坡与原始风险单独记录在 direction_edges.csv。普通启动默认使用标量基线。

- [无界面仿真采集](../terrain_graph/scripts/record_directional_episode.sh) · [固定图 A* 核验](../terrain_graph/scripts/audit_directional_bag.py) · [几何与双侧搜索测试](../terrain_graph/test/test_directional_risk.py)
- [三维场景和机器人](../terrain_graph/scripts/terrain_scene_3d.py) · [点云和风险图](../terrain_graph/scripts/terrain_sensor_layers.py) · [RViz 配置](../terrain_graph/config/directional_3d.rviz)
- [交互回放](../terrain_graph/scripts/view_directional_bag.sh) · [视频导出](../terrain_graph/scripts/render_directional.sh) · [成片、数据和复现说明](figures/rviz_3d_20261219/README.md)

本轮完成方向风险原型和两次演示，未开展 PPO 重训、七组消融、扫掠足迹检查或姿态安全性验证。初稿中的研究方案与本轮实现范围以演示说明中的记录区分。
