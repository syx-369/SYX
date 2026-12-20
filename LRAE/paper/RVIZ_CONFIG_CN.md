# 小论文 RViz 配置索引

[配置目录](../terrain_graph/config/) 中的文件按实验用途选择。

| 实验 | 配置与说明 |
|---|---|
| 场景一自适应密集图 | [上次实际加载的配置](../terrain_graph/config/scene1_adaptive_Astar_preview.rviz)，保存了 2026-12-19 11:33 的相机、图层和透明度。黄色是 A* 预览，青色是原轨迹。 |
| 三维交互回放 | [基础模板](../terrain_graph/config/directional_3d.rviz)。[启动脚本](../terrain_graph/scripts/view_directional_bag.sh#L36) 会按场景和模式重新生成临时配置。要长期更改相机或透明度，需同时检查脚本覆盖的值。 |
| 导航闭环 | [known_goal_live.rviz](../terrain_graph/config/known_goal_live.rviz)，由 [known_goal_closed_loop.launch](../terrain_graph/launch/known_goal_closed_loop.launch#L22) 指定。 |
| 低视角高程展示 | [relief.rviz](../terrain_graph/config/relief.rviz)，供 [渲染脚本](../terrain_graph/scripts/replay_directional_rviz.py) 使用，配合 --relief。 |
| 论文动态子目标及边 | [子目标](../terrain_graph/config/goal_dynamic_subgoal_paper.rviz) · [子目标与边](../terrain_graph/config/goal_dynamic_subgoal_edges.rviz) |
| 地形代价图 | [局部](../terrain_graph/config/terrain_costmap_capture.rviz) · [全场景](../terrain_graph/config/terrain_costmap_fullscene.rviz) |

## 复看场景一

在本机 LRAE 目录执行以下命令。需要原有 terrain_graph/artifacts/nav3d/cloud1 目录中的 navigation.bag、sensors.bag 和 episode 元数据，另需已编译的 ROS 工作空间。命令会启动交互回放，不会训练或录制。

```bash
bash paper/figures/rviz_3d_20261219/replay.sh 1 1 adaptive
```

单独打开 .rviz 文件只能加载显示设置。世界模型、机器人、节点和边来自 [三维场景脚本](../terrain_graph/scripts/terrain_scene_3d.py)，点云和风险栅格来自 [传感器图层](../terrain_graph/scripts/terrain_sensor_layers.py)，由 [ROS 显示节点](../terrain_graph/scripts/live_directional_rviz.py) 发布到 /nav3d 下的话题。场景高程图层可在 Displays 中勾选。
