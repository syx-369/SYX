# SYX 地形导航实验

[小论文初稿](LRAE/paper/TERRAIN_GRAPH_GOAL_NAV_PAPER_DRAFT_CN.md) · [代码索引](LRAE/paper/CODE_INDEX_CN.md) · [RViz 配置索引](LRAE/paper/RVIZ_CONFIG_CN.md) · [场景资源](LRAE/SCENE_ASSETS_CN.md)

| 目录 | 内容 |
|---|---|
| [LRAE](LRAE/) | 论文、地形导航算法、四个世界、模型和小论文可视化 |
| [lrae_ws](lrae_ws/) | catkin 源码入口、roslint、模型及本机 Noetic 控制器和传感器资源 |
| [TRG-planner](TRG-planner/) | [复现说明](TRG-planner/REPRODUCTION.md)、参考算法、Lite3 和 Go1 模型、室内及山地点云、[ROS1 RViz 配置](TRG-planner/pipelines/ros1/rviz/) |
| [trg_ws](trg_ws/) | TRG 的 catkin 工作空间源码入口 |

保留四个目录的相对位置。在 Linux 下优先使用 Git 克隆以保留工作空间内的相对符号链接。两个工作空间分别构建，使用 ROS Noetic。TRG 的 build_local.sh 和 local_env.sh 在原机使用额外的 terrain_sim_ws/ros_overlay 提供 grid_map_ros 等依赖。此处未收录整个 terrain_sim_ws，新环境需安装对应依赖。lrae_ws/ros_overlay 中的二进制库只适合匹配的本机平台。

不含各子仓库的 .git 历史、build、devel、TRG 的 local 编译输出、训练权重、视频和 rosbag。原始实验记录中包含本机路径，使用时需按实际工作空间核对。
