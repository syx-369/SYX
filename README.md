[换电脑复现实验](reproduce/README_CN.md)

# SYX 地形导航实验

[小论文初稿](LRAE/paper/TERRAIN_GRAPH_GOAL_NAV_PAPER_DRAFT_CN.md) · [代码索引](LRAE/paper/CODE_INDEX_CN.md) · [RViz 配置索引](LRAE/paper/RVIZ_CONFIG_CN.md) · [场景资源](LRAE/SCENE_ASSETS_CN.md)

| 目录 | 内容 |
|---|---|
| [LRAE](LRAE/) | 论文、地形导航算法、四个世界、模型和小论文可视化 |
| [lrae_ws](lrae_ws/) | catkin 源码入口、roslint、模型及本机 Noetic 控制器和传感器资源 |
| [TRG-planner](TRG-planner/) | [复现说明](TRG-planner/REPRODUCTION.md)、参考算法、Lite3 和 Go1 模型、室内及山地点云、[ROS1 RViz 配置](TRG-planner/pipelines/ros1/rviz/) |
| [trg_ws](trg_ws/) | TRG 的 catkin 工作空间源码入口 |

保留四个项目的相对位置，在 Linux 下使用 Git 或提供的 tar 归档保留符号链接。另附 terrain_sim_ws/ros_overlay、历史冻结记录、模型权重和各轮实验结果。

原始回放与视频在单独的多媒体包中，PTV3 环境单独提供。系统依赖与复现步骤见上方说明。

## 跨电脑完整迁移

完整迁移档案保存在 `migration_data/`，大文件通过 Git LFS 保存。新电脑安装 Git LFS 后执行 `git lfs install`，克隆本仓库并执行 `git lfs pull`。按 `migration_data/README_CN.md` 准备系统依赖后，在该目录执行 `bash restore.sh`。脚本会合并环境分片、校验原始归档并在该目录内恢复一个独立的 SYX 工作区。

迁移包包含场景、机器人模型、97 份权重、历史实验记录、视频、ROS bag 和可迁移的 Python 环境。ROS 与操作系统依赖需要按说明安装。
