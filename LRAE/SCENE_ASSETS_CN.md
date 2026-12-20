# 小论文实验场景与机器人模型

[论文初稿](paper/TERRAIN_GRAPH_GOAL_NAV_PAPER_DRAFT_CN.md) · [代码索引](paper/CODE_INDEX_CN.md) · [四个场景](simworld/worlds) · [模型目录](simworld/models)

此快照来自 LRAE 的本地修改版。场景直接使用仓库内的模型、材质和纹理，无需克隆其他场景仓库或运行旧的稀疏检出脚本。

| 世界文件 | 主要模型 |
|---|---|
| map_scene_1.world | map_yewai 地形、砖墙、砖球、松树 |
| map_scene_2.world | map_xingxing 地形、带孔砖墙、L 形墙、灰墙、松树、橡树、SUV |
| map_scene_3.world | 带孔砖墙、数字标识 1/3/4/6、松树、SUV |
| map_scene_4.world | 公交车、凉亭、灰墙、树、站立和行走的行人模型、SUV |

## 模型来源

- 原项目 [LRAE](https://github.com/NKU-MobFly-Robotics/LRAE) 提供地形和 [Scout 机器人](scout_simulator/scout_description)。
- [OSRF gazebo_models](https://github.com/osrf/gazebo_models/tree/8163eb4b5e7e21985c6591d1c0bfb56468c0093f) 中的 12 个模型目录，保留[许可文件](simworld/models/osrf_models_LICENSE)。
- [LRAE 补充模型](https://github.com/qingchen-bi/Supplementary-Gazebo-Models-for-LRAE/tree/34f832b236b9809b87d72d259b380a5ee7caa31c) 中的 10 个砖墙和砖球模型目录，保留[原说明](simworld/models/supplementary_models_README.md)。该检出版本没有独立的根目录许可文件。
- [Velodyne 描述包](third_party/velodyne_description) 来自本机 ROS Noetic 的 velodyne_description 1.0.13，保留模型和元数据，补充了供 catkin 安装资源的 CMakeLists.txt。Scout V2 使用 HDL-32E。

## 检查资源

使用 Ubuntu 20.04、ROS Noetic 和 Gazebo 11。建议放在工作空间的 src/LRAE 下。其他目录可先设置 LRAE_WS 指向工作空间根目录。在仓库根目录运行以下命令。

```bash
source terrain_graph/scripts/benchmark_env.sh
python3 simworld/tools/audit_scene_assets.py --output-dir /tmp/lrae_scene_check
xacro scout_simulator/scout_description/urdf/scout_v2.xacro > /tmp/lrae_scout.urdf
```

场景三、四引用 Gazebo 11 自带的 gazebo.material。编译和仿真还需要 ROS 系统依赖，包括 roslint、gazebo_ros_control、joint_state_controller、forward_command_controller、velocity_controllers 和 velodyne_gazebo_plugins。ROS 工作空间需编译后才能使用生成的消息和节点。

本快照不含原始视频、rosbag、训练权重、运行日志和编译产物。历史实验脚本和报告中有本机绝对路径，回放与冻结策略评估需要另行准备对应数据并核对路径。
