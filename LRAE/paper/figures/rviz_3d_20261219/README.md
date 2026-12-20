# Scout 三维地形导航 · RViz 录像

[场景一 · 冻结 PPO](scene1_scout_ppo.mp4)　[场景二 · 启发式选点](scene2_scout_baseline.mp4)

这两段录像均从独立监视器记录的首帧位姿开始，包含建图、导航、终点停留和收尾全景。使用无界面 Gazebo 仿真，录制 ROS 消息后，在 RViz 的三维渲染窗口中按仿真时间回放。画面上的数字、高程小图、进度条由录制程序叠加。未训练或更新网络。

| 项目 | 场景一 | 场景二 |
| --- | --- | --- |
| 起点 → 终点，单位 m | (−14, −14) → (12, 12) | (−27, −27) → (−13, −23) |
| 高层策略 | goal_ppo_v3，冻结 v3.1 权重，cross 融合 | baseline，启发式选点 |
| 种子 | 7602 | 7501 |
| 时间倍率 | 3× | 2× |
| 从首帧至记录结束 | 228.72 s | 77.64 s |
| 决策次数 / 子目标失败次数 | 7 / 1 | 4 / 0 |
| 策略日志里程 | 42.61 m | 14.08 m |
| 独立监视器末次误差 | 1.13 m | 1.00 m |
| 独立到达判定 | REACHED | REACHED |
| 位姿与目标记录 | [监视器](../../../terrain_graph/artifacts/nav3d/cloud1/episode/known_goal_result.json) · [策略](../../../terrain_graph/artifacts/nav3d/cloud1/episode/episode_summary.json) | [监视器](../../../terrain_graph/artifacts/nav3d/cloud2/episode/known_goal_result.json) · [策略](../../../terrain_graph/artifacts/nav3d/cloud2/episode/episode_summary.json) |

两轮均要求连续 2 s 位于终点 1.5 m 半径内。首帧到结束包含约 12 s 的观测等待，策略计时从更晚时刻开始。里程统一取 episode_summary.json。监视器的末次里程与策略里程因采样时刻不同略有差异。场景一第 6 个子目标停滞，约在视频 58 秒处重新选点，随后到达。场景二为可视化试跑任务。两个场景、起终点、策略不同，单次结果不能用于算法排名。

## 录像预览

![场景一](scene1_preview.png)

![场景二](scene2_preview.png)

## 读图

- 主视图中的地形网格、树木、墙体及场景物体来自本地 world 的可视几何。地形使用高度着色、坡面明暗与 0.5 m 等高线。省略了场景二外围遮挡视线的边界立面，终点附近的墙半透明。车身与车轮使用 Scout 模型，车体位姿由仿真里程计提供，轮子没有单独回放转角。
- 左上角为上北下南的场景高程图，白点是机器人、红点是终点。全景几何与高程图只用于展示，不进入规划、地图编码或奖励。
- 地表色块来自在线 /plane_OccMap，未知单元留空。绿、黄、红表示由低到高的风险，红色也包括阻断格。蓝、青到紫色的点来自 /registered_point_cloud，颜色表示高程。显示时通过初始平面标定和点云相对地表的垂直偏移配准。传感图层约每 0.45 仿真秒刷新，原始消息保存在 sensors.bag。
- 球形节点显示原始栅格风险，连线仅绘制可执行边，颜色取方向修正后 (2 × 均值 + 峰值) / 3。为增强对比，节点和边在 0.68 及以上饱和为红色。距离较远和跨度较大的边降低透明度。右上角显示当前执行目标的节点编号和可匹配的末段边风险。
- 黄色为当前图路径，青色为真实行驶轨迹，红环为目标范围。轨迹及连线按记录的水平坐标投影到三维地表并略微抬升，以减少遮挡。白色箭头表示车头朝向。

## 方向代价

[方向风险模块](../../../terrain_graph/src/terrain_graph/directional_risk.py)在已观测可通行区域用 0.16 m 水平网格保留低点。取边端点为焦点，半短轴为 0.49 m（示例宽度 0.66 m 的一半加 0.16 m 余量），用椭圆内点的协方差最小特征向量拟合地面。拟合时进行一次残差筛选。点数少于 10、覆盖不足、近共线或平面性差时回退到原风险。参数用于本次仿真，尚未完成实车标定。

纵、横坡正切记为 a、b。斜率不超过 0.02 时不修正。其余边使用 h=b²/(a²+b²)，s=min(1,atan(√(a²+b²))/40°)，将均值与最大值分别更新为 r′=1−(1−r)exp(−0.5sh)。增量只增强横坡代价，正反通过同一条边的代价相同。保持原有阻断和未知区规则，未新增车辆扫掠碰撞检测或独立坡限硬约束。三维投影仅改变显示，A* 的距离仍为水平距离。

[图发布节点](../../../terrain_graph/scripts/terrain_graph_node.py)在发布消息前更新边的均值和峰值，策略侧和执行侧共同使用更新后的图。未增改 ROS 消息字段。原标量风险和修正值按帧保存在 episode/direction_edges.csv。LRAE_DIRECTION_KAPPA 默认 0 可复现原代价，本次脚本设为 0.5。方向估计使用最新配准点云与当前地图，未做逐帧硬同步。

[固定图核验脚本](../../../terrain_graph/scripts/audit_directional_bag.py)从每个图快照读取其前一条执行状态所列路径的首尾节点，在同一可执行边集上分别搜索。场景一的 176 个可比较快照中有 17 个路径改变，场景二的 56 个中有 1 个改变。相邻快照高度相关，这项检查反映搜索对代价的响应，不能推断侧倾或到达率改善。[场景一明细](../../../terrain_graph/artifacts/nav3d/cloud1/direction_audit.json) · [场景二明细](../../../terrain_graph/artifacts/nav3d/cloud2/direction_audit.json)

## 在本机交互回看

在本目录运行 `bash replay.sh 1` 或 `bash replay.sh 2`，也可在 LRAE/terrain_graph 目录运行以下任意一条命令。第二个参数为播放倍率。默认循环播放，可以在 RViz 里自由旋转、缩放并勾选各图层。此方式无需 Gazebo。场景高程点层默认关闭，可在 Displays 中单独启用。视频中的信息条和小地图仅用于导出。

```bash
bash scripts/view_directional_bag.sh artifacts/nav3d/cloud1 1
bash scripts/view_directional_bag.sh artifacts/nav3d/cloud2 1
```

## 重新运行与渲染

在同一目录按需执行。脚本使用本机 ROS Noetic、已有 lrae_ws 及场景模型。重新运行采用空目录，避免覆盖现有记录。同种子下物理仿真与传感时序仍可能不同。

```bash
bash scripts/record_directional_episode.sh 1 artifacts/nav3d/new1 11801 7602 goal_ppo_v3
bash scripts/record_directional_episode.sh 2 artifacts/nav3d/new2 11803 7501 baseline
bash scripts/render_directional.sh 11705 96 artifacts/nav3d/new1 --speed 3
bash scripts/render_directional.sh 11706 97 artifacts/nav3d/new2 --speed 2
```

视频由 [回放脚本](../../../terrain_graph/scripts/replay_directional_rviz.py)、[三维场景](../../../terrain_graph/scripts/terrain_scene_3d.py)、[传感图层](../../../terrain_graph/scripts/terrain_sensor_layers.py)和 [RViz 配置](../../../terrain_graph/config/directional_3d.rviz)生成。离屏渲染使用 Xvfb 与 FFmpeg，结果写入对应目录的 rviz_terrain.mp4。前两轮未包含传感图层的试录位于 artifacts/nav3d/s1 和 s2b，最终视频使用补录的 cloud1 和 cloud2，未将不同回合的位姿与点云拼接。

## 在 RViz 中查看 Gazebo 场景

在本目录运行 `bash replay.sh 1` 或 `bash replay.sh 2`。回放读取已有导航和传感器数据，直接加载 Gazebo 世界中的静态模型，无需运行 Gazebo。左侧可分别切换场景、拓扑、机器人和路径、风险栅格、激光点云与场景高程。按住鼠标左键拖动可旋转视角，滚轮缩放。高程点云默认关闭，以免遮住地表贴图。

地形和砖墙使用原始贴图，树冠因 RViz 无法还原 Gazebo 的透明裁剪而使用绿色材质。光照和阴影与 Gazebo 有差异。运行 `NAV3D_TEXTURED=false bash replay.sh 1` 可切换回高程配色地表。本设置只影响交互回放，已有视频保持原样。

## 随机扩展图与地形自适应图

在本目录按需启动一个窗口。三个命令依次选择原始回放、等间距约束的随机扩展、自适应随机扩展。第二个参数是回放倍速。并行查看时为每个窗口指定不同的空闲 ROS 端口。

```bash
bash replay.sh 1 1 grid
NAV3D_PORT=11735 bash replay.sh 1 1 random
NAV3D_PORT=11738 bash replay.sh 1 1 adaptive
```

随机和自适应模式都从已有的传感器数据重新构图，通过 /preview/graph 更新 RViz。每秒取一次地图和点云快照，启用方向风险修正，κ 为 0.5。黄色线从机器人附近的图节点出发，用地形代价 A* 搜索到同一连通分量内最接近任务目标的节点。目标尚未连通时只表示局部规划，机器人离最近有边的节点超过 1.5 m 时不显示预览路径。青色轨迹和车辆位姿来自旧实验。预览没有向车辆发送控制命令，也没有调用 PPO。这些画面不能用于报告新算法的闭环到达率。

[采样代码](../../../terrain_graph/src/terrain_graph/sampled_graph.py)使用地图坐标保存节点。每次更新保留仍有效且满足间距的旧节点及编号，每个扩展点尝试 14 个随机方向，另在已知可通行区域补种。随机模式的排斥间距为 0.9 m。自适应模式使用当前栅格代价和约 0.9 m 邻域最大代价，按 0.6 和 0.4 加权后除以 65 并裁剪至 0 到 1，再把间距从 1.25 m 线性减至 0.55 m。两个点的最小距离取各自间距的平均值。方向风险单独用点云评估。图消息里的分辨率 0.9 m 只是显示用的参考间距。

用 KD-Tree 查询 2.4 m 内的节点对，按至多 0.1 m 的步长统计风险和未知比例，另外检查栅格边界交点以排除穿越阻塞栅格的连边。按原系统 30% 未知比例上限保留可执行连通分量的生成森林，再补短边，目标度数上限为 10，保留连通性优先。原始节点发布器也接受 `roslaunch terrain_graph terrain_graph.launch graph_mode:=adaptive`，默认仍为 grid。密集图可能超出旧策略的观测容量。

[场景一构图对比数据](scene1_sampling.csv)从第 0 帧开始每 100 帧抽取一张地图并包含末帧，共 13 帧。三种方法使用同一组地图，各自使用默认配置。表中为每帧平均值。耗时只统计构图，不含点云方向修正、搜索和 RViz。抽帧间隔影响增量构图，在线显示的数量会有差异。

| 构图模式 | 节点 | 通过执行筛选的边 | 最大连通分量节点 | 构图耗时 ms |
|---|---:|---:|---:|---:|
| 规则图 | 70.7 | 406.8 | 65.2 | 10.25 |
| 随机图 | 313.1 | 1124.2 | 260.2 | 28.92 |
| 自适应图 | 387.2 | 1447.2 | 323.5 | 37.30 |

在 terrain_graph 目录复核时指定一个尚不存在的 CSV 文件。

```bash
source scripts/benchmark_env.sh
unset CONDA_PREFIX
python3 scripts/compare_sampled_graphs.py artifacts/nav3d/cloud1/sensors.bag /tmp/scene1_check.csv
```
