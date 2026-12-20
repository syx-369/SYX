# SYX 本机复现记录

2026-12-04 已通过现有环境编译并运行官方 ROS1 点云规划演示。

## Lite3 模型与慢速显示（2026-12-05）

已将移动小球替换为云深处官方 Lite3 URDF 和 STL 模型，保持 12 个关节的固定站姿；由 `robot_state_publisher` 显示关节树，模型按规划路径移动。显示姿态根据局部点云坡面调整高度和倾斜，不包含步态、落足或接触动力学。模型保持 1:1 比例，默认视角跟随 `TORSO`，保存的 `Full terrain and TRG` 视角可查看全图网络。

上游模型位于 `third_party/deep_robotics_model/Lite3/urdf/`，来源为 <https://github.com/DeepRoboticsLab/deep_robotics_model>，提交 `d1a3900e7faf7eda9e28f20715b42e871dbfd295`，许可证保留在上游目录的 `LICENSE.txt`。未修改上游模型集合；`prepare_lite3.py` 在加载时解析绝对网格路径并设置显示材质。

已验证网格文件齐全、12 个关节角均在限位内，四足在固定站姿下共面；计算的机身原点离参考坡面约 0.318 米。实际 RViz 场景已成功显示模型和实时路径，截图为 `evidence/lite3_scene.png`。

用户要求停止后，RViz 和本次演示节点均已关闭。默认移动速度已由 **2.0 m/s 降为 0.3 m/s**，下次启动生效；第四个参数可覆盖速度，例如：

```bash
bash shellscripts/run_live_demo.sh mountain true true 0.3
```

下文的 2 m/s 和 32.3 秒测试记录是先前点标记演示的历史结果。

## 实时三维场景（后续已完成）

当前展示入口是带 TRG 网络的山地三维场景。地形点云、有效节点、风险加权图边、实际规划路径和模拟位姿一起显示。黄色标记代表运动学模拟位姿，绿色为 TRG 当前路径，蓝色为已走过的轨迹。没有加载四足模型或运行四足动力学。网络可在 RViz 左侧 `globalTRG` 项显示或隐藏，默认显示。

```bash
cd /home/ni/SYX/TRG-planner
bash shellscripts/run_live_demo.sh mountain true true
```

实时演示使用独立端口 **11327**，每 2 秒从当前模拟位姿请求一次真实 TRG 规划，并按最新输出路径以 2 米/秒更新位姿。自动模式循环选择地形中的有效图节点作为目标。点击 `2D Nav Goal` 可在运动途中改变终点并切换为手动模式；点击 `2D Pose Estimate` 可重设起点。点击需落在有效图节点附近，超过 1 米的吸附距离会拒绝。上游仍是静态地图规划，定期重新规划不等于已验证动态障碍更新。

本次补充了可选的 `TRG_RANDOM_SEED` 环境变量，只控制随机采样种子，未改变搜索和风险计算逻辑。原来的启动入口不设置种子时仍使用随机种子；实时演示默认设置 `42`。调试中发现未固定种子时偶尔只产生很小的连通分量，因此演示固定种子，并在图少于 100 个有效节点时等待，不启动运动。

在另一终端控制当前演示：

```bash
cd /home/ni/SYX/TRG-planner
source shellscripts/local_env.sh
export ROS_MASTER_URI=http://127.0.0.1:11327
# 暂停 / 恢复运动
rosservice call /trg/demo/pause 'data: true'
rosservice call /trg/demo/pause 'data: false'
# 恢复自动循环演示
rosservice call /trg/demo/autoplay 'data: true'
```

实时集成验证已通过：连续接收新规划路径、位姿持续移动、自动目标到达、运动途中手动改目标、暂停保持位置、恢复后手动目标到达、位置连续且有限。一次完整测试约 32.3 秒，收到 609 条里程计，单次位姿更新最大约 0.212 米。详见 `evidence/live_demo_test.json`；验证程序是 `shellscripts/verify_live_demo.py`，运行时会主动改目标并短暂暂停，结束后恢复自动模式。

后台现场日志为 `evidence/live_seed42.log`，启动进程 PID 记录在 `evidence/live_launch.pid`。如当前已运行，直接使用前台 RViz，无需再启动同名节点。场景录像保存在 `evidence/live_graph_scene.mp4`。

## 代码与环境

- 下载位置：`/home/ni/SYX/TRG-planner`
- 下载仓库：<https://github.com/wasahaiah/TRG-planner>
- 原始提交：`fc6f1e47d1e642eedcf87892f341794dc91890ec`
- README 中的 `url-kaist/TRG-planner` 当前不可公开访问，因此使用上述公开副本；未修改规划算法。
- Ubuntu 20.04 / ROS Noetic / GCC 9.4 / CMake 3.16 / PCL 1.10 / Eigen 3.3.7 / 系统 OpenCV 4.2。
- 复用 `../terrain_sim_ws/ros_overlay/opt/ros/noetic` 中已有的 `grid_map_ros` 等库。
- 核心库安装在仓库的 `local/`；ROS 独立工作空间在 `../trg_ws`；没有安装新的系统依赖。
- 默认独立 ROS master 为 `127.0.0.1:11325`，未复用或关闭原有仿真任务。

## 已验证结果

| 作者地图 | 输入点数 → 使用点数 | 有效图节点 | 建图时间 | 成功规划 | 图搜索耗时 |
| --- | --- | --- | --- | --- | --- |
| indoor | 1,981,374 → 492,797 | 18,348 | 2.328 秒 | 3 / 3 | 4.09–6.84 毫秒 |
| mountain | 299,912 → 299,912 | 9,447 | 0.695 秒 | 3 / 3 | 0.52–1.30 毫秒 |

起点取离原点最近的有效图节点，终点取有效图节点距起点距离分布的 45%、75%、98% 分位数。检查真实 ROS 输出路径的点数、有限坐标及首尾位置；端点误差小于官方配置的 0.8 米容差。这是连通图内选点的功能验证，不代表随机目标到达率或论文指标的完整复现。图节点由上游随机采样产生，再次运行可能有差异。

室内三条实测平滑路径长度约 84.26、91.57、183.75 米；山地约 18.58、24.26、38.93 米。耗时来自上游图搜索计时器，不含后续路径平滑、ROS 传输及车辆控制。上游 `smooth_path_length` 字段没有被赋值，因此原始输出一直为 0；验证程序另从实际输出路径计算 `measured_path_length_3d_m`，未修改该算法字段。

这次运行使用作者提供的静态点云地图和模拟里程计，验证建图、图搜索及 RViz 交互。默认 `isUpdate: false`；未验证在线地图更新、动态障碍、低层控制器或 Gazebo 车辆动力学闭环。现有 CMU 仿真具有 `/state_estimation` 里程计与 `/cmd_vel`（`TwistStamped`）速度接口，但接入还需统一地图坐标、提供路径跟踪器并验证运动与碰撞；不能把本次点云演示当作已完成的车辆闭环。

## 启动与操作

```bash
cd /home/ni/SYX/TRG-planner
bash shellscripts/run_local_demo.sh indoor true
```

在 RViz 使用 `2D Pose Estimate` 设定有效地面上的起点，然后用 `2D Nav Goal` 设定终点。启动脚本已包含作者的 `fake_pose_pub.py`。按 Ctrl+C 结束启动终端的演示。若已有本次演示在运行，可直接使用现有 RViz，或先关闭原演示后再启动。

运行山地地图：

```bash
TRG_ROS_PORT=11326 bash shellscripts/run_local_demo.sh mountain true
```

验证正在运行的对应地图并生成数据（新终端）：

```bash
cd /home/ni/SYX/TRG-planner
source shellscripts/local_env.sh
/usr/bin/python3 shellscripts/verify_local_demo.py --map indoor
```

山地验证时先设置 `export ROS_MASTER_URI=http://127.0.0.1:11326`，再运行 `--map mountain`。验证程序会发送三组新目标，并覆盖对应 `evidence/<地图>/` 中的结果文件。

## 证据

- `evidence/indoor/planning_result.png`、`evidence/mountain/planning_result.png`：真实点云、图边与实际规划路径的俯视图。
- 同目录的 `results.json`：三组目标坐标、路径点数、端点误差及原始指标。
- `planning_evidence.bag`：输入地图、图可视化、输入位姿/目标和输出路径/指标，可用 `rosbag info` 检查。
- `planning_data.npz`：用于作图的地图、图与三条路径。
- `evidence/*_launch.log` 与 `evidence/*_verify.log`：运行与验证日志。
- `build/ros_build.log`：ROS 编译记录。

## 重新编译

```bash
cd /home/ni/SYX/TRG-planner
bash shellscripts/build_local.sh
```

显式指定系统 OpenCV 4.2，避免 `/usr/local` 下的 OpenCV 4.12 与已有 ROS 库混用。使用 `/usr/bin/python3`，避免默认 Conda Python 与 ROS Noetic 不匹配。

地图来自作者数据地址：<https://urserver.kaist.ac.kr/publicdata/TRG-planner/prebuilt_map_data.zip>。本机通过代理访问失败，直连成功，下载方式为：

```bash
mkdir -p prebuilt_maps
env -u LD_LIBRARY_PATH /usr/bin/curl --noproxy '*' -fL --connect-timeout 10 --max-time 120 https://urserver.kaist.ac.kr/publicdata/TRG-planner/prebuilt_map_data.zip -o prebuilt_maps/prebuilt_map_data.zip
unzip -o prebuilt_maps/prebuilt_map_data.zip -d prebuilt_maps
```

当前地图已下载并解压，无需重复下载。保留了上游 LICENSE；学术使用请引用原论文。
