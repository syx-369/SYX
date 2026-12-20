# LRAE Terrain Front-end Qualification

本轮目标：核验 `Gazebo Uneven Terrain → Scout → LiDAR → fitplane → Traversability` 这条链路，
并确定它如何为后续 Terrain-aware Graph 提供数据。

**本轮未做**：未修改 LRAE 算法源码、未实现 Graph、未引入任何学习算法、未接入 elevation_mapping_cupy。

所有结论以当前源码与实测数据为准，不依据论文推断。原始数据见 `qualification/artifacts/`。

> **后续状态（2026-09-18）**：下文记录的是提交 `0907fdf` 时的资格测试历史。
> `FitPlane()` 质心未初始化问题已在分支 `fix/lrae-fitplane-center-init` 的提交 `ada92d2` 中以一行改动修复，
> 并完成三次重复、内部公式、地图映射、图回归和 120 秒频率诊断。详见
> `LRAE_FITPLANE_FIX_REGRESSION.md`。本说明中“源码修改量 0”和未修复警告应按历史时点理解。

---

## 1. Environment

| 项 | 实测值 |
|---|---|
| Ubuntu | 20.04 LTS (focal) |
| ROS | Noetic |
| Gazebo | 11.15.1 |
| catkin workspace | `/home/ni/SYX/lrae_ws` |
| 源码位置 | `/home/ni/SYX/LRAE`（软链到 `lrae_ws/src/LRAE`） |
| 编译状态 | 成功，`Traversibility_mapping`、`slam_sim_output_node` 等可执行文件均已生成 |

与作者推荐环境一致。

### 依赖处理（未改 LRAE 源码）

`scout_v2.xacro:11` 引用 `velodyne_description`，系统未安装该包。
本机采用**本地 overlay** 方式解决，不需要 sudo、不污染系统 ROS：

```
/home/ni/SYX/lrae_ws/ros_overlay/opt/ros/noetic/share/
    ├── velodyne_description
    ├── velocity_controllers
    ├── joint_state_controller
    └── forward_command_controller
```

Gazebo 模型（Scene 1 需要 `map_yewai`、`pine_tree`、`brick_wall_2`、`brick_wall_3`、`brick_sphere_1`）：
- `map_yewai` 来自仓库自带 `simworld/models/`
- brick 系列来自 `qingchen-bi/Supplementary-Gazebo-Models-for-LRAE`
- `pine_tree` 来自 `osrf/gazebo_models`

环境变量集中在 `qualification/env.sh`，通过 `GAZEBO_MODEL_PATH` 注入，**未修改任何 world 或 launch 文件**。

**LRAE 源码修改量：0 个文件。**

---

## 2. Repository Version

```
remote : https://github.com/NKU-MobFly-Robotics/LRAE.git
branch : main
commit : 0907fdf  "Update README.md"
status : 干净（仅 qualification/ 为本轮新增的未跟踪目录）
```

---

## 3. Scene 1 Launch Pipeline

实际文件（非猜测）：`fitplane/launch/launch/simulation_scene1.launch`

```
simulation_scene1.launch
├── world.launch  ──► gazebo_ros/empty_world  +  simworld/worlds/map_scene_1.world
├── spawn_scout_v2.launch  ──► Scout v2 @ (x=-14, y=-14, z=0.3)
├── slam_sim_output  (pkg: sensor_conversion)
│     remap: /point_cloud    ← velodyne_points
│            /odometry       ← base_pose_ground_truth
│            /registered_scan → /registered_point_cloud
│            /odometry_init   → /laser_odom_init
├── static_tf: world → map      (0 0 0)
├── static_tf: sensor → base_link (0 0 -0.3)
├── Traversibility_mapping  (pkg: fitplane)   ← 地形前端本体
│     param: PointCloud_Map_topic = /registered_point_cloud
└── rviz  (simworld/launch/demo.rviz)
```

`exploration_scene1.launch`（lrae_planner）是**探索层**，本轮不需要启动即可完成地形前端核验。
地形前端完全包含在 `simulation_scene1.launch` 内。

---

## 4. Scout and Sensor Setup

| 项 | 值 | 来源 |
|---|---|---|
| 机器人 | Scout v2（四轮 skid-steer） | `scout_v2.xacro` |
| LiDAR | Velodyne **HDL-32E** | `scout_v2.xacro:12` |
| LiDAR topic | `/velodyne_points` | 同上 |
| 扫描频率 | 10 Hz | `hz="10"` |
| 每圈点数 | 440 samples × 32 lasers | `samples="440" lasers="32"` |
| 最大量程 | 100 m | `max_range="100"` |
| GPU 加速 | 关闭 | `gpu="false"` |

实测 Scout 生成于 `(-14.003, -14.039, 0.235)`，与 launch 参数一致，**未掉出地图**。

### TF 树（实测，非推断）

```
world
  └── map                       static (0,0,0)          [world → map]
        └── sensor              动态，由 slam_sim_output 广播
              └── base_link     static (0, 0, -0.3)
                    └── velodyne  static (0, 0, +0.39081)
```

实测 TF（`qualification/artifacts/stationary/observations.json`）：

| transform | translation | 状态 |
|---|---|---|
| `world → map` | (0, 0, 0) | ✅ |
| `map → sensor` | (-0.003, -0.039, -0.00001) | ✅ 动态 |
| `sensor → base_link` | (0, 0, -0.300) | ✅ |
| `base_link → velodyne` | (0, 0, 0.391) | ✅ |
| `map → odom` | — | **不存在 odom 帧**（LRAE 不使用） |

### ⚠️ 关键坐标系语义

`map` 帧**锚定在机器人起始位姿**，不是 Gazebo 世界原点。

`slam_output.cpp:56-59` 把第一帧位姿的逆 `T_B_W` 固定下来，此后所有输出都左乘该变换：

```
Gazebo world:  scout @ (-14.00, -14.04)
map frame   :  scout @ ( -0.003, -0.039)   ≈ 原点
```

**后续 Graph 的节点坐标必须在 `map` 帧内定义**，若使用 Gazebo 真值坐标会整体偏移 14 m。

---

## 5. LiDAR Point Cloud Pipeline

```
/velodyne_points                    10 Hz, frame=velodyne, 13471 pts
   fields: x,y,z,intensity,ring,time      (intensity 恒为 0，仿真未建模反射率)
        │
        ▼  sensor_conversion/src/slam_output.cpp
           SlamOutput::pointCloudOdomCallback   ← 与 odom 时间同步 (ApproximateTime)
           SlamOutput::execute                  ← 定时器 5 Hz (ros::Duration(0.2))
             1. removeNaNFromPointCloud
             2. VoxelGrid 降采样  leaf = 0.1 m
             3. 用 T_b_bi 变换到 map 帧
             4. 累加进 exploredAreaCloud，再整体 VoxelGrid 0.1 m
        │
        ▼
/registered_point_cloud              5 Hz, frame=map, 13967 pts
   fields: x,y,z                     ← 已丢弃 intensity/ring/time
        │
        ▼  fitplane
```

### sensor_conversion 的作用

- **输入**：`/velodyne_points`（传感器局部帧）+ `/base_pose_ground_truth`（Gazebo 真值里程计）
- **输出**：`/registered_point_cloud`（map 帧的**累积**点云）+ `/laser_odom_init`（map 帧位姿）
- **为什么需要**：仿真里没有真实 SLAM。该节点扮演 SLAM 的角色 —— 提供配准后的全局点云和以起点为原点的位姿。
  真机上这一层由 Fast-LIO 等替代（见 README 提到的 MID360 方案）。

> **fitplane 实际消费的点云 topic 是 `/registered_point_cloud`。**
> 由 `simulation_scene1.launch:26` 的 `PointCloud_Map_topic` 参数指定，
> 在 `World.cpp:27` 读取，`plane.cpp:56` 完成订阅。
> 注意这是**累积点云**（不是单帧），所以地形图具有记忆性。

---

## 6. Fitplane Source Analysis

### 文件结构

| 文件 | 职责 |
|---|---|
| `fitplane/src/FitPlane.cpp` | main，构造 `World(0.1)` 与 `PlaneMap(world, 0.3)`，2 Hz 自旋 |
| `fitplane/src/World.cpp` | 3D 布尔占据栅格；点云裁剪、地面投影 |
| `fitplane/src/plane.cpp` | **核心**：平面拟合、坡度/平整度/可通行性、发布 |
| `fitplane/include/plane.h` | `Plane` 结构体、`PlaneMap` 类、**全部阈值参数** |
| `fitplane/include/World.h` | `World` 类、坐标↔索引换算、机器人位姿获取 |

### 关键分辨率（两级，容易混淆）

| 对象 | 分辨率 | 定义位置 |
|---|---|---|
| `World` 3D 占据栅格 | **0.1 m** | `FitPlane.cpp:20` `World world(0.1, ...)` |
| `PlaneMap` 地形栅格 | **0.3 m** | `FitPlane.cpp:21` `plane_size = 0.3` |

### 完整处理流程

入口 `PlaneMap::PointCloudMapCallback`（`plane.cpp:24`），每收到一帧点云触发：

```
① World::initGridMap(cloud)                          World.cpp:82
     · 裁剪：|pt - robot| > minrange_(30 m) 的点丢弃          World.cpp:99
     · 可选矩形边界 use_ex_range_（Scene 1 未启用）           World.cpp:94
     · 按剩余点的 min/max 确定 lowerbound_/upperbound_
       ⚠ 边界每帧重算 → origin 会漂移（见 §8）
     · 分配 3D bool 数组，全部初始化为 true(=free)

② World::setObs(pt)  for each point                  World.cpp:162
     · 命中的 0.1 m 体素置 false(=occupied)

③ PlaneMap::InitPlaneMap()                           plane.cpp:92
     · 按 0.3 m 分辨率分配 Plane** 二维数组

④ PlaneMap::getPlaneMap()                            plane.cpp:118
     · 只处理机器人周围 ±20 m 的窗口              plane.cpp:122-125
     · 对每个 0.3 m 栅格中心 (x,y)：
          World::project2surface(x,y,&p_sur)         World.cpp:180
            自 lowerbound_(2) 向上逐层搜索，
            找到第一个「occupied 且上方 free」的 z → 地面点
          若成功 → FitPlane(p_sur, world, 0.25)

⑤ PlaneMap::FitPlane(...)                            plane.cpp:142   ← 平面拟合在此
⑥ PlaneMap::pubPlaneGridMap(...)                     plane.cpp:254   ← 发布在此
```

---

## 7. Slope / Flatness / Traversability Calculation

**全部位于 `fitplane/src/plane.cpp` 的 `PlaneMap::FitPlane()`（第 142–214 行）。**

### 7.1 邻域采样（`plane.cpp:153-173`）

以地面点为中心，`radius = 0.5/2.0 = 0.25 m`，`fit_num = 0.25/0.1 = 2`
→ 水平 5×5 个 0.1 m 体素，每柱垂直搜索 `k ∈ [-10, +10]`（即 ±1.0 m）
→ 收集所有 occupied 体素中心作为 `plane_pts`。

**若 `plane_pts.size() < 10` 则直接返回**（`plane.cpp:177`），
`traversability` 保持构造默认值 **100**（= 该格无效，不会写入地图）。

### 7.2 平面拟合 —— SVD（`plane.cpp:180-187`）

```cpp
center = mean(plane_pts);
A.row(i) = plane_pts[i] - center;
JacobiSVD svd(A, ComputeFullV);
normal_vector = svd.matrixV().col(2);   // 最小奇异值方向 = 法向量
```

即对去中心化点集做 PCA，取最小主成分为法向量。

> **历史问题及修复状态：**基线 `0907fdf` 的 `plane.cpp:180` 确实是
> `Eigen::Vector3d center;`，随后直接执行 `center += pt`。该未定义行为已由提交 `ada92d2`
> 改为 `Eigen::Vector3d::Zero()`；回归证据见 `LRAE_FITPLANE_FIX_REGRESSION.md`。

### 7.3 Slope（坡度）

计算函数：**`PlaneMap::getAngle()`，`plane.cpp:414-423`**
调用点：`plane.cpp:188-189`

```cpp
double PlaneMap::getAngle(Eigen::Vector3d &plane_vector) {
    Eigen::Vector3d n1(0,0,1);
    double cos_ = abs(n1·plane_vector) / (|n1| · |plane_vector|);
    return std::acos(cos_);              // 弧度
}
// 调用侧转为角度：
angle_ = getAngle(normal_vector) * 180.0 / PI;
```

即法向量与 **+Z 轴**的夹角，取 `abs` 保证落在 [0°, 90°]。

> ⚠ `PI` 在 `World.h:34` 定义为 `3.14151f`，而非 `3.14159f`（第 4 位起有误）。
> 引入约 **+0.0025%** 的角度偏大。影响极小，但属于源码事实，此处如实记录。

### 7.4 Flatness（平整度 / 粗糙度）

计算位置：**`plane.cpp:195-203`**（内联在 `FitPlane()` 中，无独立函数）

```cpp
float flatness = 0.0;  double sumd = 0.0;
for (i = 0; i < pt_num; i++) {
    dval = normal_vector.dot(A.row(i));   // 点到拟合平面的有符号距离
    sumd += dval * dval;
}
flatness = sumd / pt_num;                 // 均方距离，单位 m²
```

即**点到拟合平面距离的均方值**（不开根号），量纲为 m²。
物理含义为局部地形粗糙度/起伏程度。

### 7.5 Traversability（可通行性）

计算位置：**`plane.cpp:205-208`** —— 整条链路的最终落点。

```cpp
if (angle_ >= max_angle_ || flatness >= max_flatness_)
    tmp_Plane.traversability = 1;                                  // 饱和：不可通行
else
    tmp_Plane.traversability = w1_ * (angle_ / max_angle_)
                             + (1 - w1_) * (flatness / max_flatness_);
```

### 7.6 阈值参数位置

**全部在 `fitplane/include/plane.h:65-67`（硬编码，非 ROS 参数，改动需重新编译）：**

```cpp
// For uneven terrain          (当前生效)
float max_angle_    = 40.0;    // 坡度上限，度
float max_flatness_ = 0.01;    // 平整度上限，m²
float w1_           = 0.8;     // 坡度权重；平整度权重 = 0.2

// For flat terrain            (plane.h:60-62，已注释)
// max_angle_ = 60.0;  max_flatness_ = 0.7;  w1_ = 0.9;
```

另有三个栅格取值常量，`plane.h:78-80`：

```cpp
int occThre_  = 100;   // 不可通行
int flatThre_ = 99;    // 障碍膨胀层
int nobs_     = 120;   // 见下方说明
```

### 7.7 判定汇总

| 类别 | 条件 | `Plane.traversability` | 栅格值 |
|---|---|---|---|
| **traversable** | `angle<40°` 且 `flatness<0.01` | `0.8·(a/40) + 0.2·(f/0.01)` ∈ [0,1) | `100×t` → **0–98** |
| **non-traversable** | `angle≥40°` **或** `flatness≥0.01` | `1`（饱和） | **100** |
| **risky（膨胀）** | 与 100 格 8-邻接 | — | **99** |
| **unknown** | 点数 <10 或未被 `project2surface` 命中 | `100`（哨兵值） | **-1** |

> ⚠ **`traversability` 的 `100` 是「无效/未计算」哨兵值，不是「代价 100」。**
> 构造默认值即 100（`plane.h:27`），`pubPlaneGridMap` 用 `!= 100` 判断该格是否有效（`plane.cpp:278`）。
> 这与栅格里的 `100 = 障碍` 含义相反，是源码中最容易误读的一处。

> ⚠ **`nobs_ = 120` 是死代码。** `plane.cpp:284` 检查 `traversability == 10`，
> 但 `FitPlane()` 永不产生 10（只可能是 `[0,1)` 或 `1` 或 `100`）。
> 故 `120` 与 `119` 两个取值实际不会出现，实测也证实（§10）。

---

## 8. Traversability Data Representation

**这是给 Terrain-aware Graph 用的接口，逐项实测确认，无假设。**

### 主输出：`/plane_OccMap`

| 项 | 值 |
|---|---|
| **Representation** | 2D 稠密代价栅格（**非** grid_map，**非** 自定义 msg） |
| **Topic** | `/plane_OccMap` |
| **Message type** | `nav_msgs/OccupancyGrid` |
| **Frame** | `map`（锚定机器人起点，见 §4） |
| **Resolution** | **0.3 m** |
| **Update frequency** | **≈5 Hz**（sim time 实测 5.09 Hz） |
| **发布代码** | `plane.cpp:366` `plane_OccMap_pub_.publish(plane_Occmap_)` |
| **Value range** | `-1`（unknown）、`0–98`（连续代价）、`99`（膨胀）、`100`（障碍） |
| **Unknown value** | `-1` |
| **Traversable range** | **0–98**，数值越小越好；`98` 已接近 40° |
| **Non-traversable** | **99**（膨胀，危险）与 **100**（障碍） |

**尺寸与原点非固定**（实测）：

```
stationary : origin=(-2.321, -2.322)  95 × 108
after_move : origin=(-2.316, -2.322)  95 × 108      ← origin 漂移了 5 mm
```

因为 `World::initGridMap` 每帧按点云 min/max 重算边界（`World.cpp:106-147`）。
**Graph 侧不可缓存索引，必须每帧用消息自带的 `info.origin` 换算。**

> ⚠ `info.origin.orientation` 实测为 `(0,0,0,0)` —— **非法四元数**（模为 0，正常应为 `w=1`）。
> 源码从未给该字段赋值（`plane.cpp:256-261` 只设了 position）。
> 多数消费者忽略姿态所以无碍，但若用标准库做栅格变换需自行将 `w` 置 1。

### 索引换算（已实测验证）

```
i = int((x - info.origin.position.x) / 0.3)        // 列
j = int((y - info.origin.position.y) / 0.3)        // 行
cost = data[i + info.width * j]
```

行主序依据 `plane.cpp:282` 的 `data[i + width * j]`。
此前用栅格中心到点云最近邻距离做辅助检查，得到均值 0.095 m、最大 0.441 m；
最大值略大于 0.3 m 栅格半对角线约 0.424 m，因此该统计**不能单独证明**索引正确。
后续 `terrain_graph/scripts/terrain_query_test.py` 直接对消息线性下标反算格心再执行查询，
平地、坡地、阻塞、unknown 四类均逐项 exact match，坐标换算由此闭合验证。

### 次输出：`/local_traversibility_ponit_cloud`

| 项 | 值 |
|---|---|
| Topic | `/local_traversibility_ponit_cloud` |
| Type | `sensor_msgs/PointCloud2`（XYZI） |
| Frame | `map` |
| 范围 | 机器人周围 25×25 格（±12），即 ±3.75 m |
| 发布代码 | `plane.cpp:409` |
| 消费者 | `local_planner`（`exploration_scene1.launch:40` remap 为 `/terrain_map`） |

**实测为二值，不含连续代价**：

```
intensity = 1.0  (n=68)   ← 栅格值 ≥99，z 抬高至 robot_z + 0.6
intensity = 0.2  (n=332)  ← 其余，z 压低至 robot_z - 0.1
```

对应 `plane.cpp:377-401`：只用 `>=99` 做二分类，抬高 z 让 local_planner 视作障碍。

> **结论：该 topic 不能作为 Graph 的地形特征来源**（已丢失连续 traversability）。
> Graph 必须订阅 `/plane_OccMap`。

### 未使用的输出

- `fitplane/msg/Plane.msg`、`PlaneMap.msg` 存在，但 `plane.h:51` 的成员被注释，**从未发布**
- `Plane::plane_height`、`plane_angle`（`plane.cpp:210-211`）仅存于内存，**未对外发布**
- `visSurf()`（`plane.cpp:216`）在回调中被注释掉（`plane.cpp:43`），不生效

> ⚠ **`slope` 与 `flatness` 本身没有独立 topic。**
> 对外只有融合后的标量代价。若 Graph 需要多维地形特征，须改 fitplane（见 §12）。

---

## 9. ROS Topics and TF

实测（`qualification/artifacts/stationary/observations.json`，15 s 采样，sim time）：

| Topic | Type | Frame | Hz | 说明 |
|---|---|---|---|---|
| `/velodyne_points` | PointCloud2 | `velodyne` | 10.00 | 原始 LiDAR，13471 pts |
| `/registered_point_cloud` | PointCloud2 | `map` | 4.99 | 累积配准点云，**fitplane 输入** |
| `/plane_OccMap` | OccupancyGrid | `map` | 5.09 | **地形前端主输出** |
| `/local_traversibility_ponit_cloud` | PointCloud2 | `map` | 5.09 | 二值，给 local_planner |
| `/base_pose_ground_truth` | Odometry | `map` | 50.00 | Gazebo 真值 |
| `/laser_odom_init` | Odometry | `map` | 10.00 | map 帧位姿 |

TF 见 §4，链路完整，`odom` 帧不存在。

---

## 10. Numerical Terrain Checks

### 10.1 三点抽查

方法：对每个栅格中心，用 `/registered_point_cloud` **独立**做 PCA 复算坡度与平整度，
与 LRAE 发布的代价对照（脚本 `qualification/check_regions.py`，不调用 LRAE 任何代码）。

| Region | Terrain | Cost | 独立 PCA slope | 独立 PCA flatness | z_span |
|---|---|---|---|---|---|
| **A** | flat | **5** | 0.01° | 3.4e-07 m² | 0.003 m |
| **B** | slope | **15** | 15.87° | 2.8e-07 m² | 0.073 m |
| **C** | obstacle | **100** | 88.58° | 1.7e-03 m² | 2.058 m |

**定性一致性成立**：平地→低代价、坡地→中代价、垂直面→饱和 100，与 Gazebo 实际地形吻合。

**定量说明（如实记录，未通过严格验证）**：
C 区完全符合公式（88.58° ≥ 40° → 饱和为 1 → 100 ✓）。
A、B 两区若代入公式 `100×[0.8×(a/40)+0.2×(f/0.01)]`，B 区应得 ≈32 而实测 15，存在偏差。
我进一步用 0.1 m 体素化复现 fitplane 采样后重算，B 区得 12.72°（预测 27.4），偏差仍在。

**可能的偏差来源包括抽查方法限制与 LRAE 源码缺陷，当前不能排除后者**：
1. fitplane 采样的是**体素中心**（0.1 m 量化后），非原始点；
2. `World::lowerbound_` 取自点云 min，我无法在离线侧精确复现其栅格相位对齐；
3. `project2surface` 取「自底向上第一个 occupied→free 边界」，与我取柱最低点的近似不同；
4. `FitPlane()` 的 `Eigen::Vector3d center` 未初始化（§7.2），属于未定义行为，可能直接改变输出。

要严格验证需在 `FitPlane()` 内插桩打印 `angle_/flatness/traversability`，
但这需要改动源码，超出本轮「保持官方源码不变」的约束，故未做。
**建议列入下一步（§15）。**

### 10.2 全栅格分布自洽性检验（更有说服力）

| 数据集 | known | 连续 0–98 | 膨胀 99 | 障碍 100 | 连续段 min/max/mean |
|---|---|---|---|---|---|
| stationary | 386 | 111 | 165 | 110 | 3 / 35 / 10.3 |
| after_move | 1111 | 806 | 179 | 126 | 0 / 62 / 16.6 |

**三项结构性验证全部通过：**

1. **连续谱存在且有界**：stationary 覆盖 3–35，after_move 扩展到 0–62。
   按 `cost ≈ 2×angle`（flatness≈0 时）反推，对应约 0°–31° 坡度 —— 全部 < 40° 阈值，符合公式。

2. **连续代价在 after_move 中实际覆盖到 62**：旧版报告曾误写“36–98 区间为空”，
   与同表 `max=62` 及原始 JSON 矛盾，现已纠正。当前数据表明低到中高风险连续值存在；
   `angle≥40°` 或 `flatness≥0.01` 时仍按源码饱和至 100。

3. **99 严格是膨胀层**：165 个 99 格中 **165 个（100%）** 与某个 100 格 8-邻接，
   与 `plane.cpp:343-358` 的膨胀逻辑完全一致。

4. **120/119 从未出现**：证实 §7.7 关于 `nobs_` 是死代码的判断。

### 10.3 实时更新验证

机器人由 `(-14.00,-14.04)` 移动到 `(-13.30,-14.17)` 后：

```
known 栅格   386 → 1111   (+188%)
连续代价格   111 →  806
代价上界      35 →   62
```

**地形图随机器人运动实时扩张，traversability 持续更新。**

---

## 11. Visualization Result

仅保留两张（`qualification/artifacts/`）：

**`gazebo_scene1.png`** — Gazebo Scene 1 + Scout
Scout v2 位于起伏草地（`map_yewai`），RTF 0.79，姿态正常未陷入地面。

**`rviz_terrain.png`** — RViz `/plane_OccMap`
中心暗红（低代价，平坦）→ 外围灰白（较高代价）→ 黑色（unknown，`-1`）。
扇形边界对应 LiDAR 视场与 30 m 裁剪范围。
平地 / 坡地 / 障碍在色阶上区分清晰。

---

## 12. Interface for Future Terrain-aware Graph

**本节只给结论与建议，未写任何 Graph 代码。**

### 12.1 能否按 (x,y) 查询？

**能。** 订阅 `/plane_OccMap`，O(1) 数组索引。

### 12.2 在哪个数据结构查询？

`nav_msgs::OccupancyGrid::data`（`std::vector<int8_t>`，行主序）。

### 12.3 坐标 → 索引

```cpp
// grid 为最新一帧 OccupancyGrid；坐标须在 map 帧
int i = (int)floor((x - grid.info.origin.position.x) / grid.info.resolution);
int j = (int)floor((y - grid.info.origin.position.y) / grid.info.resolution);
if (i < 0 || j < 0 || i >= (int)grid.info.width || j >= (int)grid.info.height)
    return UNKNOWN;
int8_t cost = grid.data[i + grid.info.width * j];
```

**三个必须遵守的约束：**
1. **坐标必须在 `map` 帧**（锚定机器人起点，非 Gazebo 世界原点，见 §4）
2. **每帧重取 `info.origin` 与 `info.width/height`** —— 实测 origin 会漂移，缓存必然出错
3. 若使用标准栅格变换库，先把 `info.origin.orientation.w` 修正为 1（源码未赋值）

### 12.4 Resolution

**0.3 m。** 一个 0.3 m 格由 0.25 m 半径邻域拟合而来，故相邻格的地形估计本身存在重叠平滑。

### 12.5 Unknown 如何处理

`-1`。**建议不要映射成 0（会被误判为最优地形）。**

推荐在 node feature 中拆成两路：
```
terrain_score_i  = normalized cost, unknown 时置 0.5（中性）
terrain_known_i  = 0 / 1 的有效性掩码
```
让下游自行决定如何对待未知区域 —— 这对探索任务尤其重要，
因为 unknown 恰恰是探索的目标，不该被当作「坏地形」惩罚掉。

### 12.6 是否需要 normalization

**需要。** 原始值域 `{-1} ∪ [0,98] ∪ {99,100}` 语义不连续，不能直接喂网络。

建议：
```
cost == -1          → unknown（走掩码，score = 0.5）
cost >= 99          → 1.0（不可通行；99 与 100 都视作禁行）
0 <= cost <= 98     → cost / 98.0 ∈ [0,1]
```
注意 98→99 是**语义跳变**（可通行→障碍），不是连续过渡，不要线性插值跨越。

### 12.7 Graph node feature 用什么？

按可行性排序：

| 方案 | 可行性 | 说明 |
|---|---|---|
| **normalized traversability + known mask** | ✅ **推荐，零改动** | 直接订阅 `/plane_OccMap` 即可，本轮已验证可用 |
| 原始 traversability | ⚠️ 不推荐 | 值域语义不连续 |
| 邻域统计（均值/方差/最大值） | ✅ 零改动 | 在 Graph 侧对栅格做窗口聚合，能补回部分粗糙度信息 |
| **slope 单独** | ❌ **当前不可得** | 只存在于 `FitPlane()` 局部变量，未发布 |
| **flatness 单独** | ❌ **当前不可得** | 同上 |
| 多维地形特征 | ❌ 需改 fitplane | 见下 |

**建议本阶段用「normalized cost + known mask + 邻域统计」起步** —— 无需改动 LRAE，能立刻推进 Graph 设计。

若后续确认多维特征必要，最小改动方案是：在 `plane.cpp:210-211` 已有
`plane_height` 和 `plane_angle` 的基础上，增发一个 `PointCloud2`（XYZ + slope + flatness + cost）。
`fitplane/msg/Plane.msg` 已预留字段，改动量可控。**但这属于下一阶段，本轮不做。**

---

## 13. Feasibility of Terrain-aware Edge Feature

**结论：容易实现。** 栅格是稠密随机访问结构，沿线采样是标准操作。

### 建议方案（仅分析，未实现）

```
edge (i, j)
    ↓  在 map 帧沿 node_i → node_j 直线等距采样
       步长 0.15 m（= 半格，保证不漏格；用 0.3 m 会因相位对齐漏采）
    ↓  对每个采样点查 /plane_OccMap  → cost
    ↓  按 §12.6 归一化；unknown 单独计数不混入统计
    ↓  聚合
       edge_risk_mean = mean(normalized cost)
       edge_risk_max  = max(normalized cost)        ← 决定通行与否的关键
       edge_unknown_ratio = n_unknown / n_total
       edge_blocked = (任一采样点 cost >= 99)
```

### 复杂度

边长 5 m、步长 0.15 m → 约 34 次采样，每次 O(1)。
千级边规模下单次全图更新约 3.4 万次数组访问，**远低于 5 Hz 更新周期**，无性能顾虑。

### 三点注意

1. **`max` 比 `mean` 重要**：一条边只要穿过一个 99/100 格就应视为不可通行，均值会把它稀释掉。
2. **unknown 单独统计**：不要混入 mean，否则未探索区域的边会被系统性误判。
   `edge_unknown_ratio` 本身对探索任务是有用信号。
3. **mean/max slope 当前无法直接得到**（slope 未发布）。
   若必须要，短期可用 `cost ≈ 2×angle` 的近似反推（仅在 flatness≈0 时成立，实测缓坡区基本满足），
   长期应按 §12.7 增发多维特征。

---

## 14. Current Problems

按严重度排列。**以下均未修改源码，仅记录。**

| # | 问题 | 位置 | 影响 | 严重度 |
|---|---|---|---|---|
| 1 | **平面质心 `center` 未清零即累加，存在未定义行为** | `plane.cpp:180-182` | 可能污染 slope / flatness / traversability 的全部数值 | **高（数值正确性）** |
| 2 | **grid origin/边界每帧重算会漂移** | `World.cpp:106-147` | Graph 侧缓存索引必然出错，必须每帧重取 | **高（接口约束）** |
| 3 | **slope / flatness 未发布** | `plane.cpp:210-211` | 多维地形特征当前不可得 | **高（能力限制）** |
| 4 | `info.origin.orientation` = `(0,0,0,0)` 非法四元数 | `plane.cpp:256-261` | 标准栅格变换库可能报错 | 中 |
| 5 | 障碍平滑可能降低孤立 100；膨胀会把相邻 unknown(-1) 改成 99 | `plane.cpp:305-362` | 发布图并非原始逐格判定，边界语义需谨慎 | 中 |
| 6 | `traversability=100` 是「无效」哨兵，与栅格 `100=障碍` 语义冲突 | `plane.h:27` vs `plane.cpp:282` | 极易误读源码 | 中（可读性） |
| 7 | 仿真点云按相对 base 位姿变换，未显式乘 LiDAR 外参 | `slam_output.cpp:98-116` | map 点云的传感器原点语义存在近似 | 中 |
| 8 | `nobs_=120` 为死代码（判据 `==10` 永不成立） | `plane.cpp:284`, `plane.h:80` | 无实际影响，实测证实 | 低 |
| 9 | `PI = 3.14151f` 精度误差 | `World.h:34` | 角度偏大约 0.0025% | 低 |
| 10 | 阈值硬编码，非 ROS 参数 | `plane.h:65-67` | 调参需重新编译 | 低 |
| 11 | 地形代价的定量公式未逐格严格验证 | — | 见 §10.1 | **待办** |

### 环境侧（非源码问题）

- `velodyne_description` 等 4 个包系统缺失，已用本地 overlay 解决（§1），未装系统包
- Scene 1 所需 5 个 Gazebo 模型需从两个外部仓库补齐，已完成

---

## 15. Recommended Next Step

### 立刻可做（无需改 LRAE）

1. **用 `/plane_OccMap` 起步设计 Terrain-aware Graph**
   node feature = `normalized cost + known mask + 邻域统计`
   edge feature = `mean/max risk + unknown ratio + blocked flag`（§13 方案）
   本轮已确认接口可用，可直接进入 Graph 设计。

2. **写一个只读的 `T(x,y)` 查询工具**并做双向核对
   订阅 `/plane_OccMap`，实现 §12.3 的换算，在 RViz 里点选若干点位对照显示值，
   确认坐标换算在真实运行中无偏移。这是 Graph 的地基，值得单独验证。

### 建议补做（小改动，闭合本轮遗留）

3. **在 `FitPlane()` 内临时插桩**，打印 `(x, y, angle_, flatness, traversability)`，
   与 `/plane_OccMap` 逐格比对，**严格验证 §10.1 未闭合的定量偏差**。
   建议用独立分支或 `#ifdef`，验证后回退，保持主线源码不变。

### 下一阶段再决定（本轮不做）

4. 若确认需要多维地形特征 → 增发 slope/flatness（§12.7 方案）
5. `LRAE fitplane` vs `elevation_mapping_cupy` 的最终取舍
   —— 本轮按约定只核验了 LRAE 一侧，未做对比

---

## 附录：本轮 12 个问题的回答

| # | 问题 | 回答 |
|---|---|---|
| 1 | Scene 1 是否成功启动？ | ✅ 是。`simulation_scene1.launch`，RTF 0.79 |
| 2 | Scout 是否正常？ | ✅ 是。生成于 (-14.00,-14.04,0.235)，TF 完整，未掉出地图 |
| 3 | LiDAR 点云是否正常？ | ✅ 是。`/velodyne_points` 10 Hz，13471 pts，HDL-32E |
| 4 | fitplane 是否正常运行？ | ✅ 是。`Traversibility_mapping` 稳定输出 5 Hz |
| 5 | **fitplane 实际输入 topic？** | **`/registered_point_cloud`**（map 帧累积点云，非单帧原始点云） |
| 6 | **slope 在哪计算？** | **`plane.cpp:414` `PlaneMap::getAngle()`**，调用于 `plane.cpp:188` |
| 7 | **flatness 在哪计算？** | **`plane.cpp:195-203`**，内联于 `FitPlane()`，均方点面距离 |
| 8 | **traversability 在哪计算？** | **`plane.cpp:205-208`**，`0.8·(a/40)+0.2·(f/0.01)`，超阈饱和为 1 |
| 9 | **最终数据结构？** | **`nav_msgs/OccupancyGrid`** on **`/plane_OccMap`**，frame=`map`，res=0.3 m，5 Hz |
| 10 | **能否按 (x,y) 查询？** | ✅ **能。** O(1) 索引，公式见 §12.3（注意 origin 每帧漂移） |
| 11 | **Graph node terrain_score 最小接口？** | 订阅 `/plane_OccMap` → §12.3 换算 → §12.6 归一化。**零源码改动** |
| 12 | **edge terrain risk 是否易实现？** | ✅ **容易。** 沿线 0.15 m 采样 + mean/max 聚合，约 34 次 O(1) 查询/边 |

---

## 本轮成功标准

| 标准 | 状态 |
|---|---|
| Gazebo uneven terrain 成功运行 | ✅ |
| Scout 正常运行 | ✅ |
| LiDAR 正常发布 | ✅ |
| fitplane 正常处理点云 | ✅ |
| 能看到实际 terrain / traversability 输出 | ✅ |
| 能解释 traversability 的数值含义 | ✅ 值域语义完整（§8），结构性验证通过（§10.2）；逐格定量公式验证未闭合（§10.1） |
| 能找到 slope / flatness / traversability 计算位置 | ✅ 精确到文件+函数+行号（§7） |
| 能明确未来 Graph 如何读取 terrain 数据 | ✅ 含 origin 漂移等真实陷阱（§12） |

**本轮结论：`LiDAR → Traversability` 链路已贯通，接口已明确，可支撑 Graph 基线验证；但因质心未初始化等问题，尚不能把当前数值称为生产级稳定或严格可信。**

遗留一项：地形代价的逐格定量验证（§10.1），已在 §15 给出闭合方案。

---

*数据：`qualification/artifacts/`（stationary、after_move 两组）*
*脚本：`qualification/{env.sh, observe.py, check_regions.py, capture_windows.py, terrain.rviz}`*
*LRAE 源码修改量：0*
