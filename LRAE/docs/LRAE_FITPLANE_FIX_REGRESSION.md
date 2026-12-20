# LRAE FitPlane Center Initialization Fix

本报告记录一次严格限域的数值修复与回归：只初始化 `PlaneMap::FitPlane()` 中的质心累加器，
不修改 traversability 公式、阈值、权重、`terrain_graph` 或探索算法。所有新生成的说明均为中文，
原始结构化证据位于 `qualification/artifacts/fix_regression/`。

## 1. Confirmed Bug

在基线提交 `0907fdf340e272419c240663370d90b38ff7253a` 上重新读取源码，确认问题真实存在：

| 项 | 内容 |
|---|---|
| 文件 | `fitplane/src/plane.cpp` |
| 函数 | `FitPlane::PlaneMap::FitPlane()` |
| 原行号 | 180 |
| 原代码 | `Eigen::Vector3d center;` |
| 首次使用 | 第 181 行直接执行 `center += pt` |

Eigen 固定尺寸向量的默认构造不保证清零，因此这不是风格问题，而是 C++ 未定义数值输入。
污染链路为 `center → A → SVD normal → slope/flatness → traversability`。

## 2. Minimal Code Change

修复分支为 `fix/lrae-fitplane-center-init`，修复提交为
`ada92d26c17492f704a9d409b38b7d53e5d11f28`：

```diff
-        Eigen::Vector3d center;
+        Eigen::Vector3d center = Eigen::Vector3d::Zero();
```

`git diff 0907fdf..ada92d2 -- fitplane/src/plane.cpp` 只有上述一行算法改动。正式版本已用
`catkin_make` 全工作空间重新编译成功；最终源码和 `Traversibility_mapping` 二进制中均无临时
`TERRAIN_DEBUG_SAMPLE`。调试期只加入少量日志以读取内部变量，采集后已完整移除。

## 3. Before Data

复用修复前资格测试数据，而没有为获取更好看的结果重新挑选基线。

### 3.1 静止地图分布

来源：`qualification/artifacts/stationary/observations.json`。

| Metric | Before |
|---|---:|
| known cells | 386 |
| continuous cells（0–98） | 111 |
| 99 cells | 165 |
| 100 cells | 110 |
| continuous mean | 10.2523 |
| continuous max | 35 |

### 3.2 固定位置

来源：`qualification/artifacts/stationary/region_checks.json`。这里的 slope/flatness 是当时对保存点云
做的外部 PCA，仅作为区域语义确认，不能冒充修复前的 `FitPlane()` 内部变量。

| Region | map-frame (x, y) / m | Before cost | 外部 PCA slope | 外部 PCA flatness / m² |
|---|---:|---:|---:|---:|
| A 平地 | (-0.6708, -1.5720) | 5 | 0.0129° | 3.35e-7 |
| B 缓坡 | (2.3292, 2.0280) | 15 | 15.8681° | 2.83e-7 |
| C 陡坡/障碍 | (0.8292, 6.5280) | 100 | 88.5795° | 1.72e-3 |

修复前小移动组为：known 1111、continuous 806、99 为 179、100 为 126、continuous mean
16.5893、max 62。它和本轮移动距离/采集时刻并非严格同步，因此只作量级参考。

## 4. After Data

启动入口、world、Scout spawn 和传感器配置均保持为 `simulation_scene1.launch`。静止组使用统一停止条件：
known cells 至少 350 且 A/B/C 都已知；小移动为发布 `linear.x=0.15 m/s` 约 6 秒后停止。

### 4.1 静止 Before / After

After 来源：`qualification/artifacts/fix_regression/after_stationary.json`。

| Metric | Before | After | 差值 |
|---|---:|---:|---:|
| known cells | 386 | 370 | -16 |
| continuous cells（0–98） | 111 | 108 | -3 |
| 99 cells | 165 | 167 | +2 |
| 100 cells | 110 | 95 | -15 |
| continuous mean | 10.2523 | 6.5741 | -3.6782 |
| continuous max | 35 | 43 | +8 |

总体类别数量相近，但连续代价的均值和最大值发生可见变化。由于两次 Gazebo 采样不能锁定到同一帧
点集，不能把表中每一项差值都归因于一行修复；固定位置和三次内部量更有诊断意义。

| Region | Before cost | After cost | After slope | After flatness / m² |
|---|---:|---:|---:|---:|
| A 平地 | 5 | 0 | 0.0000° | 0 |
| B 缓坡 | 15 | 43 | 三次均值 24.1186° | 三次均值 5.7686e-4 |
| C 陡坡/障碍 | 100 | 100 | 三次均值 87.4022° | 三次均值 1.2769e-3 |

固定平地变化很小，障碍分类不变；缓坡变化明显，说明未初始化质心对中间坡度代价可能有实质影响，
同时该位置本身也对栅格相位和采样点集敏感。

### 4.2 小移动 After

来源：`qualification/artifacts/fix_regression/after_small_movement.json`。

| known | continuous | 99 | 100 | continuous mean | max | A/B/C cost |
|---:|---:|---:|---:|---:|---:|---:|
| 1382 | 1012 | 228 | 142 | 20.9002 | 78 | 0 / 33 / 100 |

移动后地图扩展、连续代价区间正常增加，链路没有因修复而中断。

## 5. Internal Formula Verification

临时 instrumentation 直接记录 `center`、`angle`、`flatness`、`traversability`、膨胀前 cost 和
最终发布 cost。三次独立启动结果分别保存在 `run1_internal_debug.json`、
`run2_internal_debug.json`、`run3_internal_debug.json`。

代表性的第一次运行：

| Region | angle | flatness / m² | 实测 traversability | 公式期望 | 绝对误差 | 膨胀前 cost |
|---|---:|---:|---:|---:|---:|---:|
| A 平地 | 0.0000° | 0 | 0 | 0 | 0 | 0 |
| B 缓坡 | 28.3788° | 6.96114e-4 | 0.581499 | 0.58149828 | 7.2e-7 | 58 |
| C 陡坡 | 87.6296° | 1.10667e-3 | 1 | 1 | 0 | 100 |

对全部三次、每次 13 个记录样本重算：

- `angle < 40` 且 `flatness < 0.01` 时，使用
  `0.8 × angle/40 + 0.2 × flatness/0.01`；
- `angle >= 40` 或 `flatness >= 0.01` 时，输出严格为 1；
- 最大公式绝对误差为 `7.2e-7`，来自日志小数位截断；
- 39/39 个样本的 `int(100 × traversability)` 或阻塞 100 与膨胀前 cost 完全一致。

因此源码公式、内部输出和预发布 cost 已闭合。

## 6. OccupancyGrid Verification

第一次运行额外抽取 10 个有效 cell（`map_0` 至 `map_9`）进行内部值到最终地图值核对：

| 样本 | 内部 traversability | 膨胀前映射 | 最终 `/plane_OccMap` | 解释 |
|---|---:|---:|---:|---|
| map_0–map_4 | 0 | 0 | 99 | 位于 100 障碍八邻域，被既有膨胀逻辑改为 99 |
| map_5–map_9 | 1 | 100 | 100 | 阻塞映射保持 100 |

A/B/C 样本的最终值分别为 0/58/100，与膨胀前值相同。结合地图分布可确认：

- 未计算格保持 `-1`；
- `traversability < 1` 先映射为整数百分比 cost；
- `traversability == 1` 映射为 100；
- 100 的八邻域内，低代价格按原算法膨胀为 99。

所以“内部值→原始 cost→平滑/膨胀→发布值”全链路可解释。必须注意，最终值 99 不能反向解释成
内部 traversability 0.99；本实现里它常由障碍膨胀产生。

## 7. Repeatability

相同 world、spawn、launch 独立重启三次，统计采用总体标准差：

| Region / metric | 三次值 | mean | std | range |
|---|---|---:|---:|---:|
| A slope / ° | 0, 0, 0 | 0 | 0 | 0 |
| A flatness / m² | 0, 0, 0 | 0 | 0 | 0 |
| A cost | 0, 0, 0 | 0 | 0 | 0 |
| B slope / ° | 28.3788, 20.5224, 23.4547 | 24.1186 | 3.2415 | 7.8564 |
| B flatness / m² | 6.96114e-4, 5.41395e-4, 4.93081e-4 | 5.76863e-4 | 8.65991e-5 | 2.03033e-4 |
| B cost | 58, 42, 47 | 49.0 | 6.6833 | 16 |
| C slope / ° | 87.6296, 87.2737, 87.3034 | 87.4022 | 0.1612 | 0.3559 |
| C flatness / m² | 1.10667e-3, 1.41516e-3, 1.30877e-3 | 1.27687e-3 | 1.27945e-4 | 3.0849e-4 |
| C cost | 100, 100, 100 | 100 | 0 | 0 |

A 与 C 分类完全稳定，不再看到由垃圾初值触发的不可解释结果。B 仍有中等波动，不能写成“完全确定”。
三次 B 实际格心 x 坐标相差约 1.76 cm、y 相差约 0.90 cm；`World` 每帧按点云边界重算 origin，
使同一世界查询坐标落入略不同的格心和 5×5 邻域。该剩余变化与点云时序/栅格相位一致，且每次
traversability 都严格由当次 angle/flatness 推出，不再是未初始化内存型随机污染。

## 8. Terrain Graph Regression

没有修改 `terrain_graph`。直接消费修复后的 `/plane_OccMap`，证据为
`terrain_graph_regression.json` 和 `terrain_graph_live_cases.json`：

| 项 | 实测值 |
|---|---:|
| number_of_nodes | 18 |
| number_of_edges | 79 |
| blocked candidate count | 1 |
| graph_build_time_ms | 13.3876 |
| 含 unknown 的有效边 | 67 |
| max unknown_ratio | 0.7742 |
| 发布图内 blocked edge | 0（阻塞候选按设计被拒绝） |

在线四类检查均通过：低风险边正常连接；穿过 100 的候选边被拒绝；部分 unknown 的边按当前策略
保留并携带 `unknown_ratio`；节点风险范围为 0 至 0.7041。节点、边 Marker 接口继续正常发布，
既有 RViz 配置无需修改。确定性单元测试结果为 3 tests、0 errors、0 failures。

本次节点数少于旧基线的 57，是因为记录帧、机器人小移动和已知区域覆盖不同，不是图接口退化；
同一在线阶段后续帧也会随地图变化重建。

## 9. Long-term Update Rate Diagnosis

使用同一次连续运行构造 30/60/120 秒嵌套窗口。完整记录见 `long_term_rates.json`。频率同时给出
墙钟值与仿真时间值；Gazebo RTF 使用 `/clock` 增量计算。Gazebo 自报 performance metric 在启动期
出现大于 1 的异常均值，因此不用于结论。

| 窗口 | Velodyne Hz（wall/sim） | registered Hz（wall/sim） | plane Hz（wall/sim） | registered 点数首→末 | RTF |
|---:|---:|---:|---:|---:|---:|
| 30 s | 7.659 / 10.000 | 3.826 / 4.994 | 3.878 / 5.063 | 7916→11685 | 0.7665 |
| 60 s | 7.683 / 10.000 | 3.838 / 4.995 | 3.856 / 5.019 | 7916→14069 | 0.7682 |
| 120 s | 7.704 / 10.000 | 3.849 / 4.996 | 3.860 / 5.010 | 7916→15041 | 0.7705 |

| 进程 CPU（单核容量口径） | 30 s 累计均值 | 60 s 累计均值 | 120 s 累计均值 | 120 s max |
|---|---:|---:|---:|---:|
| Gazebo | 60.39% | 58.68% | 57.41% | 67.00% |
| sensor_conversion | 15.03% | 18.81% | 26.74% | 44.73% |
| fitplane | 7.41% | 7.50% | 7.31% | 10.93% |

本次 120 秒内没有复现历史约 0.28 Hz：三条链路均稳定，地图紧跟注册点云。模块级定位仍然清楚：

1. LiDAR 仿真时间频率始终 10 Hz，排除 A；
2. Gazebo RTF 约 0.77 且不随窗口恶化，只解释 wall Hz 低于 sim Hz，不解释历史渐进降至 0.28 Hz；
3. `fitplane` CPU 基本恒定在 7.3% 左右，且 map 消息数与 registered 几乎一一对应，不支持 C 为首因；
4. `sensor_conversion/src/slam_output.cpp:116-119` 每 0.2 s 将新扫描追加到
   `exploredAreaCloud`，再对整个累计原始云重新做 VoxelGrid，但没有用降采样结果替换累计原始云；
5. 与此一致，`sensor_conversion` CPU 累计均值从 15.03% 升至 26.74%，而输出点数逐渐饱和。

因此历史长期降速的**首要嫌疑模块是 B：sensor_conversion 的无界原始累计云和全量重复滤波**；
机器人移动时发布累计云和 fitplane 地图范围也会变大，是次级放大因素。旧报告中的 0.28 Hz 不能由本次
120 秒直接复现，所以这里的结论是“源码与趋势支持的模块级定位”，不是已经完成性能修复或严格因果证明。

## 10. Remaining Problems

1. B 缓坡位置仍有 cost range 16 的采样/栅格相位敏感性；质心修复消除了 UB，但没有让输入点集确定化。
2. `World` 按每帧点云 min/max 重建 origin，固定世界坐标对应的实际格心会有厘米级移动。
3. `sensor_conversion` 的累计原始点云无界增长；本轮按要求只诊断，没有优化。
4. 历史 0.28 Hz 未在规定的 120 秒窗口复现；若要做长航程实验，应另做 10–30 分钟移动压力测试。
5. 图当前允许 `unknown_ratio` 高达 0.7742 的边；做真实运动执行前仍需安全门限。
6. Gazebo RTF 约 0.77，墙钟频率天然低于仿真时间频率，评价实时性时必须明确时间口径。

## 11. Final Qualification

| # | 问题 | 结论 |
|---:|---|---|
| 1 | center 未初始化是否真实存在？ | **是。** 基线源码第 180 行默认构造后直接累加。 |
| 2 | 最终修改是否只有这一处？ | **是。** 提交 `ada92d2` 仅一行初始化改动；调试日志已移除。 |
| 3 | 修复后 slope 是否稳定？ | A/C 稳定；B 均值 24.12°、std 3.24°、range 7.86°，仍有中等输入采样敏感性，但无 UB 式异常值。 |
| 4 | flatness 是否稳定？ | A 为 0，C 波动小；B 为 `5.77e-4 ± 8.66e-5 m²`，可重复但非完全恒定。 |
| 5 | traversability 公式是否和源码输出严格一致？ | **是。** 最大误差 7.2e-7（日志舍入），39/39 个预发布 cost 精确一致。 |
| 6 | `/plane_OccMap` 是否正确反映内部 traversability？ | **是。** 百分比映射、100 阻塞、99 膨胀和 -1 unknown 的处理均闭合。 |
| 7 | 修复前后 terrain 数值变化大不大？ | 分布量级相近；平地小、障碍不变，缓坡由 15 到 after 33–58，属于明显变化。 |
| 8 | terrain_graph 是否仍正常？ | **是。** 在线图、典型边、Marker 接口和 3/3 单元测试通过。 |
| 9 | 长期低刷新率主要原因是什么？ | 120 秒未复现 0.28 Hz；最可能首因是 `sensor_conversion` 无界累计原始云的反复全量滤波，不是 LiDAR 或 graph。 |
| 10 | 是否可以放心进入 Frontier + Exploration Utility？ | **可以进入仿真中的 Frontier/Utility 接口开发，但不是“无需约束地放心执行”。** 应同时记录/限制 unknown edge，并把长时移动压力测试和累计云优化列为进入长航程或实机前置项。 |

最终判定：center 初始化修复本身通过；内部公式、发布映射和下游图接口均通过。前端已从“存在明确 UB”
提升为“数值来源可解释、主要类别可重复”，但缓坡边界敏感性和长期累计云问题仍须在后续工程阶段显式管理。
本轮按要求到此停止，不实现 Frontier。
