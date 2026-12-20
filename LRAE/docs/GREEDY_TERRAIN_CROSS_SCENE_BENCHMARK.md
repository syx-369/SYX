# Greedy-Terrain-v1 跨场景正式 Benchmark

> 报告日期：2026-09-20  
> 实验时间：2026-09-19 21:49～23:27（Asia/Shanghai）  
> 工作空间：`/home/ni/SYX/LRAE`  
> 分支：`benchmark/greedy-terrain-v1`  
> 实验提交：`0fe3c911d22bc230960c304f1d43102d0989c3d9`  
> manifest SHA-256：`67419089cac38c10620ae633b15c65310f5602d213f6fa02a699f7b9eaf38fc2`

## 1. 结论

修复 Scout 控制器执行链后，`Greedy-Terrain-v1` 已完成 Scene 1～4 各 3 次、共 12 次、
每次 300 s 仿真时间的正式闭环 benchmark：

- **12/12 run 基础设施有效**，全部以 `TIME_LIMIT` 正常结束；
- **10/12 run 产生有效目标**；仅 Scene 3 的 run02、run03 全程无可达目标；
- 共选择 **83** 个目标：到达 **52** 个、取消 **29** 个、时间上限仍 active **2** 个；
- **0 planner failure、0 timeout、0 controller failure**；
- 总体到达比例为 **52/83 = 62.65%**；
- terrain-aware 决策相对 Frontier-only 在 **1448/2367 = 61.17%** 的可比较帧中不同，
  相对 Distance-aware 在 **1185/2367 = 50.06%** 的可比较帧中不同；
- Scene 3 呈现明显双峰：1 次成功长距离探索，2 次完整窗口无目标。这是当前冻结基线最重要的
  跨场景稳定性问题，不能被场景均值掩盖。

据此，`Greedy-Terrain-v1` 已经可以作为后续方法的**正式工程基线**。它证明了 terrain term
确实显著改变目标决策，并给出了可重复的闭环测量协议；但本实验没有闭环执行 Frontier-only 或
Distance-aware，因此**不能声称 terrain-aware 的探索性能优于这两个方法**。

## 2. 实验协议

协议原文保存在：

```text
terrain_graph/artifacts/cross_scene_benchmark_controller_fixed/benchmark_protocol.json
```

固定设置如下：

- 场景顺序严格为 Scene 1 → 2 → 3 → 4；
- 每个场景 3 次独立运行，共 12 次；
- 每次在所有 READY 门禁通过后计时 300 s 仿真时间；
- 每个 run 独立重启 roscore、Gazebo、Scout、terrain frontend、Graph、Greedy、manager 和 local planner；
- run 之间清理全部 ROS/Gazebo 进程并冷却 20 s；
- 严格串行，不并行占用 Gazebo；
- Scene 3 保持原出生点 `(-18, -20, 0.5)`，未因资格测试无目标而修改；
- 上游没有暴露随机种子，记录为 `random_seed_supported=false`；
- Gazebo 使用无界面模式，避免图形渲染影响资源与时序；
- Frontier-only 与 Distance-aware 仅作同帧离线反事实，不进行闭环控制。

正式计时必须同时满足：

1. `/clock`、真实里程计和 `/plane_OccMap` 有数据；
2. Scout 的 state controller 与 4 个轮速 controller 全部为 `running`；
3. Informative Graph、Greedy 和 local planner 均产生更新；
4. 36 项运行时参数与冻结 manifest 一致。

## 3. 数据有效性审计

| 审计项 | 结果 |
|---|---|
| run 数量 | **12** |
| 基础设施有效 | **12/12** |
| 正常达到固定时限 | **12/12** |
| Git commit 一致 | **12/12：`0fe3c91`** |
| 启动时工作区干净 | **12/12** |
| manifest 一致 | **12/12** |
| 冻结参数检查 | **12/12 通过，0 mismatch** |
| 5 个 Scout 控制器 running | **12/12** |
| controller/import/crash 错误扫描 | **0 命中** |
| run 后环境清理 | **12/12 clean** |
| 单元测试 | **47 passed** |

9 个 run 的正式窗口恰为 300 s，3 个因 1 Hz 采样边界为 301 s；不存在提前终止或人为挑选 run。

## 4. 逐 Run 结果

`selected` 包含正式窗口内选择的目标；`active` 表示达到时间上限时仍在执行，不计为失败或取消。

| Scene | Run | 结果 | known gain / m² | 行驶 / m | selected | reached | cancelled | active |
|---:|---|---|---:|---:|---:|---:|---:|---:|
| 1 | run01 | 有效目标 | 389.52 | 18.08 | 8 | 3 | 5 | 0 |
| 1 | run02 | 有效目标 | 396.72 | 19.36 | 6 | 5 | 1 | 0 |
| 1 | run03 | 有效目标 | 433.53 | 52.16 | 8 | 7 | 1 | 0 |
| 2 | run01 | 有效目标 | 368.46 | 18.43 | 5 | 4 | 1 | 0 |
| 2 | run02 | 有效目标 | 185.94 | 4.69 | 5 | 1 | 3 | 1 |
| 2 | run03 | 有效目标 | 289.98 | 15.54 | 6 | 5 | 1 | 0 |
| 3 | run01 | 有效目标 | 591.84 | 48.75 | 14 | 8 | 5 | 1 |
| 3 | run02 | **无可达目标** | 9.09 | 0.16 | 0 | 0 | 0 | 0 |
| 3 | run03 | **无可达目标** | 9.18 | 0.16 | 0 | 0 | 0 | 0 |
| 4 | run01 | 有效目标 | 299.70 | 14.91 | 9 | 4 | 5 | 0 |
| 4 | run02 | 有效目标 | 367.83 | 20.14 | 9 | 6 | 3 | 0 |
| 4 | run03 | 有效目标 | 379.26 | 38.62 | 13 | 9 | 4 | 0 |

所有逐 run 字段及证据路径见：

```text
terrain_graph/artifacts/cross_scene_benchmark_controller_fixed/cross_scene_runs.csv
```

## 5. 场景级统计

以下为 3 次独立 run 的均值 ± 总体标准差。到达比例同时给出“所有 selected 汇总”的比例，
避免 Scene 3 两个 0-target run 的未定义比例被错误纳入普通平均。

| Scene | 有目标 run | known gain / m² | 行驶 / m | 时间效率 / m²/s | 总 reached/selected |
|---:|---:|---:|---:|---:|---:|
| 1 | 3/3 | **406.59 ± 19.27** | **29.86 ± 15.77** | **1.354 ± 0.062** | **15/22 = 68.18%** |
| 2 | 3/3 | **281.46 ± 74.76** | **12.89 ± 5.91** | **0.936 ± 0.250** | **10/16 = 62.50%** |
| 3 | **1/3** | **203.37 ± 274.69** | **16.36 ± 22.90** | **0.678 ± 0.916** | **8/14 = 57.14%** |
| 4 | 3/3 | **348.93 ± 35.12** | **24.56 ± 10.17** | **1.163 ± 0.117** | **19/31 = 61.29%** |

跨场景 macro average（先求场景均值、再令四个场景等权）：

- known area gain：**310.09 m²/run**；
- 行驶距离：**20.92 m/run**；
- 时间效率：**1.033 m²/s**；
- 每个 run 平均选择 **6.92** 个目标、到达 **4.33** 个目标；
- 只在比例有定义的 run 上计算时，场景等权 reach-rate macro mean 为 **61.95%**。

不报告 coverage percentage，因为没有可靠的场景总可覆盖面积定义。known area gain 也不能单独代表
有效探索，必须与位移和目标到达联合解释。

## 6. Scene 3：稳定性瓶颈

Scene 3 是本轮最重要的发现：相同提交、参数、world 和出生点下，结果呈明显双峰。

### run01：约 90 s 后建立连通

- 前约 90 s 没有有效目标；
- 随后 Graph 建立可执行连通，最终达到 **105 nodes / 643 edges**；
- 行驶 **48.75 m**，known gain **591.84 m²**；
- 选择 14 个目标，到达 8 个。

### run02、run03：完整 300 s 无连通

- 两次均持续 `all candidates unreachable`；
- 末期 Graph 均只有 **2 nodes / 0 edges**；
- 两次均 0 selected，位移约 0.16 m；
- 它们的控制器、传感器、Graph/Greedy 更新频率和参数检查全部正常，因此不是 invalid run。

所以不能把 Scene 3 简单描述为“永久无解”，也不能用 run01 证明其稳定可用。更准确的结论是：
**当前前端/Graph 在 Scene 3 出生区域存在明显的冷启动连通性不稳定，3 次中只有 1 次跨过了连通性启动门槛。**
微小仿真时序或初始观测差异是可能因素，但本轮数据尚不足以确定因果机制。

距离效率在两个无目标 run 中会因“极小位移作分母”虚高到约 56 m²/m，因此 Scene 3 的
`area/distance` 场景均值没有实际解释价值，应优先看有目标 run 比例、绝对面积和绝对位移。

## 7. 目标结果与失败类型

12 个 run 合计：

| 结果 | 数量 | 占 selected 比例 |
|---|---:|---:|
| Reached | **52** | **62.65%** |
| Cancelled | **29** | **34.94%** |
| Active at time limit | **2** | **2.41%** |
| Failed | **0** | **0%** |
| Timeout | **0** | **0%** |

29 次取消全部分类为 `TARGET_DISAPPEARED`，具体原因包括目标消失、变为 visited、
execution-safe path 消失或 Greedy 目标失效。这些取消属于在线地图更新下的目标生命周期，
不等于控制器加载失败或 planner failure；但 34.94% 的取消占比仍表明目标稳定性有改进空间。

## 8. Terrain 项对决策的影响

在 2367 个可进行同帧反事实比较的 Graph 帧中：

| 对照 | 不同决策帧 | 帧级改变比例 | 改变目标事件 |
|---|---:|---:|---:|
| Frontier-only | 1448 | **61.17%** | 42/145 |
| Distance-aware | 1185 | **50.06%** | 10/145 |

这能支持的结论是：**terrain risk term 对目标排序和目标选择具有实质影响，不是数值上存在但决策上失效的项。**

不能支持的结论是：terrain-aware 的覆盖效率或成功率优于 Frontier-only/Distance-aware。
原因是后两者没有在相同场景中真正闭环执行，离线反事实无法反映它们改变机器人轨迹后的地图分布。

## 9. Terrain 安全性

- 10 个产生目标的 run 中，最大实际执行路径风险为 **0.6020**；
- 冻结阈值 `max_target_terrain_risk=0.8`，没有执行超过阈值的路径；
- Scene 3 成功 run 和 Scene 4 的路径风险均较低（最大约 0.051）；
- Scene 1、2 出现更高风险路径，最高值来自 0.602 左右，但仍在冻结阈值内。

这些结果证明阈值约束在本轮运行中得到遵守，但不能等价为真实机器人安全保证。

## 10. Runtime Health

| Scene | Gazebo RTF | gzserver CPU | gzserver RSS |
|---:|---:|---:|---:|
| 1 | 0.778 ± 0.004 | 53.54% | 1594.1 MiB |
| 2 | 0.798 ± 0.001 | 52.15% | 1560.1 MiB |
| 3 | 0.605 ± 0.005 | 64.10% | 1786.9 MiB |
| 4 | 0.591 ± 0.002 | 62.07% | 1866.2 MiB |

- 最低 run 平均 RTF 为 **0.589**，全部高于有效性门槛 0.2；
- Velodyne 全程约 10 Hz，Graph/Greedy 约 1 Hz；
- gzserver RSS 最大相对增长仅 **0.045%**，300 s 内未观察到 Gazebo 内存失控；
- registered cloud/Plane 在部分 run 后半段下降，最差约 **-18.17%**；
- `sensor_conversion` CPU 在所有长 run 后半段明显增加，最明显 run 达到前半段的约 4.40 倍。

因此 300 s 窗口内运行稳定，但 `sensor_conversion` 的长期 CPU 增长和 registered cloud 频率衰减
应作为后续独立工程问题保留；它不应通过修改本轮冻结算法参数来掩盖。

## 11. 图表与数据入口

聚合结果：

- `terrain_graph/artifacts/cross_scene_benchmark_controller_fixed/cross_scene_runs.csv`
- `terrain_graph/artifacts/cross_scene_benchmark_controller_fixed/cross_scene_summary.csv`
- `terrain_graph/artifacts/cross_scene_benchmark_controller_fixed/cross_scene_failures.csv`
- `terrain_graph/artifacts/cross_scene_benchmark_controller_fixed/cross_scene_degradation.csv`
- `terrain_graph/artifacts/cross_scene_benchmark_controller_fixed/cross_scene_aggregate.json`

图表：

- `charts/known_area_gain.png`
- `charts/area_gain_per_meter.png`
- `charts/goal_outcomes.png`
- `charts/terrain_change_ratio.png`
- `charts/runtime_health.png`

每个 run 目录还包含原始 runtime、goal cycles、candidate rankings、资源采样、参数快照、控制器状态、
版本信息和 ROS/Gazebo 日志。`terrain_graph/artifacts/` 已被 `.gitignore` 排除，原始证据保留在本机，
本报告进入 Git。

## 12. 能证明与不能证明什么

### 能证明

- `Greedy-Terrain-v1` 在四个场景中均可完成基础设施健康的 300 s 闭环运行；
- Scout 控制器修复稳定，12 次独立重启均成功；
- Scene 1、2、4 的三次 run 均能产生有效目标；
- Scene 3 存在严重的连通性启动不稳定，成功产生目标的经验比例为 1/3；
- terrain 项显著改变决策；
- 当前阈值下没有执行超出 0.8 风险阈值的路径；
- 300 s 内 Gazebo 资源稳定，但传感器转换链存在后半段 CPU 增长。

### 不能证明

- terrain-aware 优于 Frontier-only、Distance-aware 或其他探索方法；
- 任何统计显著性——每场景只有 3 次且没有固定随机种子；
- coverage percentage 或完整覆盖时间；
- Scene 3 的成功概率精确为 1/3；这只是本协议下 3 次观测；
- 仿真路径风险可直接代表真实机器人安全性。

## 13. 下一步建议

1. 将本报告作为 `Greedy-Terrain-v1` 正式 baseline，不再重跑或挑选结果；
2. 优先分析 Scene 3 的 Graph 冷启动双峰，比较成功/失败 run 的早期点云、可通行栅格和首批节点/边；
3. 单独分析 `TARGET_DISAPPEARED` 占比，避免把动态目标取消误当成 planner failure；
4. 对 `sensor_conversion` 做长时性能剖析，但保持 baseline 数据不变；
5. 若进入新方法实验，沿用相同 4×3×300 s 协议，并真正闭环执行对照方法，才能形成方法优劣结论。

当前 IDE 中较早的 `terrain_graph/artifacts/benchmark/benchmark_summary.csv` 不是本轮修复后的正式跨场景结果；
本轮权威 run 级入口是 `cross_scene_benchmark_controller_fixed/cross_scene_runs.csv`。
