# Scout 控制器执行链修复与闭环回归报告

> 核验日期：2026-09-19  
> 工作空间：`/home/ni/SYX/LRAE`  
> 分支：`benchmark/greedy-terrain-v1`  
> 修复提交：`27fa629`（`fix(benchmark): restore Scout controller execution chain`）  
> 基线：`Greedy-Terrain-v1`（算法与参数未修改）

> **后续状态（2026-09-20）：修复后的 4 场景 × 3 次 × 300 s 正式 benchmark 已完成，**
> **12/12 run 均为 VALID。最终结果见 `GREEDY_TERRAIN_CROSS_SCENE_BENCHMARK.md`。**

## 1. 结论

上一轮跨场景 benchmark 的 Scout 执行链阻塞已经修复，并完成了从插件解析到真实闭环运动的分层验收：

1. 本地 `ros_controllers` overlay 能被 ROS/pluginlib 正确发现；
2. ROS Noetic 节点固定使用系统 Python 3.8，而不是交互式 Shell 中的 Conda Python 3.11；
3. Scout 的 5 个控制器均能加载并进入 `running`；
4. 手动发送 `0.25 m/s × 20 s` 后实测位移 **4.248 m**，超过 2.5 m 验收门槛；
5. Scene 1 的 120 s Greedy 闭环回归实际行驶 **7.495 m**，到达 **4/6** 个正式计时窗口内选择的目标；
6. Scene 2、3、4 的短回归均通过基础设施和控制器门禁；Scene 4 实际行驶 **6.391 m** 并到达 **2/3** 个目标。
7. 后续 120 s 资格测试确认 Scene 2 可以正常探索；Scene 3 则在 124 个 Greedy 帧中全部返回 `all candidates unreachable`。

因此，原来的“控制器未加载、机器人无法前进”问题已经关闭。Scene 2、3 短窗口内没有合格目标是冻结基线的候选可达性结果，不是控制器故障，不能再与执行链问题混为一谈。

## 2. 根因

### 2.1 原始正式 run 的直接根因：遗漏控制器 overlay

失败 run 的日志给出了判定性错误：

```text
Could not load controller 'scout_state_controller' because controller type
'joint_state_controller/JointStateController' does not exist.

Could not load controller 'scout_motor_*_controller' because controller type
'velocity_controllers/JointVelocityController' does not exist.
```

系统 `/opt/ros/noetic` 中没有这两个控制器运行时包，但仓库准备的本地 overlay 中实际存在：

```text
/home/ni/SYX/lrae_ws/ros_overlay/opt/ros/noetic/share/joint_state_controller
/home/ni/SYX/lrae_ws/ros_overlay/opt/ros/noetic/share/velocity_controllers
/home/ni/SYX/lrae_ws/ros_overlay/opt/ros/noetic/lib/libjoint_state_controller.so
/home/ni/SYX/lrae_ws/ros_overlay/opt/ros/noetic/lib/libvelocity_controllers.so
```

上一版 `terrain_graph/scripts/benchmark_env.sh` 没有把该 overlay 加入
`CMAKE_PREFIX_PATH`、`ROS_PACKAGE_PATH` 和 `LD_LIBRARY_PATH`。因此
`gazebo_ros_control` 能建立 controller manager，却无法通过 pluginlib 加载任何 Scout 控制器。

### 2.2 第二个可复现性缺陷：继承 Conda Python 3.11

补入 overlay 后，在当前交互式 Shell 中又复现出：

- `spawn_model` 与 `controller_spawner` 各占满一个 CPU 核；
- 两个节点不完成正常注册；
- Scout 模型和 controller manager 服务不能按期出现。

进程核验显示两个脚本实际使用：

```text
/home/ni/anaconda3/bin/python3.11
```

而 ROS Noetic 本机组件使用 Ubuntu 20.04 的系统 Python 3.8。两个 ROS 脚本的 shebang 都是
`/usr/bin/env python3`，如果 benchmark 环境继承 Conda 在前的 `PATH`，解释器就会随启动终端变化。

已有资格核验环境本来就显式固定系统工具链；benchmark 环境遗漏了这一点。修复后固定：

```text
PATH=/opt/ros/noetic/bin:/usr/local/bin:/usr/bin:/bin
python3=/usr/bin/python3
```

并先清空继承的 `LD_LIBRARY_PATH`，再按顺序叠加 ROS、catkin devel 与本地控制器 overlay，避免 Conda 动态库污染 Gazebo/ROS。

### 2.3 不是根因的现象

- world 中的 `Non-unique names detected` 在可正常运行的场景中同样存在，不是本次控制器失败根因；
- Gazebo 复杂场景下偶尔会在实体已进入 world 后报告 spawn service timeout；本轮以 world 中存在 `scout/`、真实里程计到达、5 个控制器均 `running` 和实测位移作为结果门禁，不再仅依据 spawn 脚本退出文本判断；
- Greedy、Terrain Graph、Execution Manager、local planner 参数没有变化。

## 3. 修改内容

### 3.1 `terrain_graph/scripts/benchmark_env.sh`

- 固定 ROS Noetic 系统 `PATH`；
- 清除继承的 `LD_LIBRARY_PATH` 后重新叠加所需路径；
- 加入本地 `ros_controllers` overlay 的 prefix、share 和 lib 路径。

### 3.2 `terrain_graph/scripts/run_greedy_benchmark.py`

新增正式计时前的控制器硬门禁：

- 调用 `/controller_manager/list_controllers`；
- 要求 state controller 与 4 个轮速 controller 全部为 `running`；
- 未满足时把 run 判为基础设施错误，不允许进入正式计时；
- 每个 run 保存 `controller_status_ready.txt`、`controller_types_ready.txt`，并把控制器状态写入 `run_metadata.json`。

这修复了旧 dry-run 只检查 topic/消息存在、却没有验证底盘可执行的问题。

### 3.3 `terrain_graph/scripts/diagnose_manual_drive.py`

- 就绪条件从“topic 名称已出现”改为“收到真实里程计且 5 个控制器均为 `running`”；
- 增加仿真进程提前退出检测和墙钟超时；
- 默认要求实测位移至少达到理论位移的 50%；
- 验收失败返回非零退出码，并保留 JSON 与日志证据。

### 3.4 `terrain_graph/scripts/run_cross_scene_benchmark.py`

协议元数据明确记录：正式计时要求 5 个 Scout 控制器全部运行。

## 4. 分层验收结果

### 4.1 静态与单元测试

| 项目 | 结果 |
|---|---|
| `benchmark_env.sh` 语法 | 通过 |
| 3 个 Python 脚本 `py_compile` | 通过 |
| `git diff --check` | 通过 |
| terrain_graph 单元测试 | **47 passed** |
| `rospack find joint_state_controller` | 通过 |
| `rospack find velocity_controllers` | 通过 |
| pluginlib XML 注册 | 两个插件均可见 |
| 控制器动态库依赖 | 无 `not found` |

### 4.2 Scene 1 手动驱动判定

命令条件：只启动仿真，不启动 Greedy/local planner，向 `/cmd_vel` 发送
`linear.x=0.25 m/s`，持续 20 s。

| 指标 | 结果 |
|---|---:|
| 理论位移 | 5.000 m |
| 最低验收位移（50%） | 2.500 m |
| 实测位移 | **4.248 m** |
| 理论位移达成率 | **84.95%** |
| yaw 变化 | 0.224 rad |
| 5 个控制器 | **全部 running** |
| `actuation_works` | **true** |

证据：

```text
terrain_graph/artifacts/actuation_repair/manual_drive_scene1_v2/manual_drive.json
terrain_graph/artifacts/actuation_repair/manual_drive_scene1_v2/sim.log
```

### 4.3 Scene 1：120 s Greedy 闭环回归

| 指标 | 结果 |
|---|---:|
| run status | **VALID** |
| termination | TIME_LIMIT |
| 仿真时长 | 121 s |
| 实际行驶距离 | **7.495 m** |
| known area gain | **242.190 m²** |
| 正式窗口选择目标 | 6 |
| reached | **4** |
| cancelled | 2 |
| failed / timeout | **0 / 0** |
| reach rate | **66.67%** |
| 非零线速度采样行 | **24 / 122** |
| 最大线速度 | 0.260 m/s |
| smoke pass | **true** |

两个取消事件均为 `TARGET_DISAPPEARED`；它们属于在线地图变化下的目标失效，不是控制器失败。

证据：

```text
terrain_graph/artifacts/actuation_repair/closed_loop_regression/
  smoke/scene1/controller_repair_120s/
```

### 4.4 Scene 2～4：各 30 s 跨场景短回归

三个 run 均在正式计时前记录了 5 个控制器全部 `running`，并以 `TIME_LIMIT` 正常结束。

| Scene | 基础设施 | 探索结果 | 行驶距离 | known gain | 目标结果 |
|---:|---|---|---:|---:|---|
| 2 | **VALID** | NO_VALID_TARGET_IN_WINDOW | 0.031 m | 13.950 m² | 0 selected |
| 3 | **VALID** | NO_VALID_TARGET_IN_WINDOW | 0.017 m | 0.270 m² | 0 selected |
| 4 | **VALID** | PRODUCED_VALID_TARGETS | **6.391 m** | **164.790 m²** | 3 selected / 2 reached |

Scene 2 后段 Greedy 原因主要为 `all candidates unreachable`；Scene 3 为已知的狭长可通行区与图不连通问题。二者均应作为冻结基线的场景结果保留，不能通过调参或偷换出生点来伪装成通过。

证据：

```text
terrain_graph/artifacts/actuation_repair/cross_scene_smoke/
```

### 4.5 Scene 2、Scene 3：各 120 s 正式 benchmark 前资格测试

30 s 短窗口不足以判断 Scene 2，因此在修复提交 `27fa629`、干净工作区和完全相同的冻结参数下，
又串行运行了 Scene 2、Scene 3 各一次 120 s。两次运行均通过控制器、传感器、Graph、Greedy、
local planner 和参数冻结门禁，均以 `TIME_LIMIT` 正常结束。

| Scene | 基础设施 | 探索结果 | 行驶距离 | known gain | selected / reached | failed / timeout |
|---:|---|---|---:|---:|---:|---:|
| 2 | **VALID** | **PRODUCED_VALID_TARGETS** | **5.616 m** | **208.440 m²** | **4 / 2** | **0 / 0** |
| 3 | **VALID** | NO_VALID_TARGET_IN_WINDOW | 0.065 m | 3.780 m² | 0 / 0 | 0 / 0 |

Scene 2 在正式窗口早期进入 `EXECUTING`，最终 4 个计入窗口的目标中到达 2 个、取消 2 个，
`smoke_pass=true`。这说明此前 30 s 的 0 selected 只是短窗口现象，Scene 2 可以纳入正式 benchmark。

Scene 3 的证据具有确定性：

- 5 个 Scout 控制器全部为 `running`；
- 传感器、plane、informative graph、Greedy 和 local planner 更新频率均通过门槛；
- Graph 在窗口末期仍只有 **2 nodes / 0 edges / 0 execution-safe edges**；
- 124 个候选排序帧全部为 `all candidates unreachable`；
- goal-cycle CSV 只有表头，没有任何 selected target。

因此 Scene 3 的失败类别是冻结配置下的图连通性/候选可达性失败，不是运行环境或执行器失败。

证据：

```text
terrain_graph/artifacts/actuation_repair/qualification_120s/scene2/run01/
terrain_graph/artifacts/actuation_repair/qualification_120s/scene3/run01/
```

## 5. 与旧失败 run 的关系

旧目录 `terrain_graph/artifacts/cross_scene_benchmark/scene1/run01`、`run02` 必须继续保留，
但它们是在 5 个控制器全部加载失败的环境中产生，只能作为缺陷证据，不能纳入修复后的性能统计。

正式跨场景 benchmark 必须写入一个新目录，不能复用或覆盖旧 run。建议目录：

```text
terrain_graph/artifacts/cross_scene_benchmark_controller_fixed/
```

## 6. 当前判定与下一步

### 已关闭

- Scout 控制器类型不可见；
- 5 个控制器加载失败；
- 手动 `/cmd_vel` 无法驱动车体；
- benchmark 没有执行器就绪门禁；
- benchmark 解释器受启动 Shell/Conda 环境影响。

### 本报告完成时尚未执行、现已在后续完成

- 300 s × 12 个正式 run 已在新目录中完成；
- Scene 3 的正式结果为 1/3 run 产生有效目标、2/3 run 全程 `all candidates unreachable`。

执行链修复已经通过完整正式 benchmark 验证。Scene 3 保持原出生点，其无目标 run 与成功 run 均已作为真实结果保留；没有在观察结果后修改实验协议。

**推荐方案：保持当前出生点和参数不变，继续正式 12-run benchmark，将 Scene 3 的无可达目标作为基线跨场景泛化失败如实报告。** 这样不会在看到结果后改变实验设置，也最有利于保证审计可信度。

## 7. 复现命令

```bash
cd /home/ni/SYX/LRAE
source terrain_graph/scripts/benchmark_env.sh

# 手动驱动验收
python3 terrain_graph/scripts/diagnose_manual_drive.py \
  --scene 1 --linear 0.25 --drive-seconds 20 \
  --min-displacement-ratio 0.5 \
  --output terrain_graph/artifacts/actuation_repair/manual_drive_scene1_v2

# Scene 1 闭环回归
python3 terrain_graph/scripts/run_greedy_benchmark.py \
  --scene 1 --run-id controller_repair_120s --duration 120 --mode smoke \
  --startup-timeout-wall 240 \
  --output-root terrain_graph/artifacts/actuation_repair/closed_loop_regression

# 修复后的正式跨场景 benchmark（新目录，不覆盖旧失败 run）
python3 terrain_graph/scripts/run_cross_scene_benchmark.py \
  --duration 300 --runs-per-scene 3 --scenes 1,2,3,4 \
  --output-root terrain_graph/artifacts/cross_scene_benchmark_controller_fixed \
  --startup-timeout-wall 300 --resource-interval 2 --settle-seconds 20
```

`terrain_graph/artifacts/` 已被 `.gitignore` 排除；原始 ROS/Gazebo 日志和大体积 CSV 只保留在本地，报告与修复代码进入 Git。
