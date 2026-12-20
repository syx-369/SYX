# LRAE Scene 2–4 Gazebo Repair

> 核验日期：2026-09-19
>
> 工作空间：`/home/ni/SYX/LRAE`
>
> 修复分支：`fix/lrae-scene-assets-2-4`
>
> 修复提交：`e233be5`（`fix(simworld): qualify local assets for scenes 2-4`）
>
> 结论：Scene 1–4 的最终统一 dry-run smoke 均为 **A/B/C/D PASS**。Scene 2–4 已具备进入统一正式 benchmark 的基础设施条件，但本轮没有执行正式闭环探索或产生跨场景性能结论。

## 1. Goal

本轮只修复并核验 LRAE Scene 2、3、4 的 Gazebo 场景资产与启动链路，严格按 Scene 2 → Scene 3 → Scene 4 串行处理；每完成一个场景，立即回归 Scene 1。

资格测试分为四层：

- A / Gazebo：`/clock`、world properties、spawn 与 physics 服务正常；
- B / Robot：Scout 已生成，`map -> base_link` TF、odometry、LiDAR 正常；
- C / Terrain：registered cloud 与 `/plane_OccMap` 正常；
- D / Exploration frontend：Terrain Graph、Frontier、Greedy target 和 local planner path 正常。

所有运行均使用 `enable_execution:=false`，并验证 `/stop=2`，因此机器人没有进入自动目标执行。本轮没有运行正式 benchmark、没有训练模型、没有调参。

## 2. Frozen Algorithm Baseline

算法基线仍为 `Greedy-Terrain-v1`：

- 原冻结 Git HEAD：`ada92d26c17492f704a9d409b38b7d53e5d11f28`；
- manifest：`terrain_graph/config/greedy_terrain_v1_manifest.json`；
- manifest SHA-256：`67419089cac38c10620ae633b15c65310f5602d213f6fa02a699f7b9eaf38fc2`；
- 17 个冻结关键文件重新计算后为 `0 mismatch`；
- 正确设置 `PYTHONPATH=terrain_graph/src` 后，单元测试为 `47 passed`。

本轮没有修改 Graph 构图语义、Frontier、Greedy score、Execution Manager、FitPlane 算法、local planner 控制律或任何冻结参数。修复提交位于冻结算法提交之后，但算法 manifest 仍完整匹配。

## 3. Original Failure Summary

原 benchmark 中：

| Scene | 原等待上限 | 原结果 | 原失败层级 |
|---:|---:|---|---|
| 1 | 20 s smoke / 120 s 正式运行 | PASS | 无 |
| 2 | 约 185 s 墙钟 | INVALID / INFRASTRUCTURE_ERROR | Gazebo world/model 加载 |
| 3 | 240 s 墙钟 | INVALID / INFRASTRUCTURE_ERROR | Gazebo world/model 加载 |
| 4 | 240 s 墙钟 | INVALID / INFRASTRUCTURE_ERROR | 更早的 Gazebo world 加载 |

Scene 2–4 当时均未得到可用 `/clock`、odometry 或 terrain map，所以失败发生在算法链路之前，不能归因于 Graph、Greedy 或 local planner。

## 4. Common Asset Audit

新增 `simworld/tools/audit_scene_assets.py`，解析四个 world 中的：

- 内联 model 与 include；
- 所有 `model://`、`file://` URI；
- 本地解析路径、来源、存在性和文件大小；
- 重复顶层实例名；
- link 内 visual/collision 同名冲突；
- world/plugin 声明。

统一清单位于：

- `simworld/qualification/scene_repair/scene_assets_manifest.csv`；
- `simworld/qualification/scene_repair/scene1_asset_inventory.txt`；
- `simworld/qualification/scene_repair/scene2_asset_inventory.txt`；
- `simworld/qualification/scene_repair/scene3_asset_inventory.txt`；
- `simworld/qualification/scene_repair/scene4_asset_inventory.txt`。

最终共检查 55 个唯一场景资产 URI，缺失数为 0。资产来源为仓库 `simworld/models`、本地 `supplementary_models`、本地 `osrf_models` 以及 Gazebo 11 share 目录。修复不依赖在线模型下载。

原 `/home/ni/SYX/lrae_ws/osrf_models` 使用 sparse checkout，只检出了 `pine_tree`。所需模型对象实际上已存在于本地 Git 仓库的 commit `8163eb4`，因此新增 `prepare_lrae_gazebo_assets.sh` 从本地对象扩展 sparse checkout，不访问网络。

## 5. Scene 2 Diagnosis

实际 world 为 `simworld/worlds/map_scene_2.world`，大小 35,925 bytes，包含 20 个内联模型、0 个 include。XML/SDF 可解析，没有重复的顶层 model instance name。

修复前未解析的 URI 共 6 个：

- `grey_wall/materials/scripts`；
- `grey_wall/materials/textures`；
- `oak_tree/materials/scripts`；
- `oak_tree/materials/textures`；
- `oak_tree/meshes/oak_tree.dae`；
- `suv/meshes/suv.obj`。

最小 world-only 复现中，ROS `/gazebo` 节点可以注册，但 `/clock` 和核心 physics/spawn/world 服务迟迟不可用；退出时 Gazebo 显示正在从默认在线 model database 获取模型。环境中的空 `GAZEBO_MODEL_DATABASE_URI` 并没有让缺失资产变成本地硬失败，而是触发了默认数据库回退等待。

## 6. Scene 2 Root Cause

Scene 2 的根因是 **OSRF 模型 sparse checkout 不完整，world 引用的本地模型文件缺失，Gazebo 转入在线模型数据库回退并阻塞 world 加载**。

`Non-unique names detected` 不是根因。修复前 Scene 2 有 10 条这类 link 子元素警告；补齐资产后警告仍存在，但 `/clock`、服务与完整 A–D 链路均正常。可运行的 Scene 1 同样有 23 条此类警告。

## 7. Scene 2 Minimal Fix

没有改写 Scene 2 world。只从本地 `osrf_models` Git 对象检出：

- `oak_tree`；
- `suv`；
- `grey_wall`。

修复后 18 个唯一资产 URI 全部可在本地解析。该方案不改变模型 pose、scale、collision、terrain geometry 或机器人出生点。

## 8. Scene 2 Smoke Result

Scene 2 分层测试与最终统一测试均通过。最终统一测试数据：

- A/B/C/D：`PASS/PASS/PASS/PASS`；
- 首个 `/clock`：2.390 s 墙钟；
- 首个有效 Terrain Graph：28.581 s 墙钟；
- dry-run 窗口实际推进：21.028 s 仿真时间；
- 窗口墙钟：26.612 s；
- RTF：0.790；
- 主 `gzserver` 资源快照：1,563.4 MiB RSS、59.9% CPU；
- `/stop=2`：是。

资源值是测试结束附近的一次快照，不是严格峰值分析。

## 9. Scene 3 Diagnosis

实际 world 为 `simworld/worlds/map_scene_3.world`，大小 226,185 bytes，包含 141 个内联模型、0 个 include。

完成 Scene 2 共用资产修复后，Scene 3 仍有 7 个未解析 URI：`number1` mesh 以及 `number3/4/6` 的 materials scripts/textures。Scene 3 在原始全局环境下还缺少共用的 `suv.obj`。

关键差分证据是：只补齐 Scene 2 共用资产（其中 Scene 3 实际使用的是 `suv`）后，即使数字牌的 7 个视觉 URI 尚未补齐，Scene 3 的最小 world-only 测试也能持续发布 `/clock`，并提供三项核心 Gazebo 服务。这说明数字牌缺失会造成视觉不完整，但不是单独阻塞物理仿真的条件。

## 10. Scene 3 Root Cause

Scene 3 原失败的共用根因仍是 **本地 OSRF sparse checkout 不完整及其在线回退等待**；控制变量测试将启动恢复的关键差异定位到共用 `suv` 资产已经本地化。数字牌的 7 个缺失 URI 是需要修复的资产完整性问题，但实测不是独立启动阻塞根因。

Scene 3 的 92 条 `Non-unique names detected` 不是根因：最终成功运行时这些警告仍然存在，且 Gazebo 没有 `[Err]` 级运行错误。

## 11. Scene 3 Minimal Fix

没有修改 Scene 3 world。除已经补齐的 `suv` 外，只从本地 Git 对象检出：

- `number1`；
- `number3`；
- `number4`；
- `number6`。

修复后 Scene 3 的 14 个唯一资产 URI 全部可解析；`file://media/materials/scripts/gazebo.material` 正确解析到 `/usr/share/gazebo-11`。

## 12. Scene 3 Smoke Result

Scene 3 分层测试与最终统一测试均通过。最终统一测试数据：

- A/B/C/D：`PASS/PASS/PASS/PASS`；
- 首个 `/clock`：4.491 s 墙钟；
- 首个有效 Terrain Graph：19.184 s 墙钟；
- dry-run 窗口实际推进：20.959 s 仿真时间；
- 窗口墙钟：35.295 s；
- RTF：0.594；
- 主 `gzserver` 资源快照：1,789.7 MiB RSS、89.9% CPU；
- `/stop=2`：是。

## 13. Scene 4 Diagnosis

修复前实际 world 为 `simworld/worlds/map_scene_4.world`，约 384 kB，包含 153 个内联模型、0 个 include，是四个场景中最大的 world。

完成 Scene 2 共用资产修复后，Scene 4 仍缺少 4 个 mesh：

- `bus/meshes/bus.obj`；
- `gazebo/meshes/gazebo.dae`；
- `person_standing/meshes/standing.dae`；
- `person_walking/meshes/walking.dae`。

此外，world 顶层声明了不存在的 `librotors_gazebo_ros_interface_plugin.so`。全仓库没有旋翼机 model、launch 或其他 Rotors 引用。资产补齐后的最小测试证明：该插件加载失败会打印明确错误，但 `/clock` 与核心服务仍正常，因此它不是原始卡死根因，而是独立的无效导出残留。

## 14. Scene 4 Root Cause

Scene 4 原失败的主因是 **多个 OSRF mesh 未被 sparse checkout 到本地，Gazebo 在最大的 world 中进入外部模型解析/回退路径**。缺失集合既包括 Scene 2 已修复的共用 `oak_tree/grey_wall/suv`，也包括 Scene 4 专有的 bus、gazebo 和 person mesh。

缺失 Rotors 插件不是阻塞根因，但属于确定性启动错误，应清除。Scene 4 没有 non-unique-name 警告。

## 15. Scene 4 Minimal Fix

修复包括两部分：

1. 从本地 `osrf_models` Git 对象检出 `bus`、`gazebo`、`person_standing`、`person_walking`；
2. 从 `map_scene_4.world` 删除唯一一行无效且无消费者的 world-level Rotors 插件声明。

没有删除或移动任何场景 model，没有修改 pose、mesh scale、collision、light、physics 或出生点。修改后 `gz sdf -k` 返回 `Check complete`，14 个唯一资产 URI 全部本地可解析。

## 16. Scene 4 Smoke Result

Scene 4 分层测试与最终统一测试均通过。最终统一测试数据：

- A/B/C/D：`PASS/PASS/PASS/PASS`；
- 首个 `/clock`：4.692 s 墙钟；
- 首个有效 Terrain Graph：19.696 s 墙钟；
- dry-run 窗口实际推进：20.118 s 仿真时间；
- 窗口墙钟：35.226 s；
- RTF：0.571；
- 主 `gzserver` 资源快照：1,868.9 MiB RSS、79.9% CPU；
- Rotors plugin load failure：0；
- `/stop=2`：是。

## 17. Scene 1 Regression

每完成一个场景后均立即运行 Scene 1 A–D 四层回归：

| 回归点 | A/B/C/D | 仿真时间 / s | RTF | 结果 |
|---|---|---:|---:|---|
| Scene 2 修复后 | 全 PASS | 20.971 | 0.793 | PASS |
| Scene 3 修复后 | 全 PASS | 20.857 | 0.792 | PASS |
| Scene 4 修复后 | 全 PASS | 20.922 | 0.789 | PASS |

第一次 `scene1_after_scene2` 曾被旧资格脚本误判为 B 层 FAIL：脚本在异步 spawn Scout 完成前读取了第一次 world properties。该次运行的 TF、sensor、terrain、graph、frontier 和 greedy 实际都正常。脚本已改为等待 `scout` 出现在 world properties 后再判定，随后 `scene1_after_scene2_v2` 通过。此事件是测试工具竞态，不是系统回归。

## 18. Final Scene Qualification Table

最终统一测试严格按 Scene 1 → 2 → 3 → 4 串行运行：

| Scene | A Gazebo | B Robot | C Terrain | D Exploration | 首 clock / s | 首 Graph / s | 仿真 / s | RTF | 主 gzserver RSS / MiB | CPU 快照 |
|---:|---|---|---|---|---:|---:|---:|---:|---:|---:|
| 1 | PASS | PASS | PASS | PASS | 2.292 | 16.724 | 20.443 | 0.767 | 1,596.5 | 60.0% |
| 2 | PASS | PASS | PASS | PASS | 2.390 | 28.581 | 21.028 | 0.790 | 1,563.4 | 59.9% |
| 3 | PASS | PASS | PASS | PASS | 4.491 | 19.184 | 20.959 | 0.594 | 1,789.7 | 89.9% |
| 4 | PASS | PASS | PASS | PASS | 4.692 | 19.696 | 20.118 | 0.571 | 1,868.9 | 79.9% |

每场景均确认：Scout 存在、TF 可用、odometry/LiDAR/registered cloud/Plane map 有数据、Graph 有节点、Frontier 与 Greedy target 有消息、local planner path 有消息、`/stop=2`。

原始证据位于 `simworld/qualification/scene_repair/final_smoke/scene1` 至 `scene4`。每个目录包含 `summary.json`、world/service/TF 证据、各话题首帧、运行 CSV/JSONL 与控制台日志。

## 19. Files Changed

修复提交 `e233be5` 包含：

- `simworld/worlds/map_scene_4.world`：删除 1 行无效 Rotors world plugin；
- `simworld/tools/audit_scene_assets.py`：资产、实例名、插件和 link 子元素冲突审计；
- `simworld/tools/prepare_lrae_gazebo_assets.sh`：从本地 Git 对象准备 Scene 1–4 所需 OSRF 资产；
- `simworld/tools/run_scene_qualification.py`：A–D 分层 dry-run 资格测试与资源记录。

另有以下本地工作区内容：

- `/home/ni/SYX/lrae_ws/osrf_models` 的 sparse checkout 工作树增加所需模型目录；
- `simworld/qualification/scene_repair/` 保存清单与测试证据；
- `terrain_graph/scripts/run_greedy_benchmark.py` 和资格测试工具均增加凭据环境变量剥离，避免 roslaunch DEBUG 日志保存 key/token/password；
- 本报告 `LRAE_SCENES_2_4_REPAIR.md`。

没有修改 Scene 2/3 world，没有修改冻结算法和参数。旧 `logs/ros` 调试子目录因曾序列化完整环境而已清理；统计、元数据、CSV、JSONL、首帧和控制台证据均保留。已经出现在旧日志中的 API key 应由用户轮换。

## 20. Remaining Problems

1. Scene 2 和 Scene 3 仍分别打印 10、92 条 link 内 visual/collision 同名的 SDF 警告；实测不阻塞，但属于 Gazebo 兼容性技术债。本轮没有为了消除警告而大规模改写 world。
2. Scene 3/4 的 RTF 约 0.59/0.57，主 `gzserver` RSS 快照约 1.79/1.87 GiB；正式长时 benchmark 要预留资源并监控是否随时间增长。
3. 本轮每个场景的最终统一测试只有 1 次、约 20 s，证明的是启动与前端链路资格，不证明长时稳定性或统计重复性。
4. 上游 Gazebo 不暴露 random seed，正式重复实验仍需明确报告该限制。
5. `terrain_graph/` 当前整体仍未被 Git 跟踪；算法依赖 manifest 哈希冻结。正式论文实验前建议将其纳入清晰的版本管理提交。
6. Gazebo Classic 11 已结束官方生命周期，后续环境升级应单独做兼容性回归。

## 21. Readiness for Cross-scene Benchmark

**结论：Scene 2–4 已具备进入统一 benchmark 的基础设施条件。** 下一步应复用完全相同的 Greedy-Terrain-v1 manifest 与参数，按 Scene 1→4 串行执行至少 3 次统一正式时长；建议论文协议使用至少 300 s 仿真时间，并继续记录失败 run，不要直接进入 learning 或调参。

最终 16 个问题逐条回答：

1. **Scene 2 的根因是什么？** 本地 OSRF sparse checkout 缺少 `oak_tree/suv/grey_wall` 资产，Gazebo 转入在线 model database 回退并阻塞 world 加载。
2. **Scene 3 的根因是什么？** 同类 sparse checkout 不完整；差分测试把原启动恢复关键定位到 Scene 2 共用修复带来的本地 `suv`。数字牌 7 个 URI 缺失影响视觉完整性，但单独不阻塞 `/clock`。
3. **Scene 4 的根因是什么？** 共用资产以及 bus/gazebo/person mesh 未本地检出，使最大 world 进入外部模型解析/回退；缺失 Rotors 插件是独立的非阻塞错误。
4. **Non-unique names 是否真的是 Scene 2/3 的根因？** 否。警告保留时 Scene 1、2、3 都能运行，数量分别为 23、10、92。
5. **哪些文件被修改？** 见第 19 节；核心 tracked 修复为 3 个工具脚本和 Scene 4 world 的 1 行删除。
6. **是否改变了场景几何语义？** 否。没有改 pose、scale、mesh、collision、terrain 或出生点；只补本地资产并删除无消费者的失效插件声明。
7. **是否修改了任何 Greedy / Graph / Terrain 参数？** 否；17 个冻结文件哈希 0 mismatch，manifest 哈希不变。
8. **Scene 1 回归是否通过？** 是。三次逐场景回归和最终统一测试均 A/B/C/D PASS。
9. **Scene 2 是否能稳定发布 `/clock`？** 是；分层测试及最终统一测试均持续推进，最终首帧为 2.390 s 墙钟。
10. **Scene 3 是否能稳定发布 `/clock`？** 是；最终首帧为 4.491 s 墙钟。
11. **Scene 4 是否能稳定发布 `/clock`？** 是；最终首帧为 4.692 s 墙钟。
12. **每个 Scene 的 Scout / LiDAR 是否正常？** 是；四场景均确认 Scout、TF、odometry 与 `/velodyne_points` 首帧。
13. **每个 Scene 是否能产生 `/plane_OccMap`？** 是，四场景 C 层均 PASS。
14. **每个 Scene 是否能产生 Terrain Graph？** 是，四场景均得到 `nodes > 0` 的 graph metrics。
15. **每个 Scene 是否能产生 Greedy target？** 是，四场景均收到 `/terrain_graph/greedy_target`；测试保持 dry-run，不执行目标。
16. **Scene 2～4 是否已经具备进入统一 benchmark 的条件？** 是，基础设施资格已通过；但仍需多次、长时、同协议正式运行后才能作跨场景性能结论。
