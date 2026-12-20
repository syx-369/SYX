# 场景二冷启动修复与小论文定位

日期：2026-10-10。本文件记录一次工程资格修复；**不是正式跨场景性能评估**。

## 场景二失败的可复现原因

原 2 m Terrain Graph 回合见 [`scene2_visual_20261010_215018`](../terrain_graph/artifacts/known_goal_ppo_v1/scene2_visual_20261010_215018/)。24 帧在线图中，节点数 4～8、Frontier 144～172、基础边 1～4，但 `execution_safe_edges` 每帧均为 0；PPO 决策数为 0，20 s 后 `NO_CANDIDATE_TIMEOUT`。边平均未知比例为 0.786～0.929，高于原有 0.3 安全阈值。基础边已排除穿过阻断格的连线，因此这批现存边被筛除的直接条件是未知比例，而非 PPO 的动作评分。初始图节点超过 2 个，现有 `bootstrap_max_nodes=2` 放宽分支未触发。

只读探针在新回合保存了[地图快照与逐边记录](../terrain_graph/artifacts/known_goal_ppo_v1/scene2_coldstart_diagnostic_20261010/diagnostic/)。原图附近存在大量 `raw=99` 膨胀格和未知格；哪一种感知/地形几何因素造成这一分布尚未做因果实验，不能仅凭本次修复归因。

## 最小修复与验证

用相同 24 帧原始地图离线重建，保持 `raw>=99` 阻断、边未知比例上限 0.3、边半径 4.5 m、候选风险阈值和 PPO 不变：[逐帧结果](../terrain_graph/artifacts/known_goal_ppo_v1/scene2_coldstart_diagnostic_20261010/resolution_comparison.csv)。

| 图节点间距 | 有安全边的帧 | 有 PPO 合法候选的帧 | 最大节点数 |
| --- | ---: | ---: | ---: |
| 原 2 m | 0/24 | 0/24 | 7 |
| 1.5 m | 24/24 | 23/24 | 11 |
| 1 m | 24/24 | 24/24 | 13 |

选用较小改动的 1.5 m。新增专用 launch 链：[`known_goal_closed_loop_scene2_1p5.launch`](../terrain_graph/launch/known_goal_closed_loop_scene2_1p5.launch) → `drl_closed_loop_scene2_1p5.launch` → `informative_graph_scene2_1p5.launch`，唯一相对原链的参数变化是 Scene 2 的 `node_resolution=1.5`；原 2 m launch、PPO checkpoint、奖励、执行管理器、A*、Local Planner 均保留。独立入口为 [`run_known_goal_scene2_repaired_episode.py`](../terrain_graph/scripts/run_known_goal_scene2_repaired_episode.py)。XML 解析和脚本编译通过，运行时 `rosparams.yaml` 核实节点间距 1.5 m、正常未知边阈值 0.3。

- [两决策冒烟](../terrain_graph/artifacts/known_goal_ppo_v1/scene2_resolution1p5_smoke_20261010/)：两个 PPO 子目标均 `REACHED`、0 次执行失败；按预设决策数结束，**没有到最终目标**。路径 10.06 m、终点误差 4.85 m。
- [无决策上限完整回合](../terrain_graph/artifacts/known_goal_ppo_v1/scene2_resolution1p5_full_20261010/)：`VALID`、独立目标监视器 `REACHED`，3 次 PPO 子目标决策、0 次执行失败；策略路径 15.32 m、66.01 s 仿真时间，最终真值误差 1.16 m。实际轨迹风险积分 1.708 risk·m、已知路段风险 0.122/m，已知比例 0.912。全程图节点峰值 144，低于 PPO 观测上限 256；70 帧安全边数均大于 0。退出后无残留仿真进程。

以上两回合只证明原先的零候选故障在当前任务对得到修复。场景二目标按历史已走通区域选取，配置状态为 `PROVISIONAL_VISUAL_ONLY`，两回合 `formal_eligible=false`；固定图分辨率仅对 Scene 2 手工选定，不能把此结果冒充预注册、统一协议的跨场景泛化性能。若用于正式论文，应先冻结任务对和统一的图密度规则，再对所有比较方法使用同样规则重跑。

## 小论文可论证的定位

当前任务应表述为“未知不平坦环境中的已知目标导航，以在线探索选子目标”，而非无终点覆盖探索。最接近的 Zhao 等 2026 论文采用地形感知图和 DRL 做完整探索、相邻节点选择，并在结论中指出尚未显式编码节点间路径风险；本项目使用远端安全可达子目标、四维候选路径代价和目标条件 PPO。TRG-Planner 已有图边风险规划，故“使用地形风险图”本身不是新贡献。

目前**已实现但尚未证明收益**的候选方法贡献是：把当前在线图上的整条候选路径距离、均值风险、最大风险、积分风险与目标相对位置一起用于变长安全动作集合的高层 PPO 选点，并保留 A*／局部规划执行。工程贡献包括：独立到达监视器、实际轨迹风险审计，以及不放松安全阈值的场景二冷启动修复。1.5 m 场景专用手动调参不是通用自适应图算法，不应单列为科研创新。

模型含显式手工路径代价项，并使用启发式伪标签初始化、随后仅一次真实 PPO 更新。现有数据不能说明低风险偏好主要由 PPO 自主学得，更不能说明其优于启发式、BC-only 或无风险版本。论文若主张“更安全且高效”，还必须在预先冻结的多个起终点任务上，补齐同口径的 PPO／启发式／BC-only／NoTerrain 对照与重复实验，尤其报告到达率、失败、时间、路程、风险积分、已知路段风险每米和地图已知比例。
