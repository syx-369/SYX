# 已知远目标、未知环境导航：Scene 1 首次闭环试验

日期：2026-10-09。本文记录新任务的**工程可行性试验**，不构成论文正式对比或成功率统计。任务对为 Scene 1 world 出生点 `(-14,-14,0.3)` 到目标 `(12,12)`，直线距离约 36.77 m；目标半径 1.5 m，连续停留要求 2.0 s。目标坐标在启动前给策略，完整地图与 Gazebo 真值障碍不作为策略输入。

## 实现边界

新节点 `known_goal_policy_node.py` 以固定出生位姿和第一帧 `/laser_odom_init` 校准 world 目标到局部地图坐标；不订阅 `/base_pose_ground_truth`，只使用在线 Terrain Graph、SLAM 位姿与 Execution Manager 状态。未知目标区域阶段，从当前合法 Frontier 中按终点余距、图上路径长度、累计路径风险和少量信息增益选择子目标；终点附近出现在线安全图路径后，切换为终点邻域节点。原 Execution Manager 用 Terrain A* 和 Local Planner 执行，旧 PPO 权重未加载、未更新。

独立的 `known_goal_monitor_node.py` 只在**评估侧**订阅 Gazebo world 真值里程计，按 1.5 m 半径且连续 2.0 s 确认到达；它只把到达布尔值交给策略结束回合，不提供位置或地图给选点器。新 `episode_summary.json` 的 `success` 只表示到达终点，明确设置 `success_is_known_area_proxy=false`。两进程各自落盘，runner 再核对其成功状态一致。

## 离线与 Gazebo 证据

`test_goal_navigation.py` 的 3 项测试检查空/单候选、目标方向和风险排序、非法动作；`test_known_goal_core.py` 的 2 项测试检查连续停留和安全可达的终点邻域节点。5 项测试、脚本语法、launch XML 和 `catkin_make --pkg terrain_graph -j2` 均通过。

第一个[2 次决策冒烟目录](../terrain_graph/artifacts/known_goal_navigation/scene1_far_goal_smoke_seed1/)为 `VALID`、`formal_eligible=false`：两个子目标均由执行器到达，按 `DECISION_LIMIT` 结束，**未到达远终点**；末端 world 目标误差约 28.38 m。这证实 ROS 选点—执行—独立监视链路可运行，不是任务成功。

第二个[20 次决策上限试验目录](../terrain_graph/artifacts/known_goal_navigation/scene1_far_goal_pilot_seed1/)为 `VALID`、`formal_eligible=false`：独立 world 监视器记录 `REACHED`，策略摘要记录 `GOAL_REACHED`，两者一致。8 个已完成子目标周期全部为 `REACHED`，第 9 个子目标执行期间达到终点；其中前 7 次决策为目标引导 Frontier，最后 2 次为终点邻域图路径。回合从策略起点约 183.2 s 仿真时间、实际行驶约 40.46 m；监视器从首个真值位姿到首次进入目标半径约 184.06 s，最后目标误差约 1.27 m。两个时长的起算点不同，不能混成同一指标。配置 2.0 s 连续停留门槛已满足。执行失败计数 0；没有残留 ROS/Gazebo 进程，两个 roslaunch 均以 SIGINT 正常退出。其目录名带 `seed1` 只是试验标识，当前脚本**尚未实现多种子随机化**，不能当作一个独立随机种子样本。

world→map 校准来自公开给策略的出生位姿和第一帧 SLAM 位姿，试验记录的 map 目标约 `(25.99,26.01)`；未使用 Gazebo 真值位姿做动作选择。当前目标配置仍是 `PROVISIONAL_TARGET_GEOMETRY_AUDIT`，runner 标记 `formal_eligible=false`。这一次可达仅证明该场景、该轨迹、该容差下的工程可行性，不能推出跨场景或多任务成功率。

## 下一步门禁

1. 核验目标容差与机器人实体碰撞安全，固定唯一的任务配置与起算时刻；把近目标阶段是否满足“到中心点”与“进入半径”区分清楚。
2. 增加沿实际轨迹采样的地形风险、碰撞/安全停止审计和统一的目标距离曲线摘要；目前图上 path risk 不是实际轨迹风险，不能拿它做论文风险指标。
3. 加一个**同输入、同执行器**的不看地形目标引导基线，以及弱/随机合法候选基线，固定多个起终点任务对、预算和种子后做匹配比较。单个成功回合不能证明策略优于基线。
4. 若要比较直接输出速度命令的策略，需另建目标条件低层控制训练/推理接口。现有 PPO-v2.2 和这个分层基线都不是直接控制模型，不得把 Local Planner 的 `/cmd_vel` 当成 PPO 直接输出。
