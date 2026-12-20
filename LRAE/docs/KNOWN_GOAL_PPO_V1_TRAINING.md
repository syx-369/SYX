# 已知终点、地形风险 PPO-v1：实现与训练状态

日期：2026-10-09。本文记录已启动的**目标条件 PPO 资格训练**，不是已经收敛或优于基线的结果。旧 PPO-v2.2 探索 checkpoint 和实验全部保留；新模型使用独立版本 `Terrain-Graph-Goal-PPO-v1`，输入维度 7、独立 checkpoint 与 artifact 目录。

## 任务与模型

Scene 1：world 出生点 `(-14,-14,0.3)`，已知 world 终点 `(12,12)`；机器人在线建图，不给策略完整真值地图。行动仍是从当前安全可达的 Frontier 或已观测终点邻域图节点选子目标，Execution Manager 和 Local Planner 执行。**PPO 不直接输出线速度/角速度**。

每个图节点输入保留原相对机器人位置、Frontier utility、visited、地形风险，再加相对最终终点的 `relative_goal_x/y`，共 7 维。候选动作仍带图上路径距离、平均风险、最大风险、积分风险；actor 使用原 v2.2 的路径风险显式代价分支，但因节点输入维度和任务不同，不能误加载旧 v2.2 checkpoint。终点附近的已观测安全图节点即使不是 Frontier，也可成为合法动作；非法/不安全节点不进入候选概率分布。

奖励按每次子目标执行计算：目标距离进展 + 到达奖励 − 实际行驶路程 − **在线地形图沿实际里程计轨迹采样的风险积分** − 地形图未覆盖路段惩罚 − 执行失败惩罚。当前工程权重为每米进展 `+1`、行驶 `−0.05/m`、已知地形风险积分 `−0.5`、未知地形长度 `−0.2/m`、执行失败 `−2`、到达 `+15`。这些是资格训练超参数，不是已证明最优的论文结果。独立评估监视器才用 Gazebo world 真值判断 1.5 m 半径内连续停留 2 s；真值位姿不进入 PPO 动作选择。

训练采用现有 PPO clip/GAE 优化器，回合内只采样，回合间 on-policy 更新。当前门槛：缓存至少 32 条 transition 且其中至少 16 次具有 `K≥2` 合法候选；4 个 PPO epoch、minibatch 8。短资格目标是**至少 64 条实际用于参数更新的 transition**，最多 16 回合、每回合最多 20 次子目标。不同回合的采样 seed 为 `4777 + 回合序号`；这仅改变随机动作采样，不等于不同场景或独立地形分布。达到门槛后才会生成第一次非零 `rollout_updates`。仅从随机初始化采样不等于完成训练。

## 启动前门禁与真实冒烟

目标条件观测和奖励离线测试通过：终点变化会改变 7 维节点特征但不非法改变 action mask；增大实际风险会降低奖励，到达会增加奖励。模型离线前向能从变长图合法候选采样。脚本语法与 catkin 构建通过。

[2 决策 Gazebo 冒烟](../terrain_graph/artifacts/known_goal_ppo_v1/scene1_smoke_2decisions/)为 `VALID`、未到远终点，产生 2 条可反序列化的 PPO transition：一帧 `K=1`，一帧 `K=17`，节点维度均为 7；风险累计约 1.681 risk·m，第二次 transition 的实际地形风险奖励项约 `−0.839`。冒烟结束时 checkpoint 优化器更新数仍是 **0**，仅证明采样和奖励链路。它不计入正式训练缓存。

首次 systemd 启动失败于缺少 `ROS_HOSTNAME`，roslaunch 不能自连；失败目录保留在 `scene1_qualification/train/episode001`，没有有效 rollout，也没有更新参数。修正 ROS 网络环境后在**新目录**启动，以免覆盖失败证据。

## 当前后台训练

用户级服务：`lrae-known-goal-ppo-v1-rosfix.service`。训练根目录：`terrain_graph/artifacts/known_goal_ppo_v1/scene1_qualification_rosfix`。截至启动核验时，服务是 `active (running)`，首个 Scene 1 Gazebo 回合已启动，`policy_start.json` 显示新 PPO 版本且已产生第一条 rollout；`progress.json` 为 `RUNNING`、`rollout_updates=0`。**尚不能声称权重已经更新、训练完成或导航性能优于无训练基线。**

可实时查看：

```bash
systemctl --user status lrae-known-goal-ppo-v1-rosfix.service --no-pager
python3 -m json.tool /home/ni/SYX/LRAE/terrain_graph/artifacts/known_goal_ppo_v1/scene1_qualification_rosfix/progress.json
journalctl --user -u lrae-known-goal-ppo-v1-rosfix.service -n 30 --no-pager
```

checkpoint 为 `checkpoints/latest.pt`；只有 progress 的 `rollout_updates≥1` 且 `trained_transitions>0` 时，才能说发生了真实 PPO 参数更新。首批训练回合不能用于独立评估。后续还需冻结 checkpoint，在**新目标任务对或未参与训练的扰动**上同规则基线比较到达率、时间、行驶路程和实际轨迹风险。单个固定 Scene 1 训练目标即使训练成功，也只能证明单任务可学性，不能证明泛化。
