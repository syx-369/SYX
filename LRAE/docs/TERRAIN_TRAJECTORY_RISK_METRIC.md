# 轨迹地形风险指标：实现与首轮验证

## 结论

已增加可选的、**不参与 PPO 奖励或动作选择**的轨迹地形风险观测指标。原有 `terrain_cost_risk_m` 保持不变：它仍是“所选图路径的平均风险 × 实际行驶距离”，不能当作真实行驶轨迹的风险。新字段 `episode_summary.json → trajectory_risk` 仅在显式传入 `--record-trajectory-risk` 时出现。

新指标也不是物理地面真值：它是在机器人实际里程计轨迹上采样**当时的在线 `/plane_OccMap` 地形风险图**。因此应称为“轨迹采样的在线地图估计风险”，不能称为实测滑移、倾覆概率或真实地形损伤。

## 定义和有效性门槛

每个有效里程计线段按不大于半个栅格分辨率切分，在子段中点查询地形图。已知格的 `normalized_risk` 按 `TerrainGrid.query` 的既有规则计算；风险积分为 `Σ(子段长度 × 风险)`，`risk_per_known_m = 风险积分 / 已知路段长度`。未知、越界、地图过期（默认超过 5 秒）或地图与里程计坐标系不一致的子段**不按零风险处理**，而计入 `unknown_distance_m`。同时报告 `known_fraction`、阻塞格距离、最大风险、样本数与异常计数。

与 Execution Manager 一致，单次超过 2 m 的里程计跳变不计入里程；时间戳倒退和非有限坐标也被排除。指标从 episode 初始化时开始累计，不包含等待启动时的轨迹。公平比较时，应同时报告 `known_fraction`、`distance_m`，并检查它与主报告 `path_length_m` 是否一致；已知覆盖率不足时，不得仅凭 `risk_per_known_m` 宣称更安全。

## 验证结果

- 纯 Python 单元测试：5/5 通过，涵盖已知/未知/阻塞格、过期地图、坐标系不一致、跳变、倒退时间和无地图。
- 环境回归测试：16/16 通过。PPO-v2.2 与 v2 在 PTV3/PyTorch 环境的 7/7 项测试通过。
- Scene 1 冻结 PPO-v2.2 checkpoint 的 **2 步 Gazebo 冒烟测试**有效结束，artifact：`terrain_graph/artifacts/trajectory_risk_smoke/scene1_v22_seed7771/`。里程计轨迹 9.944 m，与旧 `path_length_m` 数值相符；已知地形图覆盖 8.873 m（89.2%），未知 1.071 m；风险积分 2.677 risk·m，已知路段平均风险 0.302。无坐标系错配、跳变、NaN、策略错误，ROS/Gazebo 进程正常清理。

此次仅验证工程链路，**不是 PPO-v2.2 优于 v1 或 Random 的证据**。旧代理指标在同一冒烟回合为 3.208 risk·m，和新指标的定义不同，不能直接作为优劣差值解释。

## 下一步实验

冻结算法、checkpoint 和相同评估协议，分别对 PPO-v2.2、PPO-v1、Legal Random 的匹配种子重新评估并启用该指标；先检查每回合地图已知比例、轨迹与执行里程一致性，再按配对样本比较面积/路径、失败率和 `risk_per_known_m`。若未知比例差异很大，应先解决观测覆盖问题或只在一致的有效覆盖范围内比较，不能把未知视作安全。
