# Terrain-Graph-PPO-v1 Qualification

最终状态（2026-09-21）：实现、离线测试、真实 smoke、Scene 1 训练、5 次确定性评估、5 次合法随机对照和全部审计均已完成。严格 A–J 资格验证结果为 **FAIL**：G、H、J 未通过。PPO 训练管线可以稳定收集和更新，但本次策略没有优于合法随机，也没有形成预定强度的非均匀动作偏好，因此尚不能冻结算法进入论文正式实验。旧 A2C-v0 及其 v3 证据保留，未覆盖。

## 1. Why A2C-v0 Was Replaced

v3 真实训练仅 21 条 transition，其中 10 条只有一个候选，每条立即重复更新 8 次；前后半训练 reward 下降，不能通过原验收。本轮改为冻结策略连续采集，累计 rollout 后进行标准 PPO，而不改机器人系统。

## 2. What Was Kept Unchanged

原 Traversability、地图、Terrain/Informative Graph、frontier、stable ID、安全候选规则、Execution Manager、Local Planner、Path Follower、Scout、topic、5 维 node feature、原 3 层 Graph Attention Actor-Critic、reward 公式及权重不变。

仅在原 ROS 壳增加默认保持 A2C 的 environment/trainer 工厂接口，在原 launch/运行器增加默认保持原行为的脚本/launch 选择参数。A2C 的 `drl_training.py` 不改。PPO 环境子类只关闭成功早停；原 compute_reward 完整复用，因此达到阈值后每个完成动作仍按原公式获得 +5 success 项，未偷偷改成一次性 bonus。这与原 4 步成功早停的回报分布不同，不能直接比较 v0/v1 loss 数值。

## 3. Open-source PPO Reference / Reuse

采用 B：保留原 Graph Actor 的自定义 Graph-PPO trainer，不是完整 SB3/MaskablePPO。PTV3 检查结果：Torch 2.1.0 已安装；stable-baselines3、sb3-contrib、cleanrl、gymnasium 均未安装，没有为适配固定空间重写网络或安装无必要框架。

GAE、概率 ratio、clipped surrogate、entropy 与梯度裁剪的数学流程核对 [CleanRL PPO 源码](https://github.com/vwxyzjn/cleanrl/blob/master/cleanrl/ppo.py)；掩码设计参考 [MaskablePPO 官方说明](https://sb3-contrib.readthedocs.io/en/master/modules/ppo_mask.html)。未复制其环境、MLP、向量化框架。这里用原候选 pointer 的紧凑支持集屏蔽非法动作，不加入固定 360 节点 padding。

## 4. PPO Architecture

原 Graph Actor → 冻结策略真实采集 → 跨回合 RolloutBuffer → GAE → 每批 4 epoch、mini-batch 8 → 保存 checkpoint。变长图逐条前向/反向累积平均损失，一个 mini-batch 才执行一次 optimizer.step，不是逐样本 A2C。PPO 更新在回合之间，避免阻塞 5 Hz 锁定目标刷新。

## 5. Rollout Buffer

`ppo_buffer.py` 保存完整 frozen observation（节点 ID、特征、邻接、current、candidate indices、显式 mask）、stable action ID、图内 index、候选列表 position、old log_prob、value、reward、done/terminated、next observation/value、执行结果、风险、面积增量与 policy hash。写入前深拷贝；反序列化后复核映射。不同 policy hash 不得混入同一 on-policy buffer。

采集时 old value/log_prob 不建立梯度图，训练时仅用存储图重新前向，不读当前 ROS 图。非终止动作延迟到下一次实际选点观测到来才最终写入 next observation，避免将动作终态的一帧空图误当下一决策状态。

## 6. Dynamic Graph Action Mapping

同时保留 stable node ID、图内 local_index、候选列表 action_position。训练用该条 observation 的 candidate_indices[action_position] 找回 local_index，并断言 node_ids[local_index] 等于 stable ID。单元测试显式反转节点顺序并重排邻接验证，不将旧下标应用到下一帧。

## 7. Action Mask

完整复用原 build_observation 的 current/visited/attempted/utility/risk/execution_safe 规则。非法节点不进入 pointer logits，等价于完整动作空间负无穷屏蔽；没有 padding。离线在 K=1/2/5 图及含 visited、低 utility、高 risk、不可达节点图上累计 1002 次采样，非法动作 0；原 attempted 节点过滤测试也通过。

## 8. GAE / PPO Update

δ = r + γ·V(next)·(1−terminated) − V；A = δ + γλ·A(next)·(1−done)，且不跨 episode ID；return=A+V。真实终止不 bootstrap，16 步/300 s 截断可 bootstrap，但停止 GAE 跨回合传播。

独立 YAML：gamma=.99，lambda=.95，clip=.2，lr=.0003，entropy=.01，value_coef=.5，grad_clip=1，epochs=4，mini-batch=8。采用标准未裁剪的 0.5·MSE value loss，rollout 级 advantage 标准化。explained variance 在 return 方差为零时记 null，而不伪装数值或写 NaN。

每批要求总数至少 64 且 K≥2 至少 32；保留所有 K=1 transition。实际批次在 episode 边界更新，可超过 64。收集目标至少 128 真实 transition、至少 50 决策 transition，并至少完成两批更新；预先限定最多 80 回合，避免候选不足时无限运行。若不足则如实失败，不改变图凑数。尾部不足批次的数据保留，不用单样本补更新。

## 9. Unit Tests

PPO 7 项离线测试通过：GAE/return/截断、ratio/clipping/value/entropy、1002 次 mask 采样、稳定 ID/冻结快照、shuffle/checkpoint/eval 无更新、batch/policy 版本保护、关闭成功早停。原 DRL 12 项在 PTV3 回归通过。catkin 共 66 项、0 error、0 failure；系统 Python 跳过的 10 项 Torch 测试均已在 PTV3 通过。

## 10. Offline Overfit Sanity Test

独立人工三候选 bandit，节点 B 奖励为 1，其余为 0；相同网络和默认 PPO 参数，无 Gazebo。P(B)：0.3338 → 0.5790 → 0.7872 → 0.9920，3 批更新后超过 0.9。记录位于 `terrain_graph/artifacts/ppo_v1_offline/sanity.json`。人工数据与 checkpoint 绝不混入真实训练；该结果只验证训练器自身。

## 11. Gazebo Smoke

实际 smoke 已通过，目录 `terrain_graph/artifacts/ppo_v1_smoke/scene1_import_fixed`。只完成一个实际策略回合：9 个动作，8 个 K≥2，reward 84.223，新增面积 510.57 m²。300.011 s 时截断（5 Hz timer 与调度误差），最后一条 `done=true, terminated=false, outcome=TRUNCATED, next_value=0.08574`，之前 8 条 done=false，完整观测/映射校验通过。参数哈希和 optimizer 更新数 0→0；0 mask violation、0 stale，刷新最大间隔 0.2 s。

前两次启动失败分别是沙箱网络接口权限和 catkin devel wrapper 导入问题，均未发生策略动作，原始日志保留在 `scene1`、`scene1_started`。导入问题已修正并通过 ROS 模块导入检查；不将这些启动失败报告为学习结果。复用的通用 episode summary 仍保留历史 `version=Terrain-Graph-DRL-v0` 标签；实际入口为 `ppo_closed_loop.launch/ppo_policy_node.py`，PPO checkpoint 格式与 `ppo_episode_audit.json` 独立明确标识，不能仅凭旧标签判断训练算法。

## 12. Scene 1 Qualification

Smoke 通过后完成 Scene 1 qualification。起点 `(-14,-14,0.3)`、seed 4777、16 步/300 s，训练、确定性评估和 legal-random 均关闭 150 m² 成功早停。每回合独立启动/清理 ROS 与 Gazebo。qualification 使用全新随机初始化，不复用 smoke 或 A2C checkpoint。

训练在第 15 回合达到预定停止条件：共 130 条真实 transition，其中 116 条 `K>=2` 决策 transition；两批各 65 条，分别包含 57 和 59 条决策 transition。每批 4 epoch、mini-batch 8，因最后一个 mini-batch 不足 8，每批 36 次 optimizer step，共 72 次。没有 synthetic transition，没有删除 K=0/K=1 回合或 transition。最终 checkpoint 位于 `terrain_graph/artifacts/ppo_v1_qualification/scene1_seed4777/checkpoints/ppo.pt`。

源码冻结目录：`/home/ni/SYX/ppo_v1_qualification_freeze`。原 baseline manifest 比较无差异；与 v3 的已有文件相比，只变更 CMake、launch 的可选入口、ROS 壳工厂接口、回合运行器的可选 launch 参数，网络、reward、observation、安全执行源码均未变。

复现入口（真实运行需本机 ROS 网络权限；运行器拒绝覆盖已有失败回合）：

```bash
cd /home/ni/SYX/LRAE
source terrain_graph/scripts/benchmark_env.sh
/home/ni/anaconda3/envs/PTV3/bin/python terrain_graph/scripts/run_ppo_qualification.py \
  --root terrain_graph/artifacts/ppo_v1_qualification/scene1_seed4777
python3 terrain_graph/scripts/audit_ppo_qualification.py \
  --root terrain_graph/artifacts/ppo_v1_qualification/scene1_seed4777
```

采集进度和最终结果位于 [scene1_seed4777](../terrain_graph/artifacts/ppo_v1_qualification/scene1_seed4777/)。每回合 summary、完整 frozen rollout、执行日志均已保存。正式运行结束后无遗留 ROS/Gazebo/PPO 进程。

## 13. Candidate Distribution

K=0 按无候选终止事件计数，其他桶按实际选点计数，不把 5 Hz timer 反复等待当作许多独立决策。

| 阶段 | K=0 | K=1 | K=2 | K=3~5 | K>5 | 实际 transition | K>=2 决策 transition |
|---|---:|---:|---:|---:|---:|---:|---:|
| Train | 3 | 14 | 0 | 2 | 114 | 130 | 116 |
| Eval | 2 | 3 | 0 | 1 | 25 | 29 | 26 |
| Legal Random | 2 | 4 | 0 | 1 | 27 | 32 | 28 |

Train01、train06、eval04、eval05、random04、random05 为零动作回合；train03 执行 1 个动作后发生 K=0。全部保留在回合均值、成功率和候选分布中。

## 14. Random vs Deterministic Eval

训练后冻结 checkpoint，完成 5 deterministic eval + 5 legal-random；两者使用相同场景、起点、horizon、execution-safe graph 和候选规则。均值包含零动作回合。

| 阶段 | 回合 | 平均 reward | 平均新增面积 m² | 成功代理 | 平均路径 m | 平均 terrain cost | transition |
|---|---:|---:|---:|---:|---:|---:|---:|
| Deterministic Eval | 5 | 50.214 | 279.558 | 3/5 | 32.925 | 6.292 | 29 |
| Legal Random | 5 | 54.427 | 293.778 | 3/5 | 41.573 | 7.081 | 32 |

Eval 平均 reward 比 Random 低 `4.213`，新增面积低 `14.220 m²`，因此 G、H 均失败。去掉各自两个零动作回合只作诊断时，Eval 三个有动作回合的平均 reward/new area 为 `83.690 / 465.900 m²`，Random 为 `90.711 / 488.970 m²`，结论仍未反转。5 vs 5 只用于本次资格判断，不支持统计显著性或泛化声明。

Eval 各回合：`118.650, 63.868, 68.552, 0, 0`；Random 各回合：`87.362, 87.114, 97.658, 0, 0`。两组的零动作回合均来自真实 `NO_CANDIDATE_TIMEOUT`，不是 policy 选错动作。

## 15. Training Stability

两批更新所有指标均为有限值，没有 NaN/Inf：

| 批次 | 样本/决策 | policy loss | value loss | entropy | approx KL | clip fraction | explained variance | 裁剪前 grad norm |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| 1 | 65/57 | -0.0384 | 901.574 | 3.031 | 0.0158 | 0.212 | -0.0005 | 266.363 |
| 2 | 65/59 | 0.0165 | 503.645 | 3.171 | 0.0081 | 0.118 | 0.0055 | 726.925 |

代码将实际梯度裁剪到 1.0；表中是 `clip_grad_norm_` 返回的裁剪前范数。value loss 第二批下降，但 explained variance 仍接近 0，且固定长 horizon 与重复 success bonus 改变了 return 尺度。当前证据不能认定 critic 比 A2C-v0 更稳定或已收敛。

确定性 Eval 的 26 个多候选状态全部使用 masked argmax。所选动作概率相对均匀概率的最大增量仅 `0.0328`，均值 `0.0217`，平均 entropy `3.597`；没有状态达到预定的 `chosen_probability - 1/K > 0.05`。因此策略虽有轻微排序差异，但未形成资格门槛要求的明显非均匀偏好，J 失败。

## 16. Infrastructure Audit

正式 15 train + 5 eval + 5 random 共 25 回合全部基础设施有效：5 个控制器处于 running，运行期 lidar/map/informative graph/local planner topic 有输出，无策略崩溃，无 stale。零动作回合的图 topic 仍正常，它们被归类为候选不可用，不是基础设施失败。

191 个动作的在线 action mask violation 为 0。独立审计从 frozen observation 重新计算 execution-safe 可达集合、visited/attempted、utility/risk 阈值和 stable ID/local index 映射，191/191 通过；old log probability、value、next value 使用三个被保留的 checkpoint 版本重算误差均为 0。next observation 串联及 episode 边界检查通过，所有截断样本均保存 next observation。

191 条 reward 离线重算最大误差为 `1.78e-15`，success bonus 误差为 0。终止原因包括：target disappeared 31、goal tolerance reached 129、qualification horizon 17、target became visited 8、execution-safe path disappeared 6；只有最后一类计执行失败，取消语义正确。

191 个动作中 156 个持续超过 5 s，所有锁定 ID/位置保持不变，0 stale。通常最大刷新间隔约 0.2 s；eval02 第 1 个 112.6 s 长动作有一次 1.2 s 调度间隔，仍低于 5 s watchdog 且未触发 stale。该异常间隔保留在 `target_refresh_audit.json`，不将“约 5 Hz”误写为每个间隔都严格 0.2 s。

Eval 前后 checkpoint 文件、模型参数、更新计数和 optimizer step 完全一致：文件 SHA256 均为 `4955421352b4271aaa2caadd8f149f2e69dc03784de228451369f619ff496f72`，model SHA256 均为 `e781442ced0f2901331358ff85f10f4d908e00fe2fd15933b0151b125f5fb73c`，计数 `72→72`。Evaluation 完全停止训练。

## 17. Limitations

当前是单 seed 单场景训练管线资格验证，不是论文实验。只有局部已知面积代理，没有 ground-truth coverage。固定 horizon 下原 success bonus 会在阈值达到后的每个动作重复出现，reward 尺度与 v0 不可直接比较。K=0 冷启动仍造成 Train 2/15、Eval 2/5、Random 2/5 零动作，且同一固定 seed 的仿真冷启动仍有非确定性。正式样本中没有截断时缺失 next observation 的情况。

训练仅两批，优化更新显著少于通常的大规模 PPO；qualification FAIL 不能区分“训练数据仍不足”“reward/horizon 组合不利于 value learning”或“现有 node-only actor 表达不足”的相对贡献。本轮证据只能排除明显的 mask、GAE、checkpoint、reward 重算和执行基础设施错误，不能据此选择新的超参数。

## 18. PASS / FAIL

| 门槛 | 结果 | 证据 |
|---|---|---|
| A：训练至少 128 条真实 transition | PASS | 130 |
| B：足够多 K>=2 决策状态 | PASS | 116，超过预定 50 |
| C：action mask violation = 0 | PASS | 在线及独立审计均为 0 |
| D：PPO 指标无 NaN/Inf | PASS | 2 批全部有限 |
| E：checkpoint 正确 | PASS | 2 批、72 optimizer step，可保存/加载及逐版本重算 |
| F：Eval 完全停止更新 | PASS | 文件、模型哈希、update/optimizer 计数均不变 |
| G：Eval reward > Random | **FAIL** | 50.214 < 54.427 |
| H：Eval known-area gain >= Random | **FAIL** | 279.558 < 293.778 m² |
| I：无系统性基础设施失败 | PASS | 25/25 正式回合有效，0 stale |
| J：多个状态形成明显非均匀偏好 | **FAIL** | 26 个多候选 Eval 状态均未达到预定 +0.05 概率增量 |

最终结论：**Terrain-Graph-PPO-v1 训练管线资格验证 FAIL**。这里的 FAIL 表示当前训练协议和所得 policy 尚不具备进入正式论文实验的条件；实现层面的数据采集、PPO 更新、安全 mask、checkpoint 和 Gazebo 闭环均已跑通。

### 最终 18 项回答

| 问题 | 回答 |
|---|---|
| 1. 使用 SB3 还是自定义 trainer？ | 保留原 Graph Actor 的自定义 Graph-PPO trainer。 |
| 2. 为什么？ | 已安装环境没有 SB3/MaskablePPO；直接复用原变长图 pointer actor 可保留动态候选与 stable ID，不需固定 padding 或改写 GNN。 |
| 3. 保留 Graph Attention 网络？ | 是，原 3 层 GAT、pointer actor 与 value head。 |
| 4. 保留 Terrain Graph？ | 是，且原 baseline manifest 无变化。 |
| 5. 保留 Reward？ | 是，公式和权重不变；长 horizon 下 success bonus 会重复。 |
| 6. 保留 action mask 安全语义？ | 是；191 次在线/离线检查 0 违规。 |
| 7. 动态 index 如何映射？ | 每条 frozen observation 同时保存 stable node ID、local index 和 candidate position，训练前交叉断言三者。 |
| 8. Rollout 是否保存完整 frozen observation？ | 是，含特征、邻接、节点 ID、current、候选、mask 和 next observation。 |
| 9. GAE 是否正确？ | 单元测试、episode 边界、终止/截断 bootstrap 和独立数据串联审计通过。 |
| 10. Mask violation 是否为 0？ | 是。 |
| 11. 是否仍有大量 K=0/K=1？ | Train 有 3 次 K=0 终止、14 个 K=1 动作；占比不再主导，但冷启动零动作仍存在。 |
| 12. 收集多少 transition？ | Train 130；全部正式 train/eval/random 合计 191。 |
| 13. K>=2 决策 transition？ | Train 116。 |
| 14. 是否 NaN/Inf？ | 没有。 |
| 15. Critic 是否比 v0 更稳定？ | 不能判定；value loss 下降但仍高，explained variance 接近 0。 |
| 16. Eval 是否优于 Legal Random？ | 否，reward 与新增面积均略低。 |
| 17. Qualification 是否通过？ | 否，G、H、J 失败。 |
| 18. 是否可冻结算法进入正式实验？ | 否。先诊断训练信号、horizon/reward 口径与策略偏好不足，再由下一轮决定修改。 |

## 19. Ready for Formal Experiments?

否。本轮按停止条件结束，不追加 episode、不调参、不启动 terrain 消融、多 seed 或跨场景实验。正式证据入口为 [overall_summary.json](../terrain_graph/artifacts/ppo_v1_qualification/scene1_seed4777/overall_summary.json)，详细数据包括 `episode_summary.csv`、`transition_summary.csv`、`training_metrics.csv`、`reward_audit.csv`、`independent_rollout_audit.json`、`infrastructure_audit.json`、`target_refresh_audit.json` 和 checkpoint 前后快照。
