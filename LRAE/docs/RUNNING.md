# Terrain-Graph 实验运行记录

## 已完成：Scene 1 公平分层评估

> 最终状态：**COMPLETED**。2026-09-22 18:27:55（Asia/Shanghai）完成，退出码 0；20/20 回合有效，当前无后台 ROS/Gazebo 进程。冒烟测试目录不计入正式统计。

- 正式结果目录：`/home/ni/SYX/LRAE/terrain_graph/artifacts/ppo_v1_matched_eval/scene1_finalpt_10x2_20260922`
- 顺序：奇数 block 为 `PPO → Random`，偶数 block 为 `Random → PPO`
- 统计口径：全部启动结果、动作前 `K=0`、至少进入一次 `K>=2` 的条件结果
- 模型：长训练冻结 `final.pt`，评估期间训练更新为 0，checkpoint/model SHA 与 update count `852` 全程不变
- 冒烟结果：`scene1_smoke_20260922_02`，2/2 有效且 checkpoint 冻结核验通过

读取最终结果：

```bash
python3 -m json.tool /home/ni/SYX/LRAE/terrain_graph/artifacts/ppo_v1_matched_eval/scene1_finalpt_10x2_20260922/summary.json
```

注意：`progress.json` 是最后一次逐回合快照，字段仍为 `RUNNING`；最终状态以 `runner.json`、`summary.json` 和 `exit_code=0` 为准。

---

> 最终状态：**COMPLETED**。2026-09-22 13:54:17（Asia/Shanghai）正常完成，退出码 0；当前无后台训练进程。最终共收集 1510 条 transition，完成 23 次累计 PPO rollout update、5 次 deterministic eval、5 次 legal-random 和自动审计。

- run name：`scene1_seed4777_long`
- artifact path：`/home/ni/SYX/LRAE/terrain_graph/artifacts/ppo_v1_longtrain/scene1_seed4777_long`
- initial start time：`2026-09-21 23:06:40 Asia/Shanghai`
- resumed to 1500 time：`2026-09-22 11:59:55 Asia/Shanghai`
- mode：`nohup + setsid`
- session/process-group PID：`1288452`
- Python runner PID（启动检查时）：`1288485`
- parent checkpoint：`/home/ni/SYX/LRAE/terrain_graph/artifacts/ppo_v1_qualification/scene1_seed4777/checkpoints/ppo.pt`
- console log：`/home/ni/SYX/LRAE/terrain_graph/artifacts/ppo_v1_longtrain/scene1_seed4777_long/console.log`
- transition target：`1500`（用户要求从原 `2000` 提前停止）
- K>=2 decision target：至少 `1000`
- PPO rollout update target：至少 `20`（从 qualification 的 update `2` 恢复）
- episode upper bound：`200`
- milestone evaluation：每完成 `5` 个累计 PPO rollout update，保存 checkpoint 并运行 `2` 个 deterministic masked-argmax episode
- final evaluation：最终 checkpoint 运行 `5` 个 deterministic episode 和 `5` 个 legal-random episode

恢复状态已经核验：model、optimizer、optimizer step `72`、PPO rollout update `2` 均从 parent checkpoint 恢复。长训练使用独立 `latest.pt`，不会修改 qualification checkpoint。

## 明天查看运行状态

```bash
ps -o pid,ppid,sid,stat,etime,args --forest -g 1288452
python3 -m json.tool /home/ni/SYX/LRAE/terrain_graph/artifacts/ppo_v1_longtrain/scene1_seed4777_long/progress.json
```

注意：`progress.json` 是训练循环内的最后快照，仍显示 RUNNING；最终状态应以 `runner.json`、`overall_longtrain_summary.json`、`longtrain_audit.json` 和退出码为准。

## 查看最后 50 行日志

```bash
tail -n 50 /home/ni/SYX/LRAE/terrain_graph/artifacts/ppo_v1_longtrain/scene1_seed4777_long/console.log
```

## attach tmux

本机没有安装 `tmux`，本次使用 `nohup + setsid`，因此没有可 attach 的 tmux session。使用上面的 `ps` 与 `tail` 命令查看状态。

## 安全停止

实验已经结束，下面命令仅作为历史记录，不再需要执行。

下面命令只向本次独立 session/process group 发送 `SIGTERM`：

```bash
kill -TERM -- -1288452
```

## 最终审计与读取

流水线结束时会自动运行审计。明天可重新执行只读审计并查看结果：

```bash
cd /home/ni/SYX/LRAE
/usr/bin/python3 terrain_graph/scripts/audit_ppo_longtrain.py \
  --root terrain_graph/artifacts/ppo_v1_longtrain/scene1_seed4777_long
python3 -m json.tool \
  terrain_graph/artifacts/ppo_v1_longtrain/scene1_seed4777_long/longtrain_audit.json
python3 -m json.tool \
  terrain_graph/artifacts/ppo_v1_longtrain/scene1_seed4777_long/overall_longtrain_summary.json
```
