# Scene 1 v3 最终验收

最终结论：**FAIL**，唯一未通过门槛为 D（训练后 6 回合平均 reward 13.495，低于前 6 回合的 20.659）。正式协议为 3 random + 12 train + 3 deterministic eval，全部保留，没有追加回合。

以 `overall_summary.json` 的完整 A–I 验收为准。`overfit_summary.json` 是原运行器较弱条件的初步结果，其通过标记不能作为本轮验收结论；原文件未改写。

完整中文报告：[Terrain-Graph-DRL-v0](../../../../TERRAIN_GRAPH_DRL_V0.md)。`source_freeze.tar.gz` 保存运行前源文件、逐文件哈希、git 状态/差异、协议、环境和测试记录，以及离线汇总脚本。解压请放在 ROS 包目录之外，避免源快照中的 launch 文件被重复发现。原冻结目录为 `/home/ni/SYX/drl_v0_v3_freeze`。

审计脚本 `terrain_graph/scripts/audit_drl_v3.py` 生成基础审计；冻结目录中的 `finalize.py` 补充基础设施、独立 mask、磁盘 checkpoint、源码及严格结论。仅运行前者会将尚待补充的 I 留空，应运行完整离线流程后读取最终结论。离线脚本不启动仿真或更新训练权重。

本轮已结束，不自动追加训练或消融。
