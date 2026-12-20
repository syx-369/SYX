# 论文撰写资料

此目录只放当前小论文的写作材料，不放运行日志、训练 checkpoint 或原始实验记录。

- [三维 RViz 视频与回放说明](figures/rviz_3d_20261219/README.md) 包含场景一冻结 PPO 和场景二启发式基线的方向代价导航。
- [小论文代码索引](CODE_INDEX_CN.md) 按章节查找运行、训练、评估与制图入口，并标出方向代价实现位置。

- [中文论文初稿](TERRAIN_GRAPH_GOAL_NAV_PAPER_DRAFT_CN.md)：2026-12-19 扩写方向相关地形代价、策略接口、已有结果和消融方案。方向分支的仿真接入晚于初稿，正式对照仍待开展。[修订前版本](revisions/20261219_before_directional_risk.md)。
- [内部事实审计与文献对照](TERRAIN_GRAPH_GOAL_NAV_AUDIT_AND_LITERATURE_CN.md)：现有实验限制、负面记录与相关项目对照；不作为投稿正文。
- [场景二完整地形通行代价图](figures/full_scene2_costmap_20261019/README.md)：60×60 m 全场连续渐变图、高清 PNG/SVG 与 RViz 截图；依据场景碰撞几何离线生成。
- [全局目标引导的动态子目标决策图（第二轮）](figures/global_goal_dynamic_subgoals_20261029_run2/README.md)：2026-10-29 真实 PPO 可视化导航，含单图、三阶段合图、RViz 原始截图和到达记录。
- [同日第一轮可视化记录](figures/global_goal_dynamic_subgoals_20261029/README.md)：保留重复绕行较多的原始回合，便于追溯两轮差异。

其余实验 Markdown 已统一移至 [docs 目录](../docs/README.md)，包括历史协议、资格验证和失败审计；它们仍是核验论文结论的证据。本次整理未删除任何报告。
