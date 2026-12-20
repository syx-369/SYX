# 场景二全场地形通行代价示意图

- [高清 PNG](full_scene2_costmap_paper.png)：完整 60×60 m 场地，蓝—青—绿—黄—红连续渐变，300 dpi，已去掉场外留白。
- [SVG](full_scene2_costmap_paper.svg)：可继续编辑坐标、标题和色条。
- [RViz 全场截图](rviz_full_scene.png)：同一代价数据的俯视显示。
- [来源与计算参数](provenance.json)：场景/网格哈希、尺寸、风险公式和碰撞投影规则。
- `full_scene_geometry.npz` 保存高程、坡度、平面残差、连续风险和障碍掩码；`full_scene2_costmap.npz` 是显示用的 0.3 m 栅格。

本图从 Scene 2 的完整碰撞几何离线计算，覆盖世界坐标 x、y 各 -30～30 m，包含 200×200 个单元。地表代价沿用坡度与平面残差的加权形式，碰撞体在机器人高度范围内的投影按不可通行处理；低代价为蓝色，最高代价/不可通行为红色。原始网格保留其单元值，未对障碍边缘做模糊插值。

这是场景说明图，不是机器人在线完整探索的建图结果；离线表面采样也不包含真实激光的遮挡、噪声和在线体素化影响。该地图不送入 PPO 或导航执行节点。

建议图注：**场景二的全场地形通行代价示意。代价由场景几何离线计算，颜色由蓝至红表示代价升高，场地范围为 60×60 m。**

生成脚本：`terrain_graph/scripts/build_full_scene_costmap_figure.py`；RViz 配置：`terrain_graph/config/terrain_costmap_fullscene.rviz`。
