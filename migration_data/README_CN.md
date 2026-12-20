# 在另一台电脑复现实验

从 GitHub 克隆时先安装 Git LFS，并执行 `git lfs install`、`git lfs pull`。本目录的 95 个分片会由 `bash restore.sh` 自动合并。请保留整个目录。恢复过程会额外生成合并归档和工作区，建议为迁移目录及恢复结果预留至少 45 GB 空间。

## 1. 准备系统

推荐使用 Ubuntu 20.04 x86_64、ROS Noetic、Gazebo 11 和可用的图形桌面，预留至少 30 GB 空间。迁移目录内的 PTV3 环境只适合兼容的 Linux 主机。它不包含操作系统和 ROS 安装。建议将文件复制到 Linux 文件系统上的英文路径，避免空格。

原机的 [系统包版本](system-packages.tsv) 和 [策略环境版本](ptv3-versions.txt) 可供排查差异。确认已配置对应的 Ubuntu 和 ROS 软件源后，可在已有 Noetic 的机器上补齐常用依赖。

```bash
sudo apt-get install build-essential cmake libopencv-dev libpcl-dev libeigen3-dev \
  ros-noetic-desktop-full ros-noetic-gazebo-ros-pkgs ros-noetic-gazebo-ros-control \
  ros-noetic-velodyne-gazebo-plugins ros-noetic-ros-controllers ros-noetic-xacro \
  ros-noetic-pcl-ros ros-noetic-tf2-sensor-msgs ros-noetic-robot-state-publisher \
  python3-numpy python3-scipy python3-matplotlib python3-pyqt5 python3-shapely \
  python3-yaml python3-pil ffmpeg xvfb
```

## 2. 恢复和自检

整目录复制迁移包，在其中执行 `bash restore.sh`。它会先检查文件校验和，再解包到新建的 SYX、修复 PTV3 的安装路径、分别构建两个 catkin 工作空间，最后执行自检。遇到已有 SYX 目录会停止。系统包缺失导致构建中断时，补齐依赖后进入已解开的 SYX 继续执行下列命令。

```bash
bash reproduce/build.sh
bash reproduce/check.sh --require-bags
```

若使用 Git 克隆的代码，在 SYX 内执行构建脚本。单独恢复多媒体时在 SYX 的父目录执行 `cat SYX-media.tar.part-00 SYX-media.tar.part-01 | tar -xf -`，仅用于未放置回放数据的新副本。策略环境可解到 SYX/.ptv3 并执行 `.ptv3/bin/python .ptv3/bin/conda-unpack`，或通过 SYX_PPO_PYTHON 指定兼容解释器。策略加载本项目可信的本地权重。不要加载来源不明的模型文件。

## 3. 复看和重跑

在 SYX 根目录选择一条命令。回放不需要运行 Gazebo。每次结束后关掉相关窗口再开始下一项。

| 操作 | 命令 |
|---|---|
| 场景一原始规则图和实驶轨迹 | `bash reproduce/run.sh replay1` |
| 场景一自适应密集图，原速 | `bash reproduce/run.sh replay1 1 adaptive` |
| 场景二原始轨迹 | `bash reproduce/run.sh replay2` |
| 场景一重新仿真，冻结 PPO v3.1，种子 7602 | `bash reproduce/run.sh scene1` |
| 场景二重新仿真，启发式基线，种子 7501 | `bash reproduce/run.sh scene2` |
| TRG 山地或室内演示 | `bash reproduce/run.sh mountain` 或 `bash reproduce/run.sh indoor` |

重新仿真会启动独立 ROS 和无界面 Gazebo，并录制新 bag 到唯一的 run-* 目录，不会更新网络。请留足磁盘空间。自适应回放中黄色线是按传感器重建的 A* 预览，车辆沿旧轨迹行驶。即使种子一致，新仿真也可能因时序和物理引擎产生不同结果。

自检核对场景引用、机器人描述、编译产物、回放话题、冻结模型参数及场景一七次历史观测的选点。归档保留多轮测试和中断记录，正式回放只使用 nav3d/cloud1、cloud2。summit 是中断试验。历史输出文件中的绝对路径仅用于追溯。旧的后台训练脚本写入固定目录，不要直接用于覆盖已归档的实验。

未打包本机 ROS 控制台日志、屏幕转储、PID、系统目录或其他无关项目。此前已清理的 GANav 和 NEGS 数据不属于这套实验。

## 4. 文件与结果索引

- 冻结权重位于 LRAE/terrain_graph/artifacts/known_goal_v31_guard_hold_qualification_20261013/frozen/after.pt。全部 97 份 .pt 文件的相对路径和摘要见 reproduce/checkpoints.sha256。
- 两个场景的原始试验记录分别位于 LRAE/terrain_graph/artifacts/nav3d/cloud1/episode 和 cloud2/episode。可从 episode_summary.json、known_goal_result.json、goal_cycles.csv 开始。
- 两个完整成片位于 LRAE/paper/figures/rviz_3d_20261219/scene1_scout_ppo.mp4 和 scene2_scout_baseline.mp4。其余视频含重复副本和试录片段，不能作为独立试验计数。
- 实验目录都在 LRAE/terrain_graph/artifacts 下。旧配置中的 /home/ni/SYX 前缀指向原工作区，历史结果文件保留原文。
- 本地迁移目录中的 PTV3 包供本人同平台恢复，单独保存，不推入 Git 历史。系统 ROS 日志可能包含运行环境信息，已排除。请将未公开论文、实验结果与演示数据保存在私有位置。
