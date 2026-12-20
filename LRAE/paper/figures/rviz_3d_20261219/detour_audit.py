"""Scene 1, original frozen policy run. Execute after sourcing benchmark_env.sh."""
from pathlib import Path
import json, math, yaml
import numpy as np
import rosbag, rospy
from terrain_graph.execution_manager import (
    ExecutionConfig,
    ExecutionManagerCore,
    ExecutionNode,
    TargetInput,
)
from terrain_graph.core import TerrainGrid
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.font_manager import FontProperties

out = Path(__file__).resolve().parent
run = out.parents[2] / "terrain_graph/artifacts/nav3d/cloud1"
ep = run / "episode"
config = yaml.safe_load((ep / "rosparams.yaml").read_text())[
    "/greedy_execution_manager"
]
core = ExecutionManagerCore(
    ExecutionConfig(
        **{k: v for k, v in config.items() if k in ExecutionConfig.__dataclass_fields__}
    )
)
decisions = list(
    map(json.loads, (ep / "goal_decisions.jsonl").read_text().splitlines())
)
d = decisions[5]
goal = d["goal_map_xy"]
target = d["node_map_xy"]
core.active_target = TargetInput(
    d["node_id"],
    *target,
    d["score"],
    0,
    0,
    d["path_distance_m"],
    d["path_mean_risk"],
    True,
    d["sim_time_s"]
)


def read(b, topic, start, end):
    return [
        (t.to_sec(), m)
        for _, m, t in b.read_messages(
            topics=[topic],
            start_time=rospy.Time.from_sec(start),
            end_time=rospy.Time.from_sec(end),
        )
    ]


with rosbag.Bag(str(run / "navigation.bag")) as b:
    start = b.get_start_time()
    t0, g = next(
        (t, g)
        for t, g in read(b, "/terrain_graph/informative_graph", 1880, 1884)
        if 684 not in {n.id for n in g.nodes}
    )
    states = [
        (t, json.loads(m.data))
        for t, m in read(b, "/terrain_graph/execution_state", 1880, 1912)
    ]
with rosbag.Bag(str(run / "sensors.bag")) as b:
    xy = np.array(
        [
            (t, m.pose.pose.position.x, m.pose.pose.position.y)
            for t, m in read(b, "/laser_odom_init", 1878, 1917)
        ]
    )
    values = []
    for t, m in read(b, "/plane_OccMap", 1880, 1884):
        z = m.info
        grid = TerrainGrid(
            z.origin.position.x,
            z.origin.position.y,
            z.resolution,
            z.width,
            z.height,
            m.data,
        )
        values.append((t, grid.query(*target).raw_cost))
core.nodes = tuple(
    ExecutionNode(n.id, n.position.x, n.position.y, n.terrain_risk, n.visited)
    for n in g.nodes
)
core.edges = g.edges
core.pose = tuple(xy[xy[:, 0] <= t0][-1, 1:])
chosen, path, dist = core._reassociate_active_target()
print("graph", t0, "pose", core.pose, "reassociated", chosen, path, dist)
assert chosen == 611
for n in core.nodes:
    if math.dist(target, (n.x, n.y)) <= 2.1:
        print(
            n.node_id,
            core._plan_to(n.node_id),
            "goal distance",
            math.dist(goal, (n.x, n.y)),
        )
swap = next(
    t
    for t, a in states
    if a["planner_goal"] == [18.0, 16.0] and a["active_target_id"] == 684
)
failure = next(t for t, a in states if a["state"] == "FAILED")
block = next(t for t, v in values if v == 99)
print("block, reroute, failure, next", block, swap, failure, decisions[6]["sim_time_s"])
print("start", start, "last pose", xy[xy[:, 0] < failure][-1])
print(
    "minimum distance to original",
    min(
        a["current_goal_distance_m"] for t, a in states if a["active_target_id"] == 684
    ),
)
navy = "#102F46"
gray = "#48667A"
red = "#BF412A"
teal = "#00786E"
blue = "#2562A5"
font = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"


def fp(size):
    return FontProperties(fname=font, size=size)


def txt(x, y, s, size=15, c=navy):
    fig.text(x, y, s, fontproperties=fp(size), color=c, va="top", linespacing=1.55)


def page(n, title):
    global fig
    fig = plt.figure(figsize=(16, 9), facecolor="white")
    txt(
        0.05,
        0.955,
        "LRAE    /    SCENE 01                                   " + n,
        13,
        teal,
    )
    txt(0.05, 0.892, title, 27)
    fig.add_artist(
        plt.Line2D([0.05, 0.95], [0.8, 0.8], color="#C0D4DB", transform=fig.transFigure)
    )


def finish(pdf, name):
    fig.savefig(out / name, dpi=130)
    frame = plt.figure(figsize=(16, 9))
    frame.add_axes([0, 0, 1, 1]).imshow(plt.imread(str(out / name)))
    frame.axes[0].axis("off")
    frame.set_dpi(130)
    frame.set_size_inches(16, 9)
    pdf.savefig(frame, dpi=130)
    plt.close(frame)
    plt.close(fig)


with PdfPages(out / "scene1_detour_TADPO.pdf") as pdf:
    page("01     执行日志复盘", "原目标失效后，车辆折返到替代点，却仍按原目标判定到达")
    ax = fig.add_axes([0.055, 0.185, 0.42, 0.56])
    ax.set_aspect("equal")
    ax.set_xlim(17.25, 20.65)
    ax.set_ylim(15.4, 18.62)
    ax.set_xlabel("map X  (m)", color=gray)
    ax.set_ylabel("map Y  (m)", color=gray)
    ax.set_xticks([17.5, 18, 18.5, 19, 19.5, 20, 20.5])
    ax.tick_params(colors=gray, labelsize=11)
    ax.grid(color="#e0e9ed")
    ax.set_axisbelow(True)
    for spine in ax.spines.values():
        spine.set_visible(False)
    ax.plot([18, 18], [16, 18], ls="--", lw=2, color="#78919e")
    for l, r, color in [
        (1880.373, swap, blue),
        (swap, failure, red),
        (1911.505, 1917, teal),
    ]:
        arr = xy[(xy[:, 0] >= l) & (xy[:, 0] <= r), 1:]
        ax.plot(*arr.T, lw=3.5, color=color)
        i = len(arr) // 4
        ax.annotate(
            "",
            xy=arr[i + 2],
            xytext=arr[i],
            arrowprops=dict(arrowstyle="-|>", color=color, mutation_scale=19, lw=2),
        )
    for x, y, label, col, dy in [
        (18, 18, "684  原目标", red, 0.17),
        (20, 18, "759  备选点", gray, 0.17),
        (18, 16, "611  替代点", navy, -0.36),
    ]:
        ax.scatter(x, y, s=135, facecolor="white", edgecolor=col, lw=3, zorder=5)
        ax.text(x, y + dy, label, fontproperties=fp(13), color=col, ha="center")
    ax.text(18.10, 17, "2.00 m", color=gray, fontsize=13)
    ax.text(19.22, 16.42, "重新出发", fontproperties=fp(12), color=teal)
    txt(0.50, 0.742, "02:27    PPO 选中节点 684", 17, blue)
    txt(
        0.50, 0.683, "当时路径可执行。约 1.4 秒后，目标栅格代价从 35 升至 99，\n达到阻塞阈值。更新后的图移除了该节点。", 14, gray
    )
    txt(0.50, 0.555, "02:30    执行器把局部目标改为 611", 17, red)
    txt(
        0.50,
        0.496,
        "三个备选点都距原目标 2 米，按编号优先选择了 611。\n两点间距大于 1.5 米到达容差，停在 611 无法完成原任务。",
        14,
        gray,
    )
    txt(0.50, 0.367, "02:58    判定无进展，随后重新选点", 17, teal)
    txt(
        0.50,
        0.308,
        "第 6 段持续 30 秒，车行驶 2.50 米，距终点反而增加 0.50 米。\n第 7 次决策选中 1511，车辆最终到达终点。",
        14,
        gray,
    )
    txt(
        0.05,
        0.091,
        "图为 map 坐标系下的激光里程计。时间从原始数据包开始计，按 1 倍速换算。蓝色为初始行驶，红色为折返，绿色为重新选点后行驶。",
        11,
        gray,
    )
    txt(
        0.05,
        0.051,
        "数据源    cloud1  /  navigation.bag · sensors.bag · episode/goal_cycles.csv · ppo_goal_audit.json     |     规则图，冻结 PPO v3.1，单次运行",
        10,
        gray,
    )
    finish(pdf, "scene1_detour.png")
    page("02     文献与实验设计", "先验证目标切换机制，再用 TADPO 研究高层选点")
    for x, h, lines, col in [
        (
            0.05,
            "本次实验能说明什么",
            [
                "第 6 次决策有 40 个候选点，\n仅 2 个比当前车位更接近终点。",
                "684 的路径平均风险较低，\n759 的几何进展更大。",
                "前者随后被判阻塞。一次失败\n不足以判定 PPO 训练不充分。",
            ],
            red,
        ),
        (
            0.36,
            "TADPO 的做法",
            [
                "教师 PPO 跟随 MPPI 加密的路点。\n学生只获得稀疏路点。",
                "学生用自身轨迹做 PPO 更新。\n另从固定教师轨迹中学习。",
                "仅当教师回报超过学生价值估计，\n且动作概率比未超上限时蒸馏。\n蒸馏时冻结价值网络。",
            ],
            blue,
        ),
        (
            0.675,
            "迁移到图上选点",
            [
                "先冻结策略，比较原执行器与\n目标失效后重新选点的执行器。",
                "再让教师和学生共享候选节点。\n教师可利用更完整的地形信息，\n输出节点概率并记录实际回报。",
                "比较成功率、折返距离、停滞时间\n及累计风险。单独检验蒸馏收益。",
            ],
            teal,
        ),
    ]:
        txt(x, 0.738, h, 18, col)
        for j, s in enumerate(lines):
            txt(x, 0.645 - j * 0.171, s, 14, navy)
    txt(
        0.05,
        0.135,
        "迁移边界    原论文输出油门与转向，本项目拟输出子目标节点。两种动作空间不同，需要重新定义教师和学生共享的动作。",
        13,
        teal,
    )
    txt(
        0.05,
        0.067,
        "Wu et al.  (2026)    TADPO: Reinforcement Learning Goes Off-road    ·    arXiv:2603.05995    ·    Sec. IV–V, Algorithm 1    ·    https://arxiv.org/abs/2603.05995",
        11,
        gray,
    )
    finish(pdf, "tadpo_transfer.png")
