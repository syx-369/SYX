"""Scene 1 group meeting figure. Run under scripts/benchmark_env.sh."""
import json
from pathlib import Path
import numpy as np
import rosbag, rospy
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
from matplotlib.patches import Circle, Rectangle
from matplotlib.backends.backend_pdf import PdfPages

out = Path(__file__).resolve().parent
run = out.parents[2] / "terrain_graph/artifacts/nav3d/cloud1"
with rosbag.Bag(str(run / "sensors.bag")) as bag:
    xy = np.array(
        [
            (t.to_sec(), m.pose.pose.position.x, m.pose.pose.position.y)
            for _, m, t in bag.read_messages(
                topics=["/laser_odom_init"],
                start_time=rospy.Time(1880),
                end_time=rospy.Time(1918),
            )
        ]
    )
with rosbag.Bag(str(run / "navigation.bag")) as bag:
    states = [
        (t.to_sec(), json.loads(m.data))
        for _, m, t in bag.read_messages(
            topics=["/terrain_graph/execution_state"],
            start_time=rospy.Time(1880),
            end_time=rospy.Time(1912),
        )
    ]
swap = next(
    t
    for t, a in states
    if a["planner_goal"] == [18.0, 16.0] and a["active_target_id"] == 684
)
fail = next(t for t, a in states if a["state"] == "FAILED")
closest = min(
    a["current_goal_distance_m"] for _, a in states if a["active_target_id"] == 684
)
navy = "#122F46"
muted = "#486179"
red = "#C13826"
teal = "#00776C"
blue = "#1659B7"
line = "#CBD9E2"
fig = plt.figure(figsize=(16, 9), dpi=150, facecolor="white")


def font(s, b=False):
    return FontProperties(
        fname="/usr/share/fonts/opentype/noto/NotoSansCJK-"
        + ("Bold" if b else "Regular")
        + ".ttc",
        size=s,
    )


def label(x, y, v, s, c=navy, b=False):
    fig.text(x, y, v, va="center", fontproperties=font(s, b), color=c)


def rect(x, y, w, h, c):
    fig.add_artist(
        Rectangle((x, y), w, h, transform=fig.transFigure, color=c, lw=0, zorder=-1)
    )


label(
    0.044,
    0.945,
    "场景一    /    第 6 次决策复盘                                        冻结 PPO v3.1    ·    规则拓扑图",
    13,
    teal,
    True,
)
label(0.044, 0.862, "机器人为何折返？执行目标换了，到达判据仍指向原目标", 28, navy, True)
rect(0.044, 0.802, 0.912, 0.002, line)
rect(0.044, 0.176, 0.482, 0.598, "#F4F8FB")
ax = fig.add_axes([0.05, 0.205, 0.47, 0.505])
ax.set_aspect("equal")
ax.set_xlim(15.24, 20.83)
ax.set_ylim(15.29, 18.84)
ax.axis("off")


def txt(x, y, v, s=12, c=navy, b=False, ha="center"):
    ax.text(x, y, v, ha=ha, va="center", fontproperties=font(s, b), color=c, zorder=9)


ax.add_patch(Circle((18, 18), 1.5, color="#DCE9FB", alpha=0.85, lw=0))
ax.add_patch(Circle((18, 18), 1.5, fill=False, ls="--", lw=1.5, ec="#739ED2"))
for x, y in [(16, 18), (20, 18), (18, 16)]:
    ax.plot([18, x], [18, y], ls=(0, (3, 3)), color="#8099AB", lw=1.3)
for x in [16, 20]:
    ax.scatter(x, 18, s=150, facecolor="white", edgecolor=muted, lw=2, zorder=5)
    txt(x, 18.29, ("613" if x == 16 else "759") + "  备选", 12, muted, True)
ax.scatter(18, 18, s=270, c=red, marker="X", zorder=6)
txt(18, 18.33, "684  原目标失效", 14, red, True)
txt(17.32, 17.38, "到达范围", 12, blue, True)
txt(17.32, 17.12, "半径 1.50 m", 11, blue)
txt(18.47, 17.52, "2.00 m", 12, muted, True)
ax.scatter(18, 16, s=200, facecolor="white", edgecolor=navy, lw=2.5, zorder=7)
txt(17.98, 15.56, "611  替代点", 13, navy, True)
for left, right, col in [
    (1880.373, swap, blue),
    (swap, fail, red),
    (1911.505, 1917.8, teal),
]:
    a = xy[(xy[:, 0] >= left) & (xy[:, 0] < right), 1:]
    ax.plot(*a.T, lw=3.6, c=col, solid_capstyle="round", zorder=5)
    i = np.argmin(abs(a[:, 0] - ({blue: 18.8, red: 18.25, teal: 18.66}[col])))
    ax.annotate(
        "",
        xy=a[min(i + 1, len(a) - 1)],
        xytext=a[max(0, i - 1)],
        arrowprops=dict(arrowstyle="-|>", mutation_scale=20, lw=2, color=col),
        zorder=8,
    )
txt(19.62, 15.92, "初始行驶", 11, blue, True)
txt(16.89, 16.19, "折返", 12, red, True)
txt(19.84, 17.24, "重新出发", 12, teal, True)
ax.annotate(
    "",
    xy=(20.48, 18.74),
    xytext=(20.16, 18.42),
    arrowprops=dict(arrowstyle="->", color=teal, lw=2),
)
txt(19.76, 18.64, "终点方向", 10, teal)
ax.plot([15.54, 16.54], [15.54] * 2, lw=2, c=muted)
txt(16.04, 15.73, "1 m", 10, muted)
label(0.059, 0.741, "局部实驶轨迹", 14, navy, True)
label(0.059, 0.197, "实线为激光里程计轨迹，灰色虚线表示与原目标的距离。", 11, muted)
for y, num, title, body, color in [
    (
        0.733,
        "01",
        "地图更新，原目标变为阻塞",
        "PPO 选中 684 时，该点可通行。约 1.4 秒后，\n栅格代价从 35 升至 99，构图时移除了该点。",
        blue,
    ),
    (
        0.534,
        "02",
        "三个替代点等距，执行器选了 611",
        "三个点都距 684 两米。执行器按编号从小到大\n检查可达性，先选中 611，车随即折返。",
        red,
    ),
    (
        0.335,
        "03",
        "车已靠近 611，仍未满足到达条件",
        f"系统仍按距 684 不超过 1.50 米判定到达。\n最近距离为 {closest:.2f} 米，30 秒后超时并重新选点。",
        teal,
    ),
]:
    label(0.554, y, num, 16, color, True)
    label(0.594, y, title, 16, navy, True)
    label(0.594, y - 0.083, body, 13.6, muted)
rect(0.044, 0.055, 0.912, 0.096, navy)
label(0.061, 0.105, "第 6 段", 14, "white", True)
label(0.159, 0.105, "耗时 30 秒", 15, "white", True)
label(0.318, 0.105, "行驶 2.50 米", 15, "white", True)
label(0.503, 0.105, "距终点增加 0.50 米", 15, "#FFBA98", True)
label(0.748, 0.105, "第 7 次决策后到达终点", 14, "#9AEAD9", True)
label(
    0.045,
    0.028,
    "数据来源    cloud1 / navigation.bag、sensors.bag、goal_cycles.csv、ppo_goal_audit.json      ·      单次执行记录，无法据此判断 PPO 训练是否充分。",
    10,
    muted,
)
png = out / "detour_explained.png"
fig.savefig(str(png), dpi=180)
with PdfPages(str(png.with_suffix(".pdf"))) as pdf:
    page = plt.figure(figsize=(16, 9))
    a = page.add_axes([0, 0, 1, 1])
    a.imshow(plt.imread(str(png)))
    a.axis("off")
    pdf.savefig(page, dpi=180)
