"""Plot the same sampled route elevations as the RViz video against XY odometry."""
import argparse
import json
from pathlib import Path
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from replay_directional_rviz import load, Scene, Profile


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("out", type=Path)
    parser.add_argument("folders", nargs="+", type=Path)
    opts = parser.parse_args()
    opts.out.mkdir(parents=True, exist_ok=True)
    plt.rcParams.update(
        {
            "font.family": "Noto Sans CJK SC",
            "axes.unicode_minus": False,
            "pdf.fonttype": 42,
            "font.size": 10,
        }
    )
    fig, ax = plt.subplots(figsize=(10, 4.9))
    fig.subplots_adjust(top=0.76, bottom=0.16, left=0.09, right=0.96)
    colors = ["#126b93", "#c56520", "#647980"]
    names = ["场景一 · 穿越谷地", "场景二 · 丘顶路线", "场景二 · 原路线"]
    for folder, name, color in zip(opts.folders, names, colors):
        meta = json.loads((folder / "episode/run_metadata.json").read_text())
        mon = json.loads((folder / "episode/known_goal_result.json").read_text())
        pose, _, _ = load(folder)
        p = pose[
            (pose[:, 0] >= mon["first_pose_sim_time_s"])
            & (pose[:, 0] <= mon["last_pose_sim_time_s"])
        ][::5]
        r = Profile(Scene(meta["scene_id"]), p)
        t = r.t - r.t[0]
        np.savetxt(
            opts.out / (folder.name + "_profile.csv"),
            np.c_[t, r.d, p[:, 1:3], r.z],
            delimiter=",",
            header="elapsed_sim_s,horizontal_distance_m,world_x_m,world_y_m,ground_z_m",
            comments="",
            fmt="%.5f",
        )
        print(name, "range", r.z.min(), r.z.max(), "low/high at", t[r.z.argmin()], t[r.z.argmax()])
        ax.plot(r.d, r.z, lw=2.5, color=color, label=f"{name}   高差 {np.ptp(r.z):.2f} m")
        for j in (r.z.argmin(), r.z.argmax()):
            if r.d[j] < 1:
                continue
            ax.scatter(r.d[j], r.z[j], color=color, edgecolor="white", s=54, zorder=4)
            ax.annotate(
                f"{r.z[j]:.2f} m",
                (r.d[j], r.z[j]),
                xytext=(0, 10 if r.z[j] > 0.5 else -17),
                textcoords="offset points",
                color=color,
                ha="center",
                weight="bold",
            )
    ax.set(xlim=(0, 44), ylim=(-1.5, 3.6), xlabel="累计水平里程（m）", ylabel="地面高程（m）")
    ax.set_axisbelow(True)
    ax.grid(axis="y", color="#d8e1e7")
    for spine in ax.spines.values():
        spine.set_visible(False)
    ax.tick_params(length=0, pad=7, colors="#374956")
    ax.legend(loc="lower left", bbox_to_anchor=(-0.02, 1.01), ncol=3, frameon=False)
    fig.text(0.073, 0.93, "Scout 实际导航轨迹的地面高程剖面", size=16, weight="bold", color="#132f46")
    fig.text(0.075, 0.018, "沿记录的车辆水平坐标在场景地表网格上插值。高差为沿途最高与最低地面高程之差。", color="#536570", size=9)
    for ext in ["pdf", "png"]:
        fig.savefig(opts.out / ("route_relief." + ext), dpi=220)


if __name__ == "__main__":
    main()
