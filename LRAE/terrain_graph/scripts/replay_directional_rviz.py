#!/usr/bin/env python3
"""Replay recorded robot and graph messages through the real RViz render panel."""
import argparse
import csv
import json
import os
import subprocess
import time
import sys
from pathlib import Path

import numpy as np
import rosbag
import rospy
from PyQt5 import QtCore, QtGui, QtWidgets
from rviz import bindings as rviz
from route_profile import Foreground, Profile, side_view
from terrain_sensor_layers import SensorLayers, ramp
from terrain_scene_3d import Scene, MarkerArray, ROOT

FPS = 24
W, H = 1920, 1080


def load(folder):
    poses, graphs, states = [], [], []
    with rosbag.Bag(str(folder / "navigation.bag")) as bag:
        for topic, m, t in bag.read_messages(
            topics=[
                "/base_pose_ground_truth",
                "/terrain_graph/informative_graph",
                "/terrain_graph/execution_state",
            ]
        ):
            if topic.endswith("ground_truth"):
                p, q = m.pose.pose.position, m.pose.pose.orientation
                poses.append((m.header.stamp.to_sec(), p.x, p.y, p.z, q.x, q.y, q.z, q.w))
            elif topic.endswith("informative_graph"):
                graphs.append((t.to_sec(), m))
            elif topic.endswith("execution_state"):
                states.append((t.to_sec(), json.loads(m.data)))
    return np.array(poses), graphs, states


def panel(relief):
    f = rviz.VisualizationFrame()
    f.setSplashPath("")
    f.initialize()
    cfg = rviz.Config()
    rviz.YamlConfigReader().readFile(
        cfg,
        str(
            ROOT / "terrain_graph/config/relief.rviz"
            if relief
            else ROOT / "terrain_graph/config/directional_3d.rviz"
        ),
    )
    f.load(cfg)
    f.setMenuBar(None)
    f.setStatusBar(None)
    f.setHideButtonVisibility(False)
    for bar in f.findChildren(QtWidgets.QToolBar):
        bar.hide()
    f.resize(W, H + 40)
    f.show()
    return f


def sensor_frames(folder):
    source = folder / "sensors.bag"
    with rosbag.Bag(str(source if source.exists() else folder / "navigation.bag")) as bag:
        for name, msg, stamp in bag.read_messages(
            topics=["/registered_point_cloud", "/plane_OccMap"]
        ):
            yield stamp.to_sec(), name, msg


def elevation_image(world, extent):
    y, x = np.mgrid[extent:-extent:360j, -extent:extent:360j]
    z = world.interp(x, y)
    z = np.nan_to_num(z)
    value = (z - z.min()) / np.ptp(z)
    rgb = ramp(
        value.ravel(),
        [(11, 52, 99), (10, 147, 173), (104, 205, 153), (245, 212, 114), (251, 117, 70)],
    )
    rgb = rgb.reshape((*z.shape, 3))
    slope_y, slope_x = np.gradient(z)
    rgb *= np.clip(0.92 + 3 * (slope_y - slope_x), 0.56, 1.17)[:, :, None]
    rgb = np.clip(rgb, 0, 255).astype(np.uint8)
    return (
        QtGui.QImage(rgb.data, 360, 360, 1080, QtGui.QImage.Format_RGB888).copy(),
        z.min(),
        z.max(),
    )


def label(
    img,
    scene,
    policy,
    elapsed,
    remain,
    step,
    counts,
    speed,
    reached,
    ratio,
    inset,
    extent,
    xy,
    goal,
    ids,
    edge_scores,
    failed_step,
    profile=None,
    stamp=None,
):
    p = QtGui.QPainter(img)
    p.setRenderHint(QtGui.QPainter.Antialiasing)
    p.setRenderHint(QtGui.QPainter.TextAntialiasing)
    p.scale(W / 1280, H / 720)

    def text(x, y, s, size=17, c="#f5fafc", bold=False):
        font = QtGui.QFont("Noto Sans CJK SC")
        font.setPixelSize(size)
        font.setBold(bold)
        p.setFont(font)
        p.setPen(QtGui.QColor(c))
        p.drawText(x, y, s)

    def box(x, y, w, h):
        p.setBrush(QtGui.QColor(8, 23, 34, 225))
        p.setPen(QtGui.QColor(165, 224, 240, 65))
        p.drawRoundedRect(QtCore.QRectF(x, y, w, h), 12, 12)

    box(24, 23, 323, 78)
    text(43, 55, "0%d" % scene, 26, "#67ebdc", True)
    text(93, 54, "三维地形导航", 20, bold=True)
    text(246, 53, "SCOUT", 14, "#9cbccc", True)
    text(44, 83, "方向感知 A*    /    " + policy, 15, "#cfdee5")
    box(965, 23, 291, 78)
    text(984, 49, "距终点", 14, "#bcd2de")
    text(984, 83, "%.2f m" % remain, 24, bold=True)
    text(1130, 49, "导航状态", 14, "#bcd2de")
    text(
        1130,
        82,
        "已到达" if reached else ("子目标  %02d" % step if step else "初始化"),
        18,
        "#63f7d0" if reached else "#ffcf67",
        True,
    )
    if ids and not reached:
        box(965, 113, 291, 43)
        text(984, 141, "目标节点  " + str(ids[-1]), 15, "#ffcf67", True)
        key = tuple(sorted(ids[-2:]))
        score = edge_scores.get(key)
        if score is not None:
            text(1120, 141, "末段风险  %.2f" % score, 14, "#e4f0fc")
    if failed_step:
        box(965, 167, 291, 41)
        text(982, 194, "子目标 %02d 停滞，重新选点" % failed_step, 15, "#ffbc6b", True)
    box(24, 115, 186, 229)
    text(38, 140, "场景高程", 15, bold=True)
    text(172, 140, "N ↑", 12, "#a8cddc", True)
    tile, mn, mx = inset
    p.drawImage(QtCore.QRect(38, 151, 158, 158), tile)

    def screen(pos):
        return QtCore.QPointF(117 + 79 * pos[0] / extent, 230 - 79 * pos[1] / extent)

    p.setPen(QtGui.QPen(QtGui.QColor("#091a27"), 3.6))
    p.drawPolyline(QtGui.QPolygonF([screen(pt) for pt in xy]))
    p.setPen(QtGui.QPen(QtGui.QColor("#41ffff"), 1.8))
    p.drawPolyline(QtGui.QPolygonF([screen(pt) for pt in xy]))
    for pos, c in ((goal, "#ff2750"), (xy[-1], "#ffffff")):
        p.setPen(QtGui.QPen(QtGui.QColor("#102033"), 1.7))
        p.setBrush(QtGui.QColor(c))
        p.drawEllipse(screen(pos), 4.7, 4.7)
    text(38, 332, "%.1f m" % mn, 12, "#9adffa")
    text(157, 332, "%.1f m" % mx, 12, "#ffd792")
    heightbar = QtGui.QLinearGradient(87, 0, 149, 0)
    for v, c in [(0, "#0c386c"), (0.3, "#14a9b3"), (0.6, "#8bd495"), (1, "#ff8040")]:
        heightbar.setColorAt(v, QtGui.QColor(c))
    p.fillRect(87, 323, 62, 6, heightbar)
    box(24, 636, 1232, 63)
    text(44, 665, "低风险", 14)
    grad = QtGui.QLinearGradient(99, 0, 207, 0)
    for x, c in [(0, "#40e69b"), (0.5, "#ffe468"), (1, "#ff4941")]:
        grad.setColorAt(x, QtGui.QColor(c))
    p.fillRect(99, 654, 108, 7, grad)
    text(219, 665, "高风险", 14)
    for j, (name, c) in enumerate([("规划路径", "#ffbd15"), ("已行驶", "#14ddff"), ("终点范围", "#ff405e")]):
        x = 303 + j * 117
        p.fillRect(x, 656, 22, 4, QtGui.QColor(c))
        text(x + 31, 665, name, 14)
    text(672, 665, "节点 %d   连边 %d" % counts, 14, "#d4e8ef")
    text(859, 665, "激光点云", 14, "#8ce3ff")
    text(962, 665, "仿真  %05.1f s" % elapsed, 15)
    text(1153, 665, "RViz   %g×" % speed, 15, "#b7d6e6")
    p.fillRect(44, 681, 1192, 3, QtGui.QColor("#395462"))
    p.fillRect(44, 681, round(1192 * ratio), 3, QtGui.QColor("#67ebdc"))
    if profile:
        profile.draw(p, box, text, stamp)
    p.end()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("folder", type=Path)
    parser.add_argument("--speed", type=float, default=3)
    parser.add_argument("--preview", type=float)
    parser.add_argument("--relief", action="store_true")
    parser.add_argument("--samples", type=float, nargs="+")
    args = parser.parse_args()
    folder = args.folder.resolve()

    def read(key):
        return json.loads((folder / "episode" / (key + ".json")).read_text())

    info, mon = read("run_metadata"), read("known_goal_result")
    with (folder / "episode/goal_cycles.csv").open() as stream:
        failures = [
            (float(r["finished_time"]), int(r["target_sequence"]))
            for r in csv.DictReader(stream)
            if r["result"] == "FAILED" and "stalled" in r["cancel_reason"]
        ]
    scene = info["scene_id"]
    poses, graphs, states = load(folder)
    start, end = mon["first_pose_sim_time_s"], mon["last_pose_sim_time_s"]
    if args.preview is not None:
        end = min(end, poses[-1, 0])
    assert poses[0, 0] <= start + 0.1 and poses[-1, 0] >= end - 0.1
    goal = np.array(mon["goal_world_xy"])
    spawn = poses[np.searchsorted(poses[:, 0], start), 1:3]
    a = read("goal_frame_calibration")["map_to_world"]
    matrix = np.array([[a["r00"], a["r01"], a["tx"]], [a["r10"], a["r11"], a["ty"]]])
    print("bag", len(poses), len(graphs), len(states), "range", start, end, flush=True)
    app = QtWidgets.QApplication([])
    rospy.init_node("directional_replay", anonymous=True, disable_signals=True)
    world = Scene(scene)
    if args.relief:
        for m in world.static:
            if m.ns == "relief":
                m.scale.x = 0.025
                m.color.a = 0.76
            if m.ns == "terrain":
                for col in {id(c): c for c in m.colors}.values():
                    col.r, col.g, col.b = [
                        min(1, max(0.045, (c - 0.36) * 1.45 + 0.38)) for c in (col.r, col.g, col.b)
                    ]
    foreground = Foreground(world) if args.relief else None
    extent = 16 if scene == 1 else 30
    inset = elevation_image(world, extent)
    stream = sensor_frames(folder)
    item = next(stream, None)
    layers = SensorLayers(world, matrix)
    last_layer = -float("inf")
    world.static.extend(world.flag(spawn, 0) + world.flag(goal, 1))
    pubs = [
        rospy.Publisher("/nav3d/" + name, MarkerArray, queue_size=2, latch=True)
        for name in ["scene", "topology", "vehicle"]
    ]
    f = panel(args.relief)
    view = f.getManager().getViewManager().getCurrent()

    def pump(sec):
        until = time.monotonic() + sec
        while True:
            app.processEvents()
            if time.monotonic() >= until:
                break
            time.sleep(0.002)

    pubs[0].publish(MarkerArray(world.static))
    pump(1.3)
    print("RViz subscribers", [p.get_num_connections() for p in pubs], flush=True)
    assert min(p.get_num_connections() for p in pubs) > 0
    n = int(np.ceil((end - start) / args.speed * FPS))
    preview = args.preview is not None or bool(args.samples)
    if not preview:
        proc = subprocess.Popen(
            [
                "ffmpeg",
                "-loglevel",
                "error",
                "-y",
                "-f",
                "rawvideo",
                "-pix_fmt",
                "bgra",
                "-s",
                f"{W}x{H}",
                "-r",
                str(FPS),
                "-i",
                "-",
                "-an",
                "-c:v",
                "libx264",
                "-preset",
                "veryfast",
                "-threads",
                "4",
                "-crf",
                "16",
                "-pix_fmt",
                "yuv420p",
                "-movflags",
                "+faststart",
                str(folder / ("relief.mp4" if args.relief else "rviz_terrain.mp4")),
            ],
            stdin=subprocess.PIPE,
        )
    gi, si = -1, -1
    edge_scores = {}
    loc, counts = {}, (0, 0)
    trace_poses = poses[(poses[:, 0] >= start) & (poses[:, 0] <= end)][::5]
    trace = world.surface(trace_poses[:, 1:3], 0.18)
    profile = Profile(world, trace_poses) if args.relief else None
    selection = (
        [round(t * FPS / args.speed) for t in args.samples]
        if args.samples
        else [round(n * args.preview)]
        if preview
        else range(n + 1 + FPS * 3)
    )
    for i in selection:
        t = min(end, start + i * args.speed / FPS)
        pose = poses[min(np.searchsorted(poses[:, 0], t), len(poses) - 1), 1:]
        if t - last_layer >= 0.45 or t == end and last_layer < end:
            latest = {}
            while item is not None and item[0] <= t:
                latest[item[1]] = item[2]
                item = next(stream, None)
            if "/registered_point_cloud" in latest:
                layers.scan(latest["/registered_point_cloud"])
            if "/plane_OccMap" in latest:
                layers.grid(latest["/plane_OccMap"])
            last_layer = t
        old = gi
        while gi + 1 < len(graphs) and graphs[gi + 1][0] <= t:
            gi += 1
        while si + 1 < len(states) and states[si + 1][0] <= t:
            si += 1
        if gi != old:
            g = graphs[gi][1]
            marks, loc = world.topology(g, matrix, pose[:2])
            if args.relief:
                for mark in marks:
                    mark.color.a = 0.7
                    for color in mark.colors:
                        color.a *= 0.62
            edge_scores = {
                tuple(sorted((e.from_id, e.to_id))): (2 * e.mean_risk + e.max_risk) / 3
                for e in g.edges
                if e.execution_safe
            }
            counts = len(loc), sum(e.execution_safe for e in g.edges)
            pubs[1].publish(MarkerArray(marks))
        state = states[si][1] if si >= 0 else {}
        ids = state.get("active_path_node_ids", [])
        k = np.searchsorted(trace_poses[:, 0], t)
        route = world.route(loc, ids, pose, trace[:k])
        if args.relief:
            for mark in route:
                if mark.type == mark.LINE_STRIP:
                    mark.scale.x *= 0.68
        pubs[2].publish(MarkerArray(world.vehicle(pose) + route))
        # Follow the measured position, pulling out to reveal the full route at the end.
        lo, hi = np.searchsorted(poses[:, 0], [t - 1.2, t + 1.2])
        focus = poses[lo:hi, 1:4].mean(0)
        opening = min(1.0, i / (FPS * 5))
        opening = opening**2 * (3 - 2 * opening)
        focus[:2] += (goal - spawn) / np.linalg.norm(goal - spawn) * (0.18 + 0.82 * opening)
        zoom = min(1.0, max(0.0, (i - n + FPS * 2) / (FPS * 4)))
        zoom = zoom * zoom * (3 - 2 * zoom)
        center = np.r_[(goal + spawn) * 0.5, 1.0]
        focus = focus * (1 - zoom) + center * zoom
        cruise = (12.4 if scene == 1 else 10.6) + 1.45 * np.sin(4 * np.pi * i / n)
        dist = (5.3 + (cruise - 5.3) * opening) * (1 - zoom) + (46 if scene == 1 else 26) * zoom
        view.subProp("Distance").setValue(float(dist))
        view.subProp("Pitch").setValue(
            float(
                (0.66 + 0.17 * opening + 0.06 * np.sin(4 * np.pi * i / n)) * (1 - zoom)
                + 1.19 * zoom
            )
        )
        view.subProp("Yaw").setValue(
            float(
                (5.30 if scene == 1 else 4.98)
                + 0.22 * np.sin(2 * np.pi * i / n)
                + (
                    0.98 * max(0.0, 1 - i / (n * 0.22)) ** 2
                    if scene == 1
                    else -0.55 * (1 - opening)
                )
            )
        )
        if args.relief:
            focus[:2] -= (goal - spawn) / np.linalg.norm(goal - spawn) * 0.7 * opening * (1 - zoom)
            cam = side_view(view, scene, t - start, zoom, focus)
            changed = foreground.update(pose, cam)
            if changed:
                pubs[0].publish(MarkerArray(changed))
        for key, value in zip("XYZ", focus):
            view.subProp("Focal Point").subProp(key).setValue(float(value))
        pump(0.95 if i == 0 or preview else 0.038)
        img = (
            app.primaryScreen()
            .grabWindow(f.winId(), 0, 0, W, H)
            .toImage()
            .convertToFormat(QtGui.QImage.Format_RGB32)
        )
        assert img.width() == W and img.height() == H
        label(
            img,
            scene,
            "冻结 PPO" if info["policy"] == "goal_ppo_v3" else "启发式选点",
            t - start,
            np.linalg.norm(pose[:2] - goal),
            state.get("target_sequence", 0),
            counts,
            args.speed,
            i >= n and mon["status"] == "REACHED",
            min(i / n, 1.0),
            inset,
            extent,
            trace_poses[: max(k, 1) : 3, 1:3],
            goal,
            ids,
            edge_scores,
            next((k for at, k in failures if 0 <= t - at < args.speed * 2.5), 0),
            profile,
            t,
        )
        if preview or i in (0, n // 4, n // 2, 3 * n // 4, n + FPS * 3):
            img.save(
                str(
                    folder
                    / (
                        "relief_%05d.png" % i
                        if args.relief
                        else "preview.png"
                        if preview
                        else "hd_%05d.png" % i
                    )
                )
            )
        if not preview:
            proc.stdin.write(img.bits().asstring(img.byteCount()))
        if i % 100 == 0:
            print(i, n, counts, flush=True)
    if not preview:
        proc.stdin.close()
        assert proc.wait() == 0
    sys.stdout.flush()
    os._exit(0)


if __name__ == "__main__":
    main()
