"""RViz world overlays. This module is never imported by the planner."""
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from geometry_msgs.msg import Point, Quaternion, Vector3
from std_msgs.msg import ColorRGBA
from tf.transformations import quaternion_from_matrix, quaternion_matrix, rotation_matrix
from visualization_msgs.msg import Marker, MarkerArray
from scipy.interpolate import LinearNDInterpolator, NearestNDInterpolator
from build_full_scene_costmap_figure import load_mesh
from build_scene1_reference_candidate import model_path, pose_matrix, collada_meshes, apply_matrix

ROOT = Path(__file__).resolve().parents[2]


def marker(ns, idx, kind, rgb, size=1.0, alpha=1.0):
    m = Marker()
    m.header.frame_id = "world"
    m.ns, m.id, m.type = ns, idx, kind
    m.pose.orientation.w = 1
    m.scale = Vector3(size, size, size)
    m.color = ColorRGBA(*rgb, alpha)
    return m


def mesh(ns, idx, file, matrix, rgb, scale=(1.0, 1.0, 1.0)):
    m = marker(ns, idx, Marker.MESH_RESOURCE, rgb)
    m.mesh_resource = file.resolve().as_uri()
    m.scale = Vector3(*scale)
    m.pose.position = Point(*matrix[:3, 3])
    m.pose.orientation = Quaternion(*quaternion_from_matrix(matrix))
    return m


def risk_color(r):
    t = min(1.0, max(0.0, r / 0.68))
    low, mid, high = (0.09, 1.0, 0.35), (1.0, 0.95, 0.12), (1.0, 0.04, 0.04)
    a, b, f = (low, mid, t * 2) if t < 0.5 else (mid, high, t * 2 - 1)
    return tuple(x + (y - x) * f for x, y in zip(a, b))


class Scene:
    def __init__(self, scene, textured=False):
        if textured:
            from rviz_materials import Materials
            self.materials = Materials()
        w = ET.parse(ROOT / ("simworld/worlds/map_scene_%d.world" % scene)).find("world")
        saved = {m.get("name"): m.findtext("pose") for m in w.findall("state/model")}
        self.static = []
        # Fine metric reference outside the edge of the terrain.
        grid = marker("reference", 0, Marker.LINE_LIST, (0.26, 0.42, 0.50), 0.018, 0.32)
        for j in range(-64, 65, 2):
            grid.points.extend(
                [Point(j, -64, -2), Point(j, 64, -2), Point(-64, j, -2), Point(64, j, -2)]
            )
        self.static.append(grid)
        for model in w.findall("model"):
            base = pose_matrix(saved.get(model.get("name"), model.findtext("pose")))
            for link in model.findall("link"):
                for v in link.findall("visual"):
                    T = base @ pose_matrix(link.findtext("pose")) @ pose_matrix(v.findtext("pose"))
                    g = v.find("geometry/mesh")
                    idx = len(self.static)
                    if g is None:
                        if v.find("geometry/box") is not None:
                            m = marker("scene", idx, Marker.CUBE, (0.5, 0.56, 0.63), alpha=0.32)
                            m.pose.position = Point(*T[:3, 3])
                            m.pose.orientation = Quaternion(*quaternion_from_matrix(T))
                            m.scale = Vector3(*map(float, v.findtext("geometry/box/size").split()))
                            self.static.append(m)
                        continue
                    file = model_path(g.findtext("uri"))
                    scale = tuple(map(float, (g.findtext("scale") or "1 1 1").split()))
                    if textured:
                        # Gazebo splits a tree into two visuals at the same pose.
                        # Its OBJ already contains both bark and branches.
                        if g.findtext("submesh/name") == "Bark":
                            continue
                        obj = mesh("gazebo", idx, self.materials.asset(file), T, (0, 0, 0), scale)
                        obj.mesh_use_embedded_materials = True
                        obj.color = ColorRGBA()
                        self.static.append(obj)
                        if not file.name.startswith("map_"):
                            continue
                    if file.name.startswith("map_"):
                        verts, faces = max(collada_meshes(file), key=lambda pair: len(pair[0]))
                        self.terrain(apply_matrix(verts, T @ np.diag((*scale, 1))), faces)
                        if textured:
                            self.static = [m for m in self.static if m.ns != "terrain"]
                    else:
                        rgb = (0.24, 0.46, 0.34) if "tree" in file.name else (0.71, 0.49, 0.34)
                        for verts, faces in load_mesh(file):
                            v = apply_matrix(verts, T @ np.diag((*scale, 1)))
                            obj = marker("object", len(self.static), Marker.TRIANGLE_LIST, rgb)
                            pts = [Point(*pt) for pt in v]
                            obj.points = [pts[i] for i in faces.ravel()]
                            # Per-face illumination restores relief on untextured walls.
                            tri = v[faces]
                            normals = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
                            normals /= np.maximum(np.linalg.norm(normals, axis=1), 1e-9)[:, None]
                            lights = 0.54 + 0.46 * abs(normals @ np.array([-0.3, -0.55, 0.78]))
                            obj.color = ColorRGBA(1, 1, 1, 1)
                            obj.colors = [
                                c
                                for light in lights
                                for c in [ColorRGBA(*(light * np.array(rgb)), 1.0)] * 3
                            ]
                            self.static.append(obj)
        self.car = ROOT / "scout_simulator/scout_description/meshes"

    def terrain(self, vertices, faces):
        self.interp = LinearNDInterpolator(vertices[:, :2], vertices[:, 2])
        self.nearest = NearestNDInterpolator(vertices[:, :2], vertices[:, 2])
        # Bake relief into vertex colours while retaining the original triangles.
        v = vertices[faces]
        cross = np.cross(v[:, 1] - v[:, 0], v[:, 2] - v[:, 0])
        cross[cross[:, 2] < 0] *= -1
        normal = np.zeros_like(vertices)
        for ids in faces.T:
            np.add.at(normal, ids, cross)
        normal /= np.maximum(1e-8, np.linalg.norm(normal, axis=1))[:, None]
        light = np.clip(normal @ np.array([-0.5, -0.5, 0.707]), 0, 1)
        height = (vertices[:, 2] - vertices[:, 2].min()) / np.ptp(vertices[:, 2])
        rgb = np.array([0.21, 0.355, 0.365]) + height[:, None] * [0.72, 0.48, 0.24]
        rgb *= 0.43 + 0.76 * light[:, None]
        # Subtle half-metre isolines are cut directly from the ground mesh.
        contours = marker("relief", 0, Marker.LINE_LIST, (0.08, 0.19, 0.20), 0.015, 0.34)
        for h in np.arange(-1.0, vertices[:, 2].max(), 0.5):
            crossing = v[(v[:, :, 2].min(1) < h) & (v[:, :, 2].max(1) >= h)]
            for tri in crossing:
                for j in range(3):
                    a, b = tri[j - 1], tri[j]
                    if (a[2] < h) != (b[2] < h):
                        q = a + (b - a) * ((h - a[2]) / (b[2] - a[2]))
                        contours.points.append(Point(q[0], q[1], h + 0.012))
        self.static.append(contours)
        m = marker("terrain", 0, Marker.TRIANGLE_LIST, (1.0, 1.0, 1.0))
        points = [Point(*v) for v in vertices]
        colors = [ColorRGBA(*r, 1.0) for r in np.clip(rgb, 0, 1)]
        m.points = [points[i] for i in faces.ravel()]
        m.colors = [colors[i] for i in faces.ravel()]
        self.static.append(m)

    def surface(self, xy, offset=0.1):
        xy = np.asarray(xy).reshape(-1, 2)
        z = self.interp(xy)
        bad = ~np.isfinite(z)
        if bad.any():
            z[bad] = self.nearest(xy[bad])
        return [Point(x, y, h + offset) for (x, y), h in zip(xy, z)]

    def vehicle(self, pose):
        t = quaternion_matrix(pose[3:])
        t[:3, 3] = pose[:3]
        car = [mesh("scout", 0, self.car / "base_link.dae", t, (0.94, 0.95, 1.0))]
        for k, (x, y) in enumerate(((1, -1), (1, 1), (-1, 1), (-1, -1))):
            loc = rotation_matrix(math.pi if y < 0 else 0, (1, 0, 0))
            loc[:3, 3] = [x * 0.249, y * 0.29153, -0.0702]
            file = "wheel_type%d.dae" % (1 + k % 2)
            car.append(mesh("scout", k + 1, self.car / file, t @ loc, (0.085, 0.105, 0.12)))
        lid = marker("scout", 5, Marker.CYLINDER, (0.16, 0.29, 0.38), 0.135)
        lid.pose.position = Point(*(t @ [0, 0, 0.23, 1])[:3])
        lid.pose.orientation = car[0].pose.orientation
        car.append(lid)
        shadow = marker("scout", 6, Marker.CYLINDER, (0.015, 0.025, 0.03), 1.0, 0.52)
        shadow.pose.orientation = car[0].pose.orientation
        shadow.pose.position = Point(*(t @ [0, 0, -0.213, 1])[:3])
        shadow.scale = Vector3(1.04, 0.74, 0.012)
        car.append(shadow)
        # A heading chevron makes turns legible at wide camera distances.
        direction = marker("scout", 7, Marker.LINE_STRIP, (0.98, 0.99, 1.0), 0.055)
        direction.points = [
            Point(*(t @ v)[:3])
            for v in [[0.55, 0.17, 0.06, 1], [0.77, 0, 0.06, 1], [0.55, -0.17, 0.06, 1]]
        ]
        car.append(direction)
        return car

    def topology(self, graph, matrix, focus=None, dense=False):
        nodes = marker("graph", 0, Marker.SPHERE_LIST, (1, 1, 1), 0.195 if dense else 0.244)
        edges = marker("graph", 1, Marker.LINE_LIST, (1, 1, 1), 0.031 if dense else 0.038, 0.88)
        if not graph.nodes:
            nodes.action = edges.action = Marker.DELETE
            return [nodes, edges], {}
        xy = np.array([[n.position.x, n.position.y, 1] for n in graph.nodes]) @ matrix.T
        points = self.surface(xy, 0.17)
        loc = {n.id: v for n, v in zip(graph.nodes, xy)}
        nodes.points = points
        nodes.colors = [ColorRGBA(*risk_color(n.terrain_risk), 1.0) for n in graph.nodes]
        safe = [e for e in graph.edges if e.execution_safe]
        if safe:
            start = np.array([loc[e.from_id] for e in safe])
            end = np.array([loc[e.to_id] for e in safe])
            # Eight short spans follow the 3-D surface between the nodes.
            spans = np.linspace(start, end, 9, axis=1)
            pts = self.surface(spans.reshape(-1, 2), 0.115)
            for j, e in enumerate(safe):
                distance = (
                    np.linalg.norm((start[j] + end[j]) * 0.5 - focus) if focus is not None else 0.0
                )
                fade = max(0.33, 1.0 - distance / 19)
                alpha = (1.0 if e.distance <= graph.node_resolution * 1.5 else 0.52) * fade
                col = ColorRGBA(*risk_color((2 * e.mean_risk + e.max_risk) / 3), alpha)
                for k in range(8):
                    edges.points.extend(pts[9 * j + k : 9 * j + k + 2])
                    edges.colors.extend((col, col))
        else:
            edges.action = Marker.DELETE
        return [nodes, edges], loc

    def route(self, loc, ids, robot, trace, preview=False):
        path = marker("plan", 0, Marker.LINE_STRIP, (1.0, 0.78, 0.02), 0.165)
        sub = marker("plan", 1, Marker.SPHERE, (1.0, 0.54, 0.015), 0.40)
        sub.action = path.action = Marker.DELETE
        if ids and (not preview or len(ids)>1) and all(i in loc for i in ids):
            line = ([] if preview else [robot[:2]]) + [loc[i] for i in ids]
            sub.action = path.action = Marker.ADD
            path.points = self.surface(
                np.linspace(line[:-1], line[1:], 16, axis=1).reshape(-1, 2), 0.24
            )
            sub.pose.position = path.points[-1]
        track = marker("track", 0, Marker.LINE_STRIP, (0.0, 0.91, 1.0), 0.166)
        track.points = trace
        if len(trace) < 2:
            track.action = Marker.DELETE
        layers = []
        for j, line in enumerate((path, track)):
            casing = marker(
                "casing", j, Marker.LINE_STRIP, (0.016, 0.036, 0.09), line.scale.x + 0.085
            )
            casing.action = line.action
            casing.points = [Point(p.x, p.y, p.z - 0.025) for p in line.points]
            layers.append(casing)
        return layers + [path, sub, track]

    def flag(self, xy, index):
        rgb = (1.0, 0.23, 0.38) if index else (0.1, 0.89, 1.0)
        ring = marker("ring", index, Marker.LINE_STRIP, rgb, 0.105)
        a = np.linspace(0, math.tau, 80)
        ring.points = self.surface(
            xy + (1.5 if index else 0.64) * np.c_[np.sin(a), np.cos(a)], 0.09
        )
        flag = marker("flag", index, Marker.SPHERE, rgb, 0.43)
        flag.pose.position = self.surface([xy], 1.35)[0]
        line = marker("pole", index, Marker.LINE_STRIP, rgb, 0.07)
        line.points = [self.surface([xy], 0.05)[0], flag.pose.position]
        return [ring, line, flag] if index else [ring]
