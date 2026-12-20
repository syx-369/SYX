"""Gravity-aligned edge geometry. Pure NumPy/SciPy, no world model inputs."""
import math
from dataclasses import replace
import numpy as np
from scipy.spatial import cKDTree


def ellipse_fit(points, left, right, width=0.66, margin=0.16):
    """Return signed pitch, cross-slope (radians), center height or None."""
    vec = np.subtract(right, left)
    length = np.linalg.norm(vec)
    if length < 1e-6 or len(points) < 10:
        return None
    x, y = vec / length
    mid = np.add(left, right) * 0.5
    uv = (points[:, :2] - mid) @ np.array([[x, -y], [y, x]])
    b = width / 2 + margin
    a = math.hypot(length / 2, b)
    keep = np.sum((uv / [a, b]) ** 2, axis=1) <= 1
    p = np.column_stack((uv[keep], points[keep, 2]))
    for iteration in range(2):
        if len(p) < 10 or not (
            p[:, 0].min() < -0.2 * length
            and p[:, 0].max() > 0.2 * length
            and p[:, 1].min() < -0.08
            and p[:, 1].max() > 0.08
        ):
            return None
        center = p.mean(axis=0)
        q = p - center
        values, axes = np.linalg.eigh(q.T @ q / (len(p) - 1))
        n = axes[:, 0]
        if n[2] < 0:
            n = -n
        if iteration == 0:
            residual = abs(q @ n)
            p = p[residual <= max(0.045, 2.5 * np.median(residual))]
    if n[2] < 0.35 or values[1] < 0.002 or values[0] > 0.24 * values[1]:
        return None
    return (math.atan2(-n[0], n[2]), math.atan2(-n[1], n[2]), float(n @ center / n[2]))


def increment(pitch, cross, kappa):
    if not math.isfinite(kappa) or kappa < 0:
        raise ValueError("invalid kappa")
    u, v = math.tan(pitch), math.tan(cross)
    slope = math.hypot(u, v)
    if slope <= 0.02:
        return 0.0
    strength = min(1.0, math.atan(slope) / math.radians(40))
    return -math.expm1(-kappa * strength * (v / slope) ** 2)


class GroundSamples:
    """One low return per XY voxel in a static map, excluding invalid cells."""

    def __init__(self, resolution=0.16):
        self.resolution = resolution
        self.cells = {}

    def add(self, xyz):
        p = xyz[np.isfinite(xyz).all(axis=1)]
        keys = np.floor(p[:, :2] / self.resolution).astype(np.int32)
        for i in np.argsort(p[:, 2])[::-1]:
            key = tuple(keys[i])
            if key not in self.cells or self.cells[key][2] > p[i, 2]:
                self.cells[key] = p[i].copy()

    def apply(self, graph, grid, kappa, stamp, writer):
        centers = {n.node_id: (n.x, n.y) for n in graph.nodes}
        p = np.asarray(list(self.cells.values()), dtype=float).reshape(-1, 3)
        # Suppress walls and canopy returns outside observed traversable cells.
        col = np.floor((p[:, 0] - grid.origin_x) / grid.resolution).astype(int)
        row = np.floor((p[:, 1] - grid.origin_y) / grid.resolution).astype(int)
        valid = (col >= 0) & (row >= 0) & (col < grid.width) & (row < grid.height)
        cost = np.asarray(grid.data)[(row * grid.width + col)[valid]]
        p = p[valid][(cost >= 0) & (cost < 99)]
        tree = cKDTree(p[:, :2])
        edges = []
        for e in graph.edges:
            left, right = centers[e.from_id], centers[e.to_id]
            ids = tree.query_ball_point(np.add(left, right) * 0.5, math.hypot(e.distance / 2, 0.49))
            fit = ellipse_fit(p[ids], left, right)
            delta = increment(*fit[:2], kappa) if fit else 0.0
            new = replace(
                e,
                mean_risk=e.mean_risk + (1 - e.mean_risk) * delta,
                max_risk=e.max_risk + (1 - e.max_risk) * delta,
            )
            edges.append(new)
            writer.writerow(
                (
                    stamp,
                    e.from_id,
                    e.to_id,
                    *(fit or ("", "", "")),
                    e.mean_risk,
                    new.mean_risk,
                    e.max_risk,
                    new.max_risk,
                )
            )
        return replace(graph, edges=tuple(edges))
