"""Incremental random-direction roadmap on the observed terrain cost grid."""
from collections import defaultdict, deque
import math
import random

import numpy as np
from scipy.ndimage import maximum_filter
from scipy.spatial import cKDTree

from .core import EdgeData, GraphData, NodeData
from .frontier import is_execution_safe


class SampledGraph:
    """Keep accepted coordinates and IDs, but recheck costs and links each update."""

    def __init__(
        self,
        mode="adaptive",
        seed=7501,
        minimum=0.55,
        maximum=1.25,
        radius=2.4,
        trials=14,
        degree=10,
        step=0.1,
        neighborhood=0.9,
        unknown_limit=0.3,
    ):
        if mode not in ("random", "adaptive"):
            raise ValueError("expected random or adaptive")
        if not (
            0 < minimum <= maximum <= radius
            and step > 0
            and neighborhood > 0
            and trials >= 1
            and degree >= 2
            and 0 <= unknown_limit <= 1
            and all(map(math.isfinite, (minimum, maximum, radius, step, neighborhood)))
        ):
            raise ValueError("invalid sampling parameters")
        self.unknown_limit = unknown_limit
        self.mode, self.seed = mode, seed
        self.minimum, self.maximum = minimum, maximum
        self.spacing = (minimum + maximum) / 2
        self.radius, self.trials, self.degree = radius, trials, degree
        self.step, self.neighborhood = step, neighborhood
        self.reset()

    def reset(self):
        self.random = random.Random(self.seed)
        self.positions = {}
        self.next_id = 1
        self.previous = None

    def build(self, grid):
        # Replaying a map twice must not cause the network to drift.
        key = (
            grid.origin_x,
            grid.origin_y,
            grid.width,
            grid.height,
            grid.resolution,
            grid.data,
        )
        if key == self.previous:
            return self.graph
        costs = np.asarray(grid.data).reshape(grid.height, grid.width)
        free = (costs >= 0) & (costs < 99)
        if self.mode == "adaptive":
            # High observed cost or a nearby obstacle reduces the exclusion radius.
            reach = max(1, round(self.neighborhood / grid.resolution))
            peak = maximum_filter(costs, size=2 * reach + 1, mode="nearest")
            complexity = np.clip((0.6 * costs + 0.4 * peak) / 65.0, 0, 1)
            spacing = self.maximum - (self.maximum - self.minimum) * complexity
        else:
            spacing = np.full(free.shape, self.spacing)
        points = {}
        buckets = defaultdict(list)
        queue = deque()
        size = self.maximum

        def accept(x, y, identity=None):
            col = math.floor((x - grid.origin_x) / grid.resolution)
            row = math.floor((y - grid.origin_y) / grid.resolution)
            if not (
                0 <= col < grid.width and 0 <= row < grid.height and free[row, col]
            ):
                return
            r = float(spacing[row, col])
            bx, by = math.floor(x / size), math.floor(y / size)
            for i in range(bx - 1, bx + 2):
                for j in range(by - 1, by + 2):
                    for u, v, s in buckets.get((i, j), ()):
                        if (x - u) ** 2 + (y - v) ** 2 < ((r + s) * 0.5) ** 2:
                            return
            if identity is None:
                identity = self.next_id
                self.next_id += 1
            points[identity] = (x, y)
            buckets[bx, by].append((x, y, r))
            queue.append((x, y, r))

        # Retain the older node when a terrain change makes two nodes too close.
        for identity, (x, y) in self.positions.items():
            accept(x, y, identity)

        def expand():
            while queue:
                x, y, r = queue.popleft()
                for _ in range(self.trials):
                    angle = self.random.random() * math.tau
                    length = r * self.random.uniform(1.02, 1.55)
                    accept(x + length * math.cos(angle), y + length * math.sin(angle))

        expand()
        # Seed newly observed islands as well. No edge is assumed for a proposal.
        rows, cols = np.where(free)
        order = list(range(len(rows)))
        self.random.shuffle(order)
        for k in order:
            accept(
                grid.origin_x + (int(cols[k]) + self.random.random()) * grid.resolution,
                grid.origin_y + (int(rows[k]) + self.random.random()) * grid.resolution,
            )
            expand()
        self.positions = points
        nodes = tuple(
            NodeData(
                i,
                x,
                y,
                grid.query(x, y).normalized_risk,
                True,
                *grid.neighborhood(x, y, self.neighborhood)
            )
            for i, (x, y) in points.items()
        )
        edges, blocked = self._wire(nodes, grid, costs)
        self.graph = GraphData(nodes, tuple(edges), blocked)
        self.previous = key
        return self.graph

    def _wire(self, nodes, grid, costs):
        if len(nodes) < 2:
            return [], 0
        xy = np.array([(n.x, n.y) for n in nodes])
        pairs = np.asarray(sorted(cKDTree(xy).query_pairs(self.radius)), dtype=int)
        if not pairs.size:
            return [], 0
        a, b = xy[pairs[:, 0]], xy[pairs[:, 1]]
        length = np.linalg.norm(b - a, axis=1)
        segments = np.ceil(length / min(self.step, grid.resolution / 2)).astype(int)
        # Batch uniform risk samples. Separately test *every* crossed cell,
        # including arbitrarily short intersections at an obstacle corner.
        u = (a - [grid.origin_x, grid.origin_y]) / grid.resolution
        v = (b - [grid.origin_x, grid.origin_y]) / grid.resolution
        delta = v - u
        sample = np.arange(segments.max() + 1)
        mask = sample[None, :] <= segments[:, None]
        t = np.minimum(sample[None, :] / segments[:, None], 1)
        ij = np.floor(u[:, None, :] + delta[:, None, :] * t[:, :, None]).astype(int)
        raw = costs[ij[:, :, 1], ij[:, :, 0]]
        blocked = (raw >= 99).any(axis=1)
        for axis in (0, 1):
            lo = np.minimum(u[:, axis], v[:, axis])
            hi = np.maximum(u[:, axis], v[:, axis])
            for k in range(1, int(np.ceil((hi - lo).max())) + 1):
                boundary = np.floor(lo) + k
                ids = np.flatnonzero(boundary <= hi)
                ratio = (boundary[ids] - u[ids, axis]) / delta[ids, axis]
                other = u[ids, 1 - axis] + ratio * delta[ids, 1 - axis]
                for side in (-1, 0):
                    i = boundary[ids].astype(int) + side
                    for sign in (-1, 1):
                        j = np.clip(
                            np.floor(other + sign * 1e-10).astype(int),
                            0,
                            costs.shape[axis] - 1,
                        )
                        blocked[ids] |= (
                            costs[j, i] if axis == 0 else costs[i, j]
                        ) >= 99
        known = mask & (raw >= 0)
        count = known.sum(axis=1)
        mean = np.where(known, raw, 0).sum(axis=1) / (98.0 * count)
        peak = raw.max(axis=1) / 98.0
        unknown = 1 - count / (segments + 1)
        # Short edges first. Reserve a spanning forest of safe connections
        # before adding shortcuts, so degree limiting cannot sever a bridge.
        parent = list(range(len(nodes)))
        degree = [0] * len(nodes)

        def root(i):
            while i != parent[i]:
                parent[i] = parent[parent[i]]
                i = parent[i]
            return i

        links = []
        extra = []
        for k in np.argsort(length, kind="stable"):
            if blocked[k]:
                continue
            i, j = pairs[k]
            x, y = root(i), root(j)
            if x != y and is_execution_safe(False, unknown[k], self.unknown_limit):
                parent[x] = y
                degree[i] += 1
                degree[j] += 1
                links.append(k)
            else:
                extra.append(k)
        for k in extra:
            i, j = pairs[k]
            if max(degree[i], degree[j]) < self.degree:
                links.append(k)
                degree[i] += 1
                degree[j] += 1
        return [
            EdgeData(
                nodes[pairs[k, 0]].node_id,
                nodes[pairs[k, 1]].node_id,
                float(length[k]),
                float(mean[k]),
                float(peak[k]),
                float(unknown[k]),
                False,
            )
            for k in links
        ], int(blocked.sum())


def preview_path(loc, edges, robot, goal):
    """Display-only A* from nearest connected node to the best reachable goal proxy."""
    from .drl_observation import (
        PolicyNode,
        ObservationConfig,
        _safe_adjacency,
        _astar,
        _path_details,
    )

    if robot is None or not loc:
        return ()
    nodes = {i: PolicyNode(i, x, y, 0, 0, False) for i, (x, y) in loc.items()}
    adjacency, _ = _safe_adjacency(nodes, edges)
    source = min(
        (i for i in nodes if adjacency[i]),
        key=lambda i: math.dist(loc[i], robot),
        default=None,
    )
    if source is None or math.dist(loc[source], robot) > 1.5:
        return ()
    seen = {source}
    queue = [source]
    while queue:
        for j, _ in adjacency[queue.pop()]:
            if j not in seen:
                seen.add(j)
                queue.append(j)
    target = min(seen, key=lambda i: (math.dist(loc[i], goal), i))
    _, prev, links = _astar(
        adjacency,
        nodes,
        source,
        target,
        ObservationConfig(path_planner="terrain_astar"),
    )
    return _path_details(target, source, prev, links)[0]
