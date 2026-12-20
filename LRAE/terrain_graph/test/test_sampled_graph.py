import math
from types import SimpleNamespace
import unittest

import numpy as np
from scipy.spatial.distance import pdist

from terrain_graph.core import TerrainGrid
from terrain_graph.sampled_graph import SampledGraph, preview_path


def grid(a):
    return TerrainGrid(0, 0, 0.3, a.shape[1], a.shape[0], a.ravel())


class SamplingTest(unittest.TestCase):
    def test_reproducible_and_spaced(self):
        m = grid(np.zeros((24, 24)))
        for mode in ("adaptive", "random"):
            model = SampledGraph(mode)
            g = model.build(m)
            self.assertIs(g, model.build(m))
            model.reset()
            self.assertEqual(g, model.build(m))
            self.assertNotEqual(g, SampledGraph(mode, seed=18).build(m))
            self.assertGreaterEqual(
                min(pdist([(n.x, n.y) for n in g.nodes])), model.minimum
            )
            self.assertEqual(
                len(g.edges),
                len({tuple(sorted((e.from_id, e.to_id))) for e in g.edges}),
            )
            self.assertTrue(all(0 < e.distance <= model.radius for e in g.edges))

    def test_density(self):
        a = np.zeros((35, 70))
        a[:, 35:] = 65
        g = SampledGraph().build(grid(a))
        left = sum(n.x < 10.5 for n in g.nodes)
        self.assertGreater(len(g.nodes) - left, 2 * left)

    def test_incremental_no_cross_wall(self):
        model = SampledGraph()
        a = np.zeros((30, 40))
        before = model.build(grid(a))
        xy = {n.node_id: (n.x, n.y) for n in before.nodes}
        a[:, 19] = 100
        a[:3, :] = -1
        m = grid(a)
        after = model.build(m)
        self.assertGreater(after.blocked_edge_count, 0)
        now = {n.node_id: (n.x, n.y) for n in after.nodes}
        shared = set(xy) & set(now)
        self.assertGreater(len(shared), len(xy) * 0.65)
        for i in shared:
            self.assertEqual(xy[i], now[i])
        for x, y in now.values():
            self.assertEqual(m.query(x, y).raw_cost, 0)
        for e in after.edges:
            self.assertEqual(now[e.from_id][0] < 5.7, now[e.to_id][0] < 5.7)
            mean, peak, unknown, blocked = m.line_statistics(
                *now[e.from_id], *now[e.to_id], 0.1
            )
            self.assertFalse(blocked)
            self.assertAlmostEqual(mean, e.mean_risk)
            self.assertAlmostEqual(peak, e.max_risk)
            self.assertAlmostEqual(unknown, e.unknown_ratio)
        self.assertFalse(model.build(grid(np.full(a.shape, -1))).nodes)

    def test_corner_intersection(self):
        a = np.zeros((5, 5))
        a[1, 2] = 100
        nodes = [
            SimpleNamespace(x=x, y=y, node_id=i)
            for i, (x, y) in enumerate(((0.11, 0.10), (1.1, 1.09)))
        ]
        self.assertEqual(SampledGraph()._wire(nodes, grid(a), a), ([], 1))

    def test_astar_reachable_proxy(self):
        loc = {1: (0, 0), 2: (1, 0), 3: (2, 0), 4: (3, 0)}
        edges = [
            SimpleNamespace(
                from_id=i,
                to_id=i + 1,
                distance=1,
                execution_safe=i != 3,
                mean_risk=0,
                max_risk=0,
                unknown_ratio=0,
            )
            for i in range(1, 4)
        ]
        self.assertEqual(preview_path(loc, edges, (0, 0), (3, 0)), (1, 2, 3))
        self.assertFalse(preview_path(loc, edges, (10, 10), (3, 0)))

    def test_invalid_config(self):
        for kwargs in (
            dict(mode="other"),
            dict(minimum=-1),
            dict(maximum=3),
            dict(step=0),
            dict(radius=math.inf),
            dict(unknown_limit=-0.1),
        ):
            with self.assertRaises(ValueError):
                SampledGraph(**kwargs)
