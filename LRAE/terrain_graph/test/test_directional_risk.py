import csv
import io
import math
import unittest

import numpy as np

from terrain_graph.core import EdgeData, GraphData, TerrainGrid
from terrain_graph.directional_risk import GroundSamples, ellipse_fit, increment
from terrain_graph.execution_manager import ExecutionNode, ExecutionEdge, safe_shortest_path
from terrain_graph.drl_observation import _astar, _safe_adjacency, ObservationConfig


class DirectionalRiskTest(unittest.TestCase):
    def setUp(self):
        x, y = np.mgrid[-1.5:1.51:0.08, -1.5:1.51:0.08]
        self.points = np.column_stack(
            (x.ravel(), y.ravel(), y.ravel() * math.tan(math.radians(20)))
        )

    def test_heading_reverse_rotation_and_noise_floor(self):
        for theta in [0, 0.45, math.pi / 2, math.pi, math.pi * 1.5]:
            v = np.array([math.cos(theta), math.sin(theta)])
            a, b, z = ellipse_fit(self.points, -v, v)
            self.assertAlmostEqual(z, 0.0)
            self.assertAlmostEqual(math.tan(a), v[1] * math.tan(math.radians(20)))
            self.assertAlmostEqual(math.tan(b), v[0] * math.tan(math.radians(20)))
            self.assertAlmostEqual(increment(a, b, 0.5), 1 - math.exp(-0.25 * v[0] ** 2))
            self.assertEqual(increment(a, b, 0), 0.0)
        self.assertEqual(increment(0.001, 0.001, 0.5), 0.0)
        with self.assertRaises(ValueError):
            increment(0, 0, -1)

    def test_sparse_and_collinear(self):
        for p in [self.points[:3], self.points[self.points[:, 1] > 0.1], self.points * [1, 0, 0]]:
            self.assertIsNone(ellipse_fit(p, (-1, 0), (1, 0)))

    def test_observed_voxels_and_empty_fallback(self):
        nodes = tuple(ExecutionNode(i, x, 0, 0, False) for i, x in enumerate([-1, 1]))
        graph = GraphData(nodes, (EdgeData(0, 1, 2, 0.4, 0.4, 0, False),), 0)
        ground = GroundSamples()
        grid = TerrainGrid(-2, -2, 0.1, 40, 40, [0] * 1600)
        writer = csv.writer(io.StringIO())
        self.assertEqual(ground.apply(graph, grid, 0.5, 0, writer), graph)
        ground.add(self.points)
        self.assertEqual(ground.apply(graph, grid, 0, 0, writer), graph)
        e = ground.apply(graph, grid, 0.5, 0, writer).edges[0]
        self.assertAlmostEqual(e.mean_risk, 1 - 0.6 * math.exp(-0.25))
        self.assertTrue(0.4 < e.max_risk <= 1.0)

    def test_both_searches_change_route(self):
        nodes = {
            i: ExecutionNode(i, x, y, 0, False)
            for i, (x, y) in enumerate([(-1, 0), (0, 0.5), (1, 0)])
        }
        for kappa, expected in [(0, (0, 2)), (0.5, (0, 1, 2))]:
            r = 0.4 + 0.6 * increment(0, math.radians(20), kappa)
            edges = [
                ExecutionEdge(0, 2, 2, r, r, True),
                ExecutionEdge(0, 1, math.sqrt(1.25), 0.4, 0.4, True),
                ExecutionEdge(1, 2, math.sqrt(1.25), 0.4, 0.4, True),
            ]
            route = safe_shortest_path(
                list(nodes.values()), edges, (-1, 0), 2, 1, 1, "terrain_astar"
            )
            self.assertEqual(route.node_ids, expected)
            adj, _ = _safe_adjacency(nodes, edges)
            _, prev, _ = _astar(adj, nodes, 0, 2, ObservationConfig(path_planner="terrain_astar"))
            self.assertEqual(prev[2], expected[-2])
