#!/usr/bin/env python3
import unittest

from terrain_graph.core import TerrainGrid, build_graph


class TerrainGridTest(unittest.TestCase):
    def test_query_semantics_and_floor_at_negative_boundary(self):
        grid = TerrainGrid(-1.0, -1.0, 1.0, 3, 2, [0, 49, 99, -1, 98, 100])
        self.assertEqual(grid.query(-0.5, -0.5).raw_cost, 0)
        self.assertAlmostEqual(grid.query(0.5, -0.5).normalized_risk, 0.5)
        self.assertTrue(grid.query(1.5, -0.5).blocked)
        self.assertFalse(grid.query(-0.5, 0.5).known)
        self.assertTrue(grid.query(1.5, 0.5).blocked)
        self.assertFalse(grid.query(-1.00001, -0.5).known)

    def test_line_distinguishes_unknown_and_obstacle(self):
        grid = TerrainGrid(0.0, 0.0, 1.0, 5, 1, [0, -1, 20, 100, 0])
        mean_risk, max_risk, unknown_ratio, blocked = grid.line_statistics(0.5, 0.5, 2.5, 0.5, 0.5)
        self.assertFalse(blocked)
        self.assertGreater(unknown_ratio, 0.0)
        self.assertLess(max_risk, 1.0)
        _, _, _, blocked = grid.line_statistics(2.5, 0.5, 4.5, 0.5, 0.25)
        self.assertTrue(blocked)

    def test_graph_uses_map_anchored_lattice_and_drops_blocked_edges(self):
        data = [0] * 25
        data[2 + 5 * 2] = 100
        grid = TerrainGrid(-0.2, -0.2, 1.0, 5, 5, data)
        graph = build_graph(grid, node_resolution=2.0, edge_radius=4.5,
                            neighborhood_radius=0.9, sample_step=0.25)
        self.assertTrue(all(node.x % 2.0 == 0.0 and node.y % 2.0 == 0.0 for node in graph.nodes))
        self.assertEqual(len({node.node_id for node in graph.nodes}), len(graph.nodes))
        self.assertTrue(all(not edge.blocked for edge in graph.edges))
        self.assertGreater(graph.blocked_edge_count, 0)


if __name__ == '__main__':
    unittest.main()
