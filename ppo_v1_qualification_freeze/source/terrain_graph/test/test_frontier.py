#!/usr/bin/env python3
import unittest

from terrain_graph.core import NodeData, TerrainGrid
from terrain_graph.frontier import (
    VisitedTracker, associate_frontier_utilities, cluster_frontiers,
    detect_frontiers, is_execution_safe,
)


class Position:
    def __init__(self, x, y):
        self.x = x
        self.y = y


class MessageNode:
    def __init__(self, node_id, x, y):
        self.id = node_id
        self.position = Position(x, y)


def node(node_id, x, y):
    return NodeData(node_id, x, y, 0.0, True, 0.0, 0.0, 0.0)


class FrontierTest(unittest.TestCase):
    def test_known_traversable_next_to_unknown_is_frontier(self):
        grid = TerrainGrid(0.0, 0.0, 1.0, 3, 3, [
            -1, -1, -1,
            -1, 10, -1,
            -1, -1, -1,
        ])
        frontiers = detect_frontiers(grid)
        self.assertEqual(len(frontiers), 1)
        self.assertEqual((frontiers[0].col, frontiers[0].row), (1, 1))

    def test_obstacle_next_to_unknown_is_not_frontier(self):
        grid = TerrainGrid(0.0, 0.0, 1.0, 3, 3, [
            -1, -1, -1,
            -1, 100, -1,
            -1, -1, -1,
        ])
        self.assertEqual(detect_frontiers(grid), ())

    def test_known_cell_surrounded_by_known_is_not_frontier(self):
        grid = TerrainGrid(0.0, 0.0, 1.0, 3, 3, [0] * 9)
        self.assertEqual(detect_frontiers(grid), ())
        # 地图外不被擅自视为 unknown。
        edge_grid = TerrainGrid(0.0, 0.0, 1.0, 1, 1, [0])
        self.assertEqual(detect_frontiers(edge_grid), ())

    def test_visited_id_survives_graph_rebuild(self):
        tracker = VisitedTracker()
        first_graph = [MessageNode(7, 0.0, 0.0), MessageNode(8, 2.0, 0.0)]
        tracker.update(first_graph, 0.1, 0.0, 0.5)
        rebuilt_graph = [MessageNode(7, 0.0, 0.0), MessageNode(9, 0.0, 2.0)]
        self.assertTrue(tracker.contains(rebuilt_graph[0].id))
        self.assertEqual(tracker.visited_ids, frozenset({7}))

    def test_utility_normalization_handles_all_zero(self):
        utilities = associate_frontier_utilities(
            [node(1, 0.0, 0.0), node(2, 2.0, 0.0)], (), 4.0)
        self.assertEqual(utilities[1].raw_count, 0)
        self.assertEqual(utilities[1].normalized, 0.0)
        self.assertEqual(utilities[2].normalized, 0.0)

    def test_clustering_and_normalized_utility(self):
        grid = TerrainGrid(0.0, 0.0, 1.0, 5, 3, [
            -1, -1, 100, -1, -1,
            0, 0, 100, 20, 20,
            0, 0, 100, 20, 20,
        ])
        frontiers = detect_frontiers(grid)
        clusters = cluster_frontiers(frontiers, grid.resolution)
        self.assertEqual(len(clusters), 2)
        self.assertEqual(sum(cluster.number_of_cells for cluster in clusters), len(frontiers))
        utilities = associate_frontier_utilities(
            [node(1, 0.5, 1.5), node(2, 4.5, 1.5)], frontiers, 2.0)
        self.assertEqual(max(value.normalized for value in utilities.values()), 1.0)
        self.assertTrue(all(0.0 <= value.normalized <= 1.0 for value in utilities.values()))

    def test_execution_safety_keeps_exploration_edge_but_marks_it(self):
        self.assertTrue(is_execution_safe(False, 0.3, 0.3))
        self.assertFalse(is_execution_safe(False, 0.31, 0.3))
        self.assertFalse(is_execution_safe(True, 0.0, 0.3))


if __name__ == '__main__':
    unittest.main()
