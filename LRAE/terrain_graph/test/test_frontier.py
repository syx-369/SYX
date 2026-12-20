#!/usr/bin/env python3
import unittest

from terrain_graph.core import NodeData, TerrainGrid
from terrain_graph.frontier import (
    SparseTerrainMemory, VisitedTracker, associate_frontier_utilities,
    cluster_frontiers, detect_frontiers, is_execution_safe,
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

    def test_trajectory_memory_marks_reappearing_nearby_nodes(self):
        tracker = VisitedTracker()
        tracker.record_position(0.0, 0.0, minimum_spacing=0.5)
        self.assertFalse(tracker.record_position(0.2, 0.0, minimum_spacing=0.5))
        tracker.record_position(1.0, 0.0, minimum_spacing=0.5)
        rebuilt = [MessageNode(20, 1.2, 0.0), MessageNode(21, 3.0, 0.0)]
        tracker.mark_trajectory_neighborhood(rebuilt, radius=0.5)
        self.assertTrue(tracker.contains(20))
        self.assertFalse(tracker.contains(21))
        self.assertEqual(tracker.position_count, 2)

    def test_sparse_terrain_memory_unions_rolling_maps_without_double_count(self):
        memory = SparseTerrainMemory()
        first = TerrainGrid(0.0, 0.0, 1.0, 2, 1, [10, 20])
        second = TerrainGrid(1.0, 0.0, 1.0, 2, 1, [30, 40])
        memory.update(first)
        memory.update(second)
        self.assertEqual(memory.known_cell_count, 3)
        self.assertAlmostEqual(memory.known_area_m2, 3.0)
        merged = memory.to_grid(padding_cells=1)
        self.assertEqual((merged.width, merged.height), (5, 3))
        self.assertEqual(merged.query(0.5, 0.5).raw_cost, 10)
        self.assertEqual(merged.query(1.5, 0.5).raw_cost, 30)
        self.assertEqual(merged.query(2.5, 0.5).raw_cost, 40)
        self.assertFalse(merged.query(-0.5, 0.5).known)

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
        self.assertTrue(is_execution_safe(False, 0.40000000596, 0.4))
        self.assertFalse(is_execution_safe(False, 0.31, 0.3))
        self.assertFalse(is_execution_safe(False, 0.40001, 0.4))
        self.assertFalse(is_execution_safe(True, 0.0, 0.3))


if __name__ == '__main__':
    unittest.main()
