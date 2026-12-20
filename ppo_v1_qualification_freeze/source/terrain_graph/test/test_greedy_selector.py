#!/usr/bin/env python3
import unittest

from terrain_graph.greedy_selector import (
    SelectorConfig, SelectorEdge, SelectorNode, select_greedy_target,
)


def node(node_id, x, y, utility=0.5, risk=0.1, visited=False):
    return SelectorNode(node_id, x, y, risk, utility, visited)


def edge(left, right, distance=1.0, mean=0.1, maximum=0.2, safe=True):
    return SelectorEdge(left, right, distance, mean, maximum, safe)


class GreedySelectorTest(unittest.TestCase):
    def setUp(self):
        self.config = SelectorConfig(target_switch_margin=0.1)
        self.current = node(0, 0.0, 0.0, utility=0.0, visited=True)

    def select(self, nodes, edges, previous=None, config=None):
        return select_greedy_target(
            nodes, edges, (0.0, 0.0), config or self.config, previous)

    def test_unreachable_node_is_filtered(self):
        result = self.select(
            [self.current, node(1, 1.0, 0.0), node(2, 5.0, 0.0, utility=1.0)],
            [edge(0, 1), edge(1, 2, safe=False)])
        self.assertTrue(result.valid)
        self.assertEqual(result.selected_target_id, 1)
        self.assertEqual([candidate.node_id for candidate in result.candidates], [1])

    def test_visited_node_is_filtered(self):
        result = self.select(
            [self.current, node(1, 1.0, 0.0, utility=1.0, visited=True),
             node(2, 2.0, 0.0, utility=0.6)],
            [edge(0, 1), edge(0, 2, 2.0)])
        self.assertEqual(result.selected_target_id, 2)

    def test_zero_utility_node_is_filtered(self):
        result = self.select(
            [self.current, node(1, 1.0, 0.0, utility=0.0),
             node(2, 2.0, 0.0, utility=0.7)],
            [edge(0, 1), edge(0, 2, 2.0)])
        self.assertEqual(result.selected_target_id, 2)
        self.assertNotIn(1, [candidate.node_id for candidate in result.candidates])

    def test_dijkstra_shortest_path_is_correct(self):
        result = self.select(
            [self.current, node(1, 1.0, 0.0, utility=0.0),
             node(2, 2.0, 0.0), node(3, 0.0, 2.0, utility=0.0)],
            [edge(0, 1, 1.0), edge(1, 2, 1.0),
             edge(0, 3, 0.5), edge(3, 2, 4.0)])
        selected = result.selected
        self.assertEqual(selected.path_node_ids, (0, 1, 2))
        self.assertAlmostEqual(selected.path_distance, 2.0)

    def test_higher_path_risk_reduces_score(self):
        low = self.select([self.current, node(1, 1.0, 0.0)],
                          [edge(0, 1, mean=0.1)])
        high = self.select([self.current, node(1, 1.0, 0.0)],
                           [edge(0, 1, mean=0.7)])
        self.assertLess(high.selected.score, low.selected.score)

    def test_greater_path_distance_reduces_score(self):
        result = self.select(
            [self.current, node(1, 1.0, 0.0), node(2, 3.0, 0.0)],
            [edge(0, 1, 1.0), edge(0, 2, 3.0)])
        scores = {candidate.node_id: candidate.score for candidate in result.candidates}
        self.assertGreater(scores[1], scores[2])

    def test_higher_utility_increases_score(self):
        result = self.select(
            [self.current, node(1, 1.0, 0.0, utility=0.4),
             node(2, 0.0, 1.0, utility=0.8)],
            [edge(0, 1), edge(0, 2)])
        scores = {candidate.node_id: candidate.score for candidate in result.candidates}
        self.assertGreater(scores[2], scores[1])

    def test_tie_breaking_prefers_utility_distance_then_id(self):
        config = SelectorConfig(w_info=0.0, w_dist=0.0, w_risk=0.0)
        result = self.select(
            [self.current, node(3, 1.0, 0.0, utility=0.7),
             node(2, 2.0, 0.0, utility=0.8),
             node(1, 2.0, 0.0, utility=0.8)],
            [edge(0, 3, 1.0), edge(0, 2, 2.0), edge(0, 1, 2.0)],
            config=config)
        self.assertEqual([candidate.node_id for candidate in result.candidates],
                         [1, 2, 3])

    def test_hysteresis_avoids_small_switch(self):
        result = self.select(
            [self.current, node(1, 1.0, 0.0, utility=0.70),
             node(2, 0.0, 1.0, utility=0.75)],
            [edge(0, 1), edge(0, 2)], previous=1)
        self.assertEqual(result.terrain_aware_best_id, 2)
        self.assertEqual(result.selected_target_id, 1)
        self.assertTrue(result.kept_by_hysteresis)

    def test_no_candidate_returns_invalid(self):
        result = self.select(
            [self.current, node(1, 1.0, 0.0, utility=0.8, visited=True)],
            [edge(0, 1)])
        self.assertFalse(result.valid)
        self.assertEqual(result.reason, 'no candidate')

    def test_all_candidates_unreachable_returns_invalid(self):
        result = self.select(
            [self.current, node(1, 1.0, 0.0)], [edge(0, 1, safe=False)])
        self.assertFalse(result.valid)
        self.assertEqual(result.reason, 'all candidates unreachable')

    def test_no_current_node_returns_invalid(self):
        result = select_greedy_target(
            [node(1, 10.0, 10.0)], [], (0.0, 0.0), self.config)
        self.assertFalse(result.valid)
        self.assertEqual(result.reason, 'no current graph node')

    def test_path_risk_is_distance_weighted_and_integrated(self):
        result = self.select(
            [self.current, node(1, 1.0, 0.0, utility=0.0),
             node(2, 3.0, 0.0)],
            [edge(0, 1, 1.0, mean=0.2, maximum=0.4),
             edge(1, 2, 2.0, mean=0.8, maximum=0.9)])
        self.assertAlmostEqual(result.selected.path_integrated_risk, 1.8)
        self.assertAlmostEqual(result.selected.path_mean_risk, 0.6)
        self.assertAlmostEqual(result.selected.path_max_risk, 0.9)

    def test_previous_target_disappearance_reselects_safely(self):
        result = self.select(
            [self.current, node(2, 1.0, 0.0)], [edge(0, 2)], previous=9)
        self.assertTrue(result.valid)
        self.assertEqual(result.selected_target_id, 2)
        self.assertIn('disappeared', result.reason)

    def test_all_zero_utility_has_explicit_reason(self):
        result = self.select(
            [self.current, node(1, 1.0, 0.0, utility=0.0)], [edge(0, 1)])
        self.assertFalse(result.valid)
        self.assertEqual(result.reason, 'frontier utility all zero')

    def test_no_graph_and_no_pose_are_safe(self):
        no_graph = select_greedy_target([], [], (0.0, 0.0), self.config)
        no_pose = select_greedy_target([self.current], [], None, self.config)
        self.assertFalse(no_graph.valid)
        self.assertEqual(no_graph.reason, 'no graph')
        self.assertFalse(no_pose.valid)
        self.assertEqual(no_pose.reason, 'no robot pose')

    def test_previous_target_becoming_visited_forces_reselection(self):
        result = self.select(
            [self.current, node(1, 1.0, 0.0, utility=1.0, visited=True),
             node(2, 0.0, 1.0, utility=0.6)],
            [edge(0, 1), edge(0, 2)], previous=1)
        self.assertEqual(result.selected_target_id, 2)
        self.assertIn('became visited', result.reason)

    def test_previous_target_becoming_unsafe_forces_reselection(self):
        result = self.select(
            [self.current, node(1, 1.0, 0.0, utility=1.0),
             node(2, 0.0, 1.0, utility=0.6)],
            [edge(0, 1, safe=False), edge(0, 2)], previous=1)
        self.assertEqual(result.selected_target_id, 2)
        self.assertIn('unsafe or unreachable', result.reason)

    def test_static_cases_a_to_f(self):
        nodes = [
            self.current,
            node(1, 1.0, 0.0, utility=0.9, risk=0.1),       # A：近、低风险
            node(2, 0.0, 1.0, utility=0.9, risk=0.7),       # B：路径高风险
            node(3, 4.0, 0.0, utility=0.9, risk=0.1),       # C：远距离
            node(4, 0.0, 2.0, utility=1.0, risk=0.1),       # D：不可达
            node(5, 1.0, 1.0, utility=1.0, risk=0.1, visited=True),  # E
            node(6, 2.0, 2.0, utility=0.0, risk=0.1),       # F
        ]
        edges = [
            edge(0, 1, 1.0, mean=0.1),
            edge(0, 2, 1.0, mean=0.8),
            edge(0, 3, 4.0, mean=0.1),
            edge(0, 4, 2.0, mean=0.1, safe=False),
            edge(0, 5, 1.4, mean=0.1),
            edge(0, 6, 2.8, mean=0.1),
        ]
        result = self.select(nodes, edges)
        scores = {candidate.node_id: candidate.score for candidate in result.candidates}
        self.assertEqual(result.selected_target_id, 1)
        self.assertGreater(scores[1], scores[2])
        self.assertGreater(scores[1], scores[3])
        self.assertNotIn(4, scores)
        self.assertNotIn(5, scores)
        self.assertNotIn(6, scores)


if __name__ == '__main__':
    unittest.main()
