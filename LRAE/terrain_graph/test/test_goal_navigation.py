"""已知目标 Frontier 选择器的离线门禁。"""

import unittest

from terrain_graph.drl_observation import (
    ActionCandidate, GraphObservation,
)
from terrain_graph.goal_navigation import (
    GoalFrontierConfig, choose_goal_frontier,
)


def candidate(node_id, x, y, distance=2.0, integrated_risk=0.2):
    return ActionCandidate(
        node_id=node_id, node_index=node_id, x=x, y=y,
        frontier_utility=0.5, terrain_risk=0.1,
        path_distance=distance, path_mean_risk=0.1,
        path_max_risk=0.1, path_integrated_risk=integrated_risk,
        path_node_ids=(0, node_id))


def observation(*items):
    size = max((item.node_index for item in items), default=0) + 1
    return GraphObservation(
        node_ids=tuple(range(size)), node_features=tuple(() for _ in range(size)),
        adjacency=tuple(tuple(i == j for j in range(size)) for i in range(size)),
        current_index=0, candidate_indices=tuple(item.node_index for item in items),
        candidates=items, feature_names=())


class GoalNavigationTest(unittest.TestCase):
    def test_empty_and_single_candidate(self):
        self.assertIsNone(choose_goal_frontier(observation(), 10, 0))
        self.assertEqual(choose_goal_frontier(
            observation(candidate(1, 2, 0)), 10, 0).candidate.node_id, 1)

    def test_goal_direction_and_risk_change_ranking(self):
        near = candidate(1, 8, 0, integrated_risk=0.2)
        far = candidate(2, 4, 0, integrated_risk=0.2)
        self.assertEqual(choose_goal_frontier(
            observation(near, far), 10, 0).candidate.node_id, 1)
        risky_near = candidate(1, 8, 0, integrated_risk=10.0)
        self.assertEqual(choose_goal_frontier(
            observation(risky_near, far), 10, 0).candidate.node_id, 2)

    def test_illegal_candidate_and_bad_goal_rejected(self):
        item = candidate(1, 2, 0)
        obs = observation(item)
        self.assertRaises(ValueError, choose_goal_frontier, obs, float('nan'), 0)
        illegal = GraphObservation(
            obs.node_ids, obs.node_features, obs.adjacency, obs.current_index,
            (), obs.candidates, obs.feature_names)
        self.assertRaises(ValueError, choose_goal_frontier, illegal, 10, 0)
        self.assertRaises(ValueError, GoalFrontierConfig(-1).validate)


if __name__ == '__main__':
    unittest.main()
