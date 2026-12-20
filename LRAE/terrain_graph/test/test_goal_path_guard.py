"""冻结 PPO 近目标路径约束的离线门禁。"""

from dataclasses import replace
import math
import unittest

from terrain_graph.drl_observation import (
    ActionCandidate, GraphObservation, PolicyNode)
from terrain_graph.goal_path_guard import (
    choose_guarded_candidate, path_goal_distance)


def candidate(node_id, path, mean=0.1, maximum=0.2, distance=8.0):
    return ActionCandidate(
        node_id=node_id, node_index=node_id, x=float(node_id), y=0.0,
        frontier_utility=0.5, terrain_risk=mean,
        path_distance=distance, path_mean_risk=mean,
        path_max_risk=maximum,
        path_integrated_risk=mean * distance,
        path_node_ids=path)


class GoalPathGuardTest(unittest.TestCase):
    def setUp(self):
        self.nodes = (
            PolicyNode(0, 0.0, 0.0, 0.5, 0.1, False),
            PolicyNode(1, 8.0, 0.0, 0.5, 0.1, False),
            PolicyNode(2, 8.0, 8.0, 0.5, 0.1, False),
            PolicyNode(3, 2.0, 0.0, 0.5, 0.1, False))
        self.proposed = candidate(2, (1, 2), distance=9.0)
        # 目标节点可远离目标，只要已知路径经过目标邻域。
        self.near = candidate(1, (1, 3, 0, 1), distance=12.0)

    def observation(self, *candidates):
        return GraphObservation(
            node_ids=(0, 1, 2, 3), node_features=(), adjacency=(),
            current_index=1, candidate_indices=tuple(
                item.node_index for item in candidates),
            candidates=candidates, feature_names=())

    def test_path_not_endpoint_and_legal_override(self):
        observation = self.observation(self.near, self.proposed)
        selected, details = choose_guarded_candidate(
            observation, 2, self.nodes, (6.0, 0.0), (0.0, 0.0))
        self.assertEqual(selected.node_id, 1)
        self.assertEqual(details['reason'], 'GUARD_OVERRIDE')
        self.assertEqual(details['eligible_count'], 1)

    def test_no_override_when_far_or_proposed_already_near(self):
        observation = self.observation(self.near, self.proposed)
        selected, details = choose_guarded_candidate(
            observation, 2, self.nodes, (9.0, 0.0), (0.0, 0.0))
        self.assertEqual((selected.node_id, details['reason']),
                         (2, 'OUTSIDE_TRIGGER'))
        selected, details = choose_guarded_candidate(
            observation, 1, self.nodes, (6.0, 0.0), (0.0, 0.0))
        self.assertEqual((selected.node_id, details['reason']),
                         (1, 'PPO_PATH_REACHES_ARRIVAL_NEIGHBORHOOD'))

    def test_prefer_actual_arrival_path_over_three_meter_pass(self):
        near_only = replace(self.proposed, path_node_ids=(1, 3),
                            node_id=2)
        arrival = replace(self.near, path_distance=12.0)
        selected, details = choose_guarded_candidate(
            self.observation(arrival, near_only), 2, self.nodes,
            (3.0, 0.0), (0.0, 0.0))
        self.assertEqual(selected.node_id, 1)
        self.assertEqual(details['reason'], 'GUARD_OVERRIDE')
        self.assertEqual(details['selected_path_goal_distance_m'], 0.0)

    def test_risk_veto_and_single_candidate(self):
        risky = replace(self.near, path_max_risk=0.8)
        selected, details = choose_guarded_candidate(
            self.observation(risky, self.proposed), 2, self.nodes,
            (6.0, 0.0), (0.0, 0.0))
        self.assertEqual((selected.node_id, details['reason']),
                         (2, 'NO_ACCEPTABLE_NEAR_GOAL_PATH'))
        selected, _ = choose_guarded_candidate(
            self.observation(self.proposed), 2, self.nodes,
            (6.0, 0.0), (0.0, 0.0))
        self.assertEqual(selected.node_id, 2)

    def test_missing_path_node_does_not_serialize_infinity(self):
        bad = replace(self.proposed, path_node_ids=(999,))
        selected, details = choose_guarded_candidate(
            self.observation(bad), 2, self.nodes,
            (6.0, 0.0), (0.0, 0.0))
        self.assertEqual(selected.node_id, 2)
        self.assertIsNone(details['proposed_path_goal_distance_m'])
        self.assertTrue(math.isinf(path_goal_distance(
            bad, {node.node_id: node for node in self.nodes}, (0.0, 0.0))))


if __name__ == '__main__':
    unittest.main()
