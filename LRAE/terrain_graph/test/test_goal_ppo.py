"""目标条件特征、合法动作和风险奖励的离线门禁。"""

import unittest

from terrain_graph.drl_observation import PolicyEdge, PolicyNode
from terrain_graph.goal_ppo import goal_observation, goal_step_reward


class GoalPPOTest(unittest.TestCase):
    def setUp(self):
        self.nodes = (
            PolicyNode(0, 0., 0., 0., 0.1, True),
            PolicyNode(1, 2., 0., 0.8, 0.1, False),
            PolicyNode(2, 0., 2., 0.8, 0.2, False),
        )
        self.edges = (
            PolicyEdge(0, 1, 2., 0.1, 0.1, True),
            PolicyEdge(0, 2, 2., 0.2, 0.2, True),
        )

    def test_goal_coordinates_change_features_not_legal_mask(self):
        a = goal_observation(self.nodes, self.edges, (0., 0.), (10., 0.))
        b = goal_observation(self.nodes, self.edges, (0., 0.), (0., 10.))
        self.assertEqual(a.feature_names[-2:],
                         ('relative_goal_x', 'relative_goal_y'))
        self.assertEqual(len(a.node_features[0]), 7)
        self.assertEqual(a.candidate_indices, b.candidate_indices)
        self.assertNotEqual(a.node_features, b.node_features)
        self.assertEqual(set(c.node_id for c in a.candidates), {1, 2})

    def test_risk_cost_reduces_reward_and_arrival_adds_bonus(self):
        low, terms = goal_step_reward(10., 8., 2., 0.2, 0.)
        high, _ = goal_step_reward(10., 8., 2., 1.2, 0.)
        arrived, _ = goal_step_reward(10., 8., 2., 0.2, 0., arrived=True)
        self.assertLess(high, low)
        self.assertGreater(arrived, low)
        self.assertIn('terrain_risk', terms)


if __name__ == '__main__':
    unittest.main()
