"""终点稳定到达与已知图邻域选择的离线测试。"""

import unittest

from terrain_graph.drl_observation import PolicyEdge, PolicyNode
from terrain_graph.known_goal_core import (
    GoalArrivalTracker, choose_near_goal_node,
)


class KnownGoalCoreTest(unittest.TestCase):
    def test_arrival_requires_continuous_dwell(self):
        tracker = GoalArrivalTracker(10., 10., 1.5, 2.)
        self.assertFalse(tracker.update(11., 10., 0.))
        self.assertFalse(tracker.update(12., 10., 1.))
        self.assertFalse(tracker.update(10.5, 10., 2.))
        self.assertFalse(tracker.update(10.5, 10., 3.))
        self.assertTrue(tracker.update(10.5, 10., 4.))
        self.assertEqual(tracker.first_arrival_time_s, 2.)

    def test_near_goal_needs_safe_reachable_unvisited_node(self):
        nodes = (
            PolicyNode(0, 0., 0., 0., 0., True),
            PolicyNode(1, 2., 0., 0., 0.1, False),
            PolicyNode(2, 4., 0., 0., 0.1, False),
        )
        safe = (PolicyEdge(0, 1, 2., 0.1, 0.1, True),
                PolicyEdge(1, 2, 2., 0.1, 0.1, True))
        choice = choose_near_goal_node(nodes, safe, (0., 0.), (4., 0.))
        self.assertEqual(choice.node.node_id, 2)
        self.assertEqual(choice.path.node_ids, (0, 1, 2))
        blocked = (safe[0], PolicyEdge(1, 2, 2., 0.1, 0.1, False))
        self.assertIsNone(choose_near_goal_node(
            nodes, blocked, (0., 0.), (4., 0.), search_radius_m=1.5))


if __name__ == '__main__':
    unittest.main()
