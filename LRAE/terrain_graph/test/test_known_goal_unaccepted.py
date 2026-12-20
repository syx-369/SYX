"""执行器拒收目标时 PPO hook 必须在清理 pending 之前收到事件。"""

import unittest

from known_goal_policy_node import KnownGoalPolicyNode


class UnacceptedSubgoalTest(unittest.TestCase):
    def test_transition_hook_and_counts(self):
        node = object.__new__(KnownGoalPolicyNode)
        node.pending = (42, 'goal_conditioned_ppo')
        node.steps = 3
        node.failure_count = 1
        node.excluded_ids = set()
        node.last_published = object()
        seen = []
        node.on_subgoal_finished = lambda outcome: seen.append(
            (outcome, node.pending[0]))
        node.publish_invalid = lambda reason: seen.append(reason)
        node.resolve_unaccepted_subgoal()
        self.assertEqual(seen[0], ('NOT_ACCEPTED', 42))
        self.assertEqual((node.steps, node.failure_count), (4, 2))
        self.assertEqual(node.excluded_ids, {42})
        self.assertIsNone(node.pending)
        self.assertIsNone(node.last_published)
        node.resolve_unaccepted_subgoal()
        self.assertEqual((node.steps, node.failure_count), (4, 2))


if __name__ == '__main__':
    unittest.main()
