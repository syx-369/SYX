import unittest

from terrain_graph.goal_rollout_finalizer import finalize_goal_rollout


class GoalRolloutFinalizerTest(unittest.TestCase):
    def setUp(self):
        self.row = {'done': False, 'terminated': False, 'next_value': -3.0,
                    'next_observation': {'foo': 1}, 'reward': 2.0}
        self.terms = [{'progress': 2.0, 'arrival': 0.0}]

    def test_confirmed_arrival_adds_bonus_and_stops_bootstrap(self):
        rows, terms, delta, changed = finalize_goal_rollout(
            [self.row], self.terms, 'GOAL_REACHED', 15.0)
        self.assertTrue(changed)
        self.assertEqual(delta, 15.0)
        self.assertEqual(rows[-1]['reward'], 17.0)
        self.assertTrue(rows[-1]['done'])
        self.assertTrue(rows[-1]['terminated'])
        self.assertEqual(rows[-1]['next_value'], 0.0)
        self.assertIsNone(rows[-1]['next_observation'])
        self.assertEqual(terms[-1]['arrival'], 15.0)
        self.assertFalse(self.row['done'])

    def test_timeout_is_truncation_not_terminal(self):
        rows, _, delta, _ = finalize_goal_rollout(
            [self.row], self.terms, 'TIME_LIMIT', 15.0)
        self.assertTrue(rows[-1]['done'])
        self.assertFalse(rows[-1]['terminated'])
        self.assertEqual(rows[-1]['next_value'], -3.0)
        self.assertEqual(delta, 0.0)

    def test_no_candidate_is_terminal_failure(self):
        rows, _, delta, _ = finalize_goal_rollout(
            [self.row], self.terms, 'NO_CANDIDATE_TIMEOUT', 15.0)
        self.assertTrue(rows[-1]['done'])
        self.assertTrue(rows[-1]['terminated'])
        self.assertEqual(rows[-1]['next_value'], 0.0)
        self.assertEqual(delta, 0.0)

    def test_arrival_bonus_is_not_duplicated(self):
        row = dict(self.row, done=True, terminated=True, next_value=0.0,
                   next_observation=None, reward=17.0)
        rows, terms, delta, changed = finalize_goal_rollout(
            [row], [{'progress': 2.0, 'arrival': 15.0}], 'GOAL_REACHED', 15.0)
        self.assertEqual(delta, 0.0)
        self.assertFalse(changed)
        self.assertEqual(rows[-1]['reward'], 17.0)
        self.assertEqual(terms[-1]['arrival'], 15.0)


if __name__ == '__main__':
    unittest.main()
