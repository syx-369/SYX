"""近终点暂缓必须在真实策略计时分支中阻止新选点。"""

import json
import tempfile
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import known_goal_policy_node as policy_module
from terrain_graph.goal_dwell_hold import GoalDwellHold


class KnownGoalDwellHoldNodeTest(unittest.TestCase):
    def test_runtime_import_is_present(self):
        self.assertIs(policy_module.GoalDwellHold, GoalDwellHold)

    def test_no_new_target_during_bounded_hold(self):
        with tempfile.TemporaryDirectory(prefix='goal_hold_') as output:
            node = object.__new__(policy_module.KnownGoalPolicyNode)
            node.lock = threading.RLock()
            node.finished = False
            node.goal_reached = False
            node.execution_state = {'state': 'WAITING_FOR_VALID_TARGET'}
            node.start_sim_time = 90.0
            node.max_sim_time = 1000.0
            node.steps = 0
            node.max_steps = 10
            node.pending = None
            node.robot_map = (1.4, 0.0)
            node.goal_map = (0.0, 0.0)
            node.goal_dwell_hold = GoalDwellHold(1.5, 4.0)
            node.no_candidate_since = None
            node.output_dir = output
            decisions, invalid = [], []
            node.choose = lambda: decisions.append(1) or True
            node.publish_invalid = invalid.append
            node.finish = lambda reason: self.fail(
                '不能由估计位置直接宣布成功: ' + reason)
            with patch.object(policy_module.rospy.Time, 'now',
                              return_value=SimpleNamespace(to_sec=lambda: 100.0)):
                node.timer_callback(None)
            self.assertEqual(decisions, [])
            self.assertEqual(invalid, ['waiting for goal dwell confirmation'])
            with open(output + '/goal_dwell_hold.jsonl', encoding='utf-8') as stream:
                record = json.loads(stream.readline())
            self.assertEqual(record['event'], 'HOLD_STARTED')
            with patch.object(policy_module.rospy.Time, 'now',
                              return_value=SimpleNamespace(to_sec=lambda: 104.0)):
                node.timer_callback(None)
            self.assertEqual(decisions, [1])


if __name__ == '__main__':
    unittest.main()
