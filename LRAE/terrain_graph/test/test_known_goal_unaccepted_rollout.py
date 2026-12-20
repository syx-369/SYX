"""执行器拒收动作时，PPO 必须实际写入失败 transition。"""

import json
import tempfile
from types import SimpleNamespace
import unittest

import torch

from known_goal_ppo_policy_node import KnownGoalPPOPolicyNode
from terrain_graph.drl_observation import ActionCandidate, GraphObservation
from terrain_graph.drl_training import PendingPolicyAction
from terrain_graph.goal_ppo import GoalRewardConfig


class UnacceptedRolloutTest(unittest.TestCase):
    def test_rejected_action_persisted_once(self):
        candidate = ActionCandidate(
            node_id=42, node_index=0, x=0.0, y=0.0,
            frontier_utility=0.5, terrain_risk=0.1,
            path_distance=1.0, path_mean_risk=0.1,
            path_max_risk=0.1, path_integrated_risk=0.1,
            path_node_ids=(42,))
        observation = GraphObservation(
            node_ids=(42,), node_features=((0.0,),),
            adjacency=((True,),), current_index=0,
            candidate_indices=(0,), candidates=(candidate,),
            feature_names=('test_feature',))
        action = PendingPolicyAction(
            node_id=42, action_position=0,
            log_probability=torch.tensor(0.0),
            entropy=torch.tensor(0.0), value=torch.tensor(0.0),
            probability=1.0, observation=observation,
            probabilities=(1.0,))
        with tempfile.TemporaryDirectory(prefix='goal_rejection_') as output:
            node = object.__new__(KnownGoalPPOPolicyNode)
            node.output_dir = output
            node.pending = (42, 'goal_conditioned_ppo')
            node.pending_observation = observation
            node.pending_action = action
            node.pending_measurements = {
                'goal_distance_m': 2.0, 'travel_m': 0.0,
                'risk_integral_m': 0.0, 'unknown_distance_m': 0.0}
            node.trajectory_risk = SimpleNamespace(snapshot=lambda: {
                'risk_integral_m': 0.0, 'unknown_distance_m': 0.0})
            node.trainer = SimpleNamespace(state_value=lambda _: 0.0)
            node.current_observation = lambda exclude_pending=False: observation
            node.execution_state = {'total_travel_distance': 0.0}
            node.reward_config = GoalRewardConfig()
            node.robot_map = (0.0, 0.0)
            node.goal_map = (2.0, 0.0)
            node.steps = 0
            node.max_steps = 5
            node.failure_count = 0
            node.excluded_ids = set()
            node.last_published = object()
            node.publish_invalid = lambda _: None
            node.policy_hash = 'frozen-test-hash'
            node.rollout_count = 0
            node.total_reward = 0.0
            node.reward_terms = []
            node.resolve_unaccepted_subgoal()
            with open(output + '/rollout.jsonl', encoding='utf-8') as stream:
                rows = [json.loads(line) for line in stream]
            self.assertEqual(len(rows), 1)
            self.assertEqual(rows[0]['node_id'], 42)
            self.assertEqual(rows[0]['outcome'], 'NOT_ACCEPTED')
            self.assertAlmostEqual(rows[0]['reward'], -2.0)
            self.assertEqual((node.steps, node.failure_count,
                              node.rollout_count), (1, 1, 1))
            self.assertEqual(node.excluded_ids, {42})
            self.assertIsNone(node.pending_action)
            node.resolve_unaccepted_subgoal()
            self.assertEqual(node.rollout_count, 1)


if __name__ == '__main__':
    unittest.main()
