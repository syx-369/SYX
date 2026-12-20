#!/usr/bin/env python3
"""冻结 PPO-v3.1＋终点邻域合法动作优先；只用于独立评估。"""

from dataclasses import replace
import json
import math
import os
import sys

import torch

if '/usr/lib/python3/dist-packages' not in sys.path:
    sys.path.append('/usr/lib/python3/dist-packages')
sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))

import rospy

from known_goal_policy_node import atomic_json
from known_goal_ppo_v3_policy_node import KnownGoalPPOV3PolicyNode
from terrain_graph.goal_terminal_guard import (
    GoalTerminalGuardConfig, choose_terminal_guard_candidate)


class KnownGoalPPOV3TerminalGuardNode(KnownGoalPPOV3PolicyNode):
    policy_version = 'Terrain-Graph-Goal-PPO-v3-TerminalGuard-v1'

    def __init__(self):
        self.terminal_guard_config = GoalTerminalGuardConfig()
        self.guard_overrides = 0
        self.guard_decisions = 0
        super().__init__()
        if self.training:
            raise ValueError('terminal guard is evaluation-only')
        path = os.path.join(self.output_dir, 'policy_start.json')
        with open(path, encoding='utf-8') as stream:
            metadata = json.load(stream)
        metadata['goal_terminal_guard'] = self.terminal_guard_config.__dict__
        metadata['guarded_rollout_is_on_policy'] = False
        metadata['ppo_checkpoint_unchanged'] = True
        atomic_json(path, metadata)

    def choose(self):
        if not self.nodes or self.robot_map is None or self.goal_map is None:
            return False
        try:
            observation = self.current_observation()
        except ValueError as error:
            rospy.logwarn_throttle(10., 'goal PPO observation: %s', error)
            return False
        if not observation.candidates:
            return False
        proposed = self.trainer.select_action(observation, deterministic=True)
        candidate, guard = choose_terminal_guard_candidate(
            observation, proposed.node_id, self.robot_map, self.goal_map,
            self.terminal_guard_config)
        position = next(index for index, item in enumerate(
            observation.candidates) if item.node_id == candidate.node_id)
        probability = float(proposed.probabilities[position])
        action = replace(
            proposed, node_id=candidate.node_id, action_position=position,
            probability=probability,
            log_probability=torch.log(torch.tensor(
                max(probability, 1e-30), dtype=torch.float32,
                device=self.trainer.device)))
        node = next(item for item in self.nodes
                    if item.node_id == candidate.node_id)
        risk = self.trajectory_risk.snapshot()
        travel = float((self.execution_state or {}).get(
            'total_travel_distance', 0.))
        self.pending_observation = observation
        self.pending_action = action
        self.pending_measurements = {
            'goal_distance_m': math.hypot(
                self.robot_map[0] - self.goal_map[0],
                self.robot_map[1] - self.goal_map[1]),
            'travel_m': travel,
            'risk_integral_m': risk['risk_integral_m'],
            'unknown_distance_m': risk['unknown_distance_m'],
        }
        self.guard_decisions += 1
        override = candidate.node_id != proposed.node_id
        self.guard_overrides += int(override)
        self.publish_choice(
            node, candidate.path_distance, candidate.path_mean_risk,
            candidate.path_max_risk, candidate.path_integrated_risk,
            'goal_conditioned_ppo_terminal_guard', probability)
        with open(os.path.join(self.output_dir, 'goal_guard_decisions.jsonl'),
                  'a', encoding='utf-8') as stream:
            stream.write(json.dumps({
                'decision_index': self.steps + 1,
                'sim_time_s': self.pending_started,
                'proposed_ppo_node_id': proposed.node_id,
                'executed_node_id': candidate.node_id,
                'override': override,
                'proposed_probability': proposed.probability,
                'executed_ppo_probability': probability,
                'candidate_count': len(observation.candidates),
                'guard': guard,
                'rollout_is_on_policy': False,
            }, ensure_ascii=False, allow_nan=False) + '\n')
        return True

    def finish(self, reason, error=None):
        atomic_json(os.path.join(self.output_dir, 'goal_guard_audit.json'), {
            'guard_decisions': self.guard_decisions,
            'guard_overrides': self.guard_overrides,
            'config': self.terminal_guard_config.__dict__,
            'rollout_is_on_policy': False,
            'checkpoint_unchanged': True,
        })
        super().finish(reason, error)


if __name__ == '__main__':
    rospy.init_node('terrain_graph_known_goal_policy')
    KnownGoalPPOV3TerminalGuardNode()
    rospy.spin()
