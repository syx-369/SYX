#!/usr/bin/env python3
"""目标条件地形风险 PPO：只在 Gazebo 回合采样，参数更新在回合之间。"""

import torch
import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from known_goal_policy_node import (KnownGoalPolicyNode, atomic_json,
                                    rospy)
from nav_msgs.msg import OccupancyGrid

from terrain_graph.core import TerrainGrid
from terrain_graph.goal_ppo import (GoalRewardConfig, goal_observation,
                                    goal_step_reward)
from terrain_graph.goal_ppo_training import make_goal_ppo_trainer
from terrain_graph.goal_rollout_finalizer import finalize_goal_rollout
from terrain_graph.ppo_buffer import RolloutTransition
from terrain_graph.trajectory_risk import TrajectoryRiskAccumulator


class KnownGoalPPOPolicyNode(KnownGoalPolicyNode):
    policy_version = 'Terrain-Graph-Goal-PPO-v1'

    def make_trainer(self):
        return make_goal_ppo_trainer(
            seed=self.seed, training=self.training, device='cpu')

    def __init__(self):
        self.ppo_ready = False
        super().__init__()
        self.training = bool(rospy.get_param('~training', False))
        self.seed = int(rospy.get_param('~seed', 4777))
        self.checkpoint_path = rospy.get_param('~checkpoint_path', '')
        self.reward_config = GoalRewardConfig(
            travel_per_m=float(rospy.get_param('~reward_travel_per_m', 0.05)))
        self.reward_config.validate()
        self.trainer = self.make_trainer()
        config = self.trainer.config
        if not self.checkpoint_path or not os.path.isfile(self.checkpoint_path):
            raise ValueError('goal PPO requires independent checkpoint')
        self.trainer.load(self.checkpoint_path, load_optimizer=False)
        self.policy_hash = self.trainer.audit_state()[
            'model_parameter_sha256']
        self.trajectory_risk = TrajectoryRiskAccumulator()
        self.last_odom = None
        self.pending_observation = None
        self.pending_action = None
        self.pending_measurements = None
        self.rollout_count = 0
        self.total_reward = 0.0
        self.reward_terms = []
        rospy.Subscriber('/plane_OccMap', OccupancyGrid,
                         self.terrain_map_callback, queue_size=1)
        atomic_json(os.path.join(self.output_dir, 'policy_start.json'), {
            'version': self.policy_version,
            'training': self.training,
            'seed': self.seed,
            'checkpoint_path': self.checkpoint_path,
            'policy_hash': self.policy_hash,
            'uses_old_ppo_checkpoint': False,
            'goal_world_xy': self.goal_world,
            'goal_dwell_hold_sim_s': self.goal_dwell_hold.max_wait_sim_s,
            'world_truth_used_for_action_selection': False,
            'reward': 'goal progress + arrival - travel - actual terrain risk '
                      '- unknown terrain - failure',
            'ppo_config': config.__dict__,
            'reward_config': self.reward_config.__dict__,
        })
        self.ppo_ready = True

    def odom_callback(self, message):
        super().odom_callback(message)
        if not hasattr(self, 'trajectory_risk'):
            return
        point = message.pose.pose.position
        stamp = message.header.stamp.to_sec()
        with self.lock:
            self.last_odom = (point.x, point.y, stamp,
                              message.header.frame_id)
            if self.start_sim_time is not None:
                self.trajectory_risk.add_pose(*self.last_odom)

    def terrain_map_callback(self, message):
        try:
            info = message.info
            grid = TerrainGrid(info.origin.position.x,
                               info.origin.position.y, info.resolution,
                               info.width, info.height, message.data)
        except ValueError:
            return
        stamp = message.header.stamp.to_sec() or rospy.Time.now().to_sec()
        with self.lock:
            self.latest_terrain_grid = grid
            self.trajectory_risk.set_map(
                grid, stamp, message.header.frame_id)

    def current_observation(self, exclude_pending=False):
        state = self.execution_state or {}
        excluded = (set(self.excluded_ids) |
                    set(state.get('completed_target_ids', [])))
        if exclude_pending and self.pending is not None:
            excluded.add(self.pending[0])
        return goal_observation(
            self.nodes, self.edges, self.robot_map, self.goal_map,
            excluded_node_ids=frozenset(excluded),
            config=self.observation_config)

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
        action = self.trainer.select_action(
            observation, deterministic=not self.training)
        candidate = observation.candidate_for_node(action.node_id)
        node = next(n for n in self.nodes if n.node_id == action.node_id)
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
        self.publish_choice(
            node, candidate.path_distance, candidate.path_mean_risk,
            candidate.path_max_risk, candidate.path_integrated_risk,
            'goal_conditioned_ppo', action.probability)
        return True

    def on_subgoal_finished(self, outcome, force_done=False, arrived=False):
        if self.pending_action is None:
            return
        before = self.pending_measurements
        after_risk = self.trajectory_risk.snapshot()
        state = self.execution_state or {}
        after_travel = float(state.get('total_travel_distance',
                                       before['travel_m']))
        distance_after = math.hypot(
            self.robot_map[0] - self.goal_map[0],
            self.robot_map[1] - self.goal_map[1])
        travel = max(0., after_travel - before['travel_m'])
        risk = max(0., after_risk['risk_integral_m'] -
                   before['risk_integral_m'])
        unknown = min(travel, max(
            0., after_risk['unknown_distance_m'] -
            before['unknown_distance_m']))
        reward, terms = goal_step_reward(
            before['goal_distance_m'], distance_after, travel,
            risk, unknown,
            execution_failed=outcome not in ('REACHED', 'GOAL_REACHED'),
            arrived=arrived, config=self.reward_config)
        done = (force_done or arrived or
                self.steps + 1 >= self.max_steps)
        terminated = bool(arrived or outcome == 'SAFE_STOP')
        next_observation = None
        if not terminated:
            try:
                next_observation = self.current_observation(
                    exclude_pending=True)
            except ValueError:
                pass
        next_value = (self.trainer.state_value(next_observation)
                      if next_observation is not None and not terminated
                      else 0.)
        action = self.pending_action
        observation = self.pending_observation
        selected = observation.candidate_for_node(action.node_id)
        transition = RolloutTransition(
            observation=observation, node_id=action.node_id,
            local_index=selected.node_index,
            action_position=action.action_position,
            old_log_probability=float(action.log_probability.cpu()),
            value=float(action.value.cpu()), reward=reward,
            done=done, terminated=terminated,
            next_observation=next_observation,
            next_value=next_value,
            outcome=outcome,
            path_risk=selected.path_mean_risk,
            known_area_gain=0., policy_hash=self.policy_hash,
            episode_id=self.output_dir)
        transition.validate()
        with open(os.path.join(self.output_dir, 'rollout.jsonl'), 'a',
                  encoding='utf-8') as stream:
            stream.write(json.dumps(transition.to_dict(),
                                    ensure_ascii=False) + '\n')
        self.rollout_count += 1
        self.total_reward += reward
        self.reward_terms.append(terms)
        self.pending_action = None
        self.pending_observation = None
        self.pending_measurements = None

    def finish(self, reason, error=None):
        if self.pending_action is not None:
            self.on_subgoal_finished(
                'GOAL_REACHED' if reason == 'GOAL_REACHED' else 'TRUNCATED',
                force_done=True, arrived=reason == 'GOAL_REACHED')
            self.steps += 1
        finalization = {'changed': False, 'reward_delta': 0.0}
        if self.rollout_count:
            rollout_path = os.path.join(self.output_dir, 'rollout.jsonl')
            with open(rollout_path, encoding='utf-8') as stream:
                rows = [json.loads(line) for line in stream if line.strip()]
            updated, terms, delta, changed = finalize_goal_rollout(
                rows, self.reward_terms, reason,
                self.reward_config.arrival_bonus)
            if changed:
                for row in updated:
                    RolloutTransition.from_dict(row)
                temporary = rollout_path + '.finalizing'
                with open(temporary, 'w', encoding='utf-8') as stream:
                    for row in updated:
                        stream.write(json.dumps(row, ensure_ascii=False) + '\n')
                os.replace(temporary, rollout_path)
                self.reward_terms = terms
                self.total_reward += delta
            finalization = {'changed': changed, 'reward_delta': delta}
        extra = {
            'ppo_transitions': self.rollout_count,
            'ppo_reward': self.total_reward,
            'policy_hash': self.policy_hash,
            'checkpoint_path': self.checkpoint_path,
            'trajectory_risk': self.trajectory_risk.snapshot(),
            'reward_terms': self.reward_terms,
            'terminal_finalization': finalization,
        }
        atomic_json(os.path.join(self.output_dir, 'ppo_goal_audit.json'), extra)
        super().finish(reason, error)

    def timer_callback(self, event):
        if not getattr(self, 'ppo_ready', False):
            return
        super().timer_callback(event)


if __name__ == '__main__':
    rospy.init_node('terrain_graph_known_goal_policy')
    KnownGoalPPOPolicyNode()
    rospy.spin()
