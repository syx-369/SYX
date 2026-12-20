#!/usr/bin/env python3
"""Terrain-Graph-DRL-v0：图策略、在线 A2C 和现有执行链的 ROS 适配器。"""

# PTV3 的 torch/numpy 必须先于 Ubuntu dist-packages 导入，随后再补 ROS 的
# rospkg 路径；反向顺序会让 Python 3.8 错载系统 numpy 1.17 二进制。
import torch
import sys
if '/usr/lib/python3/dist-packages' not in sys.path:
    sys.path.append('/usr/lib/python3/dist-packages')

import csv
import math
from dataclasses import asdict
import json
import os
import random
import threading
import time

import rospy
from geometry_msgs.msg import Point
from nav_msgs.msg import OccupancyGrid, Odometry

from terrain_graph.drl_environment import (
    EpisodeConfig, RewardConfig, TerrainGraphRLEnvironment,
)
from terrain_graph.drl_model import GraphPointerActorCritic
from terrain_graph.drl_observation import (
    ObservationConfig, edges_from_message, nodes_from_message,
)
from terrain_graph.drl_training import A2CTrainer, TrainerConfig
from terrain_graph.core import TerrainGrid
from terrain_graph.trajectory_risk import TrajectoryRiskAccumulator
from terrain_graph.msg import GreedyTarget, TerrainGraph
from std_msgs.msg import String


TERMINAL_STATES = frozenset(('REACHED', 'FAILED', 'CANCELLED', 'SAFE_STOP'))
WAITING_STATE = 'WAITING_FOR_VALID_TARGET'


def atomic_json(path, value):
    temporary = path + '.tmp'
    with open(temporary, 'w') as stream:
        json.dump(value, stream, indent=2, sort_keys=True, ensure_ascii=False)
        stream.write('\n')
    os.replace(temporary, path)


class TerrainGraphDRLPolicyNode:
    environment_class = TerrainGraphRLEnvironment

    def make_model(self, node_dim, embedding_dim, num_heads, num_layers,
                   feedforward_dim):
        return GraphPointerActorCritic(
            node_dim=node_dim, embedding_dim=embedding_dim,
            num_heads=num_heads, num_layers=num_layers,
            feedforward_dim=feedforward_dim)

    def make_trainer(self, model, config, device):
        return A2CTrainer(model, config, device=device, training=self.training)

    def __init__(self):
        self.policy_mode = rospy.get_param('~policy_mode', 'terrain_graph_drl')
        if self.policy_mode not in ('terrain_graph_drl', 'graph_drl', 'random'):
            raise ValueError('unsupported policy_mode: ' + self.policy_mode)
        self.training = bool(rospy.get_param('~training', False))
        self.deterministic = bool(rospy.get_param('~deterministic', not self.training))
        self.seed = int(rospy.get_param('~seed', 4777))
        self.episode_index = int(rospy.get_param('~episode_index', 0))
        self.checkpoint_path = rospy.get_param('~checkpoint_path', '')
        self.output_dir = os.path.abspath(rospy.get_param(
            '~output_dir', '/tmp/terrain_graph_drl_v0'))
        os.makedirs(self.output_dir, exist_ok=True)

        use_terrain = self.policy_mode != 'graph_drl'
        self.feature_names = [
            'relative_x', 'relative_y', 'frontier_utility', 'visited']
        if use_terrain:
            self.feature_names.append('terrain_risk')
        self.observation_config = ObservationConfig(
            coordinate_scale=rospy.get_param('~observation/coordinate_scale', 20.0),
            max_robot_node_distance=rospy.get_param(
                '~observation/max_robot_node_distance', 3.0),
            min_frontier_utility=rospy.get_param(
                '~observation/min_frontier_utility', 0.1),
            max_target_terrain_risk=rospy.get_param(
                '~observation/max_target_terrain_risk', 0.8),
            max_nodes=rospy.get_param('~observation/max_nodes', 256),
            use_terrain_feature=use_terrain,
            path_planner=rospy.get_param(
                '~path_planning/planner', 'distance_dijkstra'),
            terrain_mean_weight=rospy.get_param(
                '~path_planning/terrain_mean_weight', 2.0),
            terrain_max_weight=rospy.get_param(
                '~path_planning/terrain_max_weight', 1.0),
            unknown_weight=rospy.get_param(
                '~path_planning/unknown_weight', 0.5),
            risk_constraint_max_edge_risk=rospy.get_param(
                '~path_planning/risk_constraint_max_edge_risk', 0.65),
            risk_constraint_max_unknown_ratio=rospy.get_param(
                '~path_planning/risk_constraint_max_unknown_ratio', 0.5))
        self.reward_config = RewardConfig(
            exploration_gain_scale_m2=rospy.get_param(
                '~reward/exploration_gain_scale_m2', 10.0),
            w_exploration=rospy.get_param('~reward/w_exploration', 1.0),
            w_travel=rospy.get_param('~reward/w_travel', 0.05),
            w_terrain=rospy.get_param('~reward/w_terrain', 0.2),
            failure_penalty=rospy.get_param('~reward/failure_penalty', 2.0),
            finish_bonus=rospy.get_param('~reward/finish_bonus', 5.0))
        self.episode_config = EpisodeConfig(
            max_steps=rospy.get_param('~episode/max_steps', 8),
            max_sim_time_s=rospy.get_param('~episode/max_sim_time_s', 180.0),
            success_known_area_gain_m2=rospy.get_param(
                '~episode/success_known_area_gain_m2', 150.0),
            mask_failed_entry_edges=bool(rospy.get_param(
                '~runtime/mask_failed_entry_edges', False)),
            mask_stalled_entry_edges=bool(rospy.get_param(
                '~runtime/mask_stalled_entry_edges', False)))
        self.environment = self.environment_class(
            self.observation_config, self.reward_config, self.episode_config)

        self.random = random.Random(self.seed)
        self.trainer = None
        if self.policy_mode != 'random':
            # 必须先固定参数初始化，再构造网络；只在 Trainer 内设 seed 已经太晚。
            torch.manual_seed(self.seed)
            if torch.cuda.is_available():
                torch.cuda.manual_seed_all(self.seed)
            node_dim = 5 if use_terrain else 4
            model = self.make_model(
                node_dim=node_dim,
                embedding_dim=rospy.get_param('~network/embedding_dim', 64),
                num_heads=rospy.get_param('~network/num_heads', 4),
                num_layers=rospy.get_param('~network/num_layers', 3),
                feedforward_dim=rospy.get_param(
                    '~network/feedforward_dim', 128))
            trainer_config = TrainerConfig(
                learning_rate=rospy.get_param('~training/learning_rate', 3e-4),
                gamma=rospy.get_param('~training/gamma', 0.99),
                value_coef=rospy.get_param('~training/value_coef', 0.5),
                entropy_coef=rospy.get_param('~training/entropy_coef', 0.01),
                max_grad_norm=rospy.get_param('~training/max_grad_norm', 1.0),
                updates_per_transition=rospy.get_param(
                    '~training/updates_per_transition', 8),
                seed=self.seed)
            device = rospy.get_param('~runtime/device', 'cpu')
            if device.startswith('cuda') and not torch.cuda.is_available():
                rospy.logwarn('CUDA 不可用，Terrain-Graph-DRL 回退到 CPU')
                device = 'cpu'
            self.trainer = self.make_trainer(model, trainer_config, device)
            if self.checkpoint_path and os.path.exists(self.checkpoint_path):
                metadata = self.trainer.load(
                    self.checkpoint_path, load_optimizer=self.training)
                rospy.loginfo('已加载 DRL checkpoint: %s metadata=%s',
                              self.checkpoint_path, metadata)
            elif not self.training:
                raise ValueError('evaluation requires an existing checkpoint')

        self._lock = threading.RLock()
        self.nodes = ()
        self.edges = ()
        self.robot_position = None
        self.last_odom = None
        self.record_trajectory_risk = bool(rospy.get_param(
            '~runtime/record_trajectory_risk', False))
        self.trajectory_risk = (TrajectoryRiskAccumulator()
                                if self.record_trajectory_risk else None)
        self.known_area_m2 = 0.0
        self.execution_state = None
        self.total_travel_distance_m = 0.0
        self.initialized = False
        self.finished = False
        self.pending_policy = None
        self.pending_probability = 0.0
        self.pending_candidate_count = 0
        self.pending_started_wall = None
        self.pending_target_message = None
        self.action_mask_checks = 0
        self.action_mask_violations = 0
        self.total_terrain_cost = 0.0
        self.transition_rows = []
        self.started_wall = time.time()
        self.last_error = None
        self.audit_start = self.trainer.audit_state() if self.trainer else None
        self.action_evidence = {}
        self.audit_path = os.path.join(self.output_dir, 'audit_events.jsonl')
        self.refresh_path = os.path.join(self.output_dir, 'target_refresh.csv')
        with open(self.refresh_path, 'w', newline='') as stream:
            csv.writer(stream).writerow([
                'step', 'node_id', 'stamp', 'state', 'active_target_id', 'x', 'y'])
        atomic_json(os.path.join(self.output_dir, 'policy_start.json'), {
            'audit': self.audit_start, 'training': self.training,
            'python': sys.version, 'torch': torch.__version__,
            'reward_config': asdict(self.reward_config),
            'episode_config': asdict(self.episode_config),
            'ros_params': rospy.get_param('~')})

        self.transition_csv = os.path.join(self.output_dir, 'transitions.csv')
        self.summary_json = os.path.join(self.output_dir, 'episode_summary.json')
        self._prepare_transition_csv()
        self.target_pub = rospy.Publisher(
            '/terrain_graph/greedy_target', GreedyTarget,
            queue_size=1, latch=True)
        self.policy_state_pub = rospy.Publisher(
            '/terrain_graph/drl_policy_state', String, queue_size=10, latch=True)
        rospy.Subscriber('/terrain_graph/informative_graph', TerrainGraph,
                         self.graph_callback, queue_size=2)
        rospy.Subscriber('/laser_odom_init', Odometry,
                         self.odom_callback, queue_size=10)
        self.coverage_map_topic = rospy.get_param(
            '~runtime/coverage_map_topic', '/plane_OccMap')
        rospy.Subscriber(self.coverage_map_topic, OccupancyGrid,
                         self.map_callback, queue_size=2)
        if self.record_trajectory_risk:
            rospy.Subscriber('/plane_OccMap', OccupancyGrid,
                             self.terrain_map_callback, queue_size=1)
        rospy.Subscriber('/terrain_graph/execution_state', String,
                         self.execution_callback, queue_size=10)
        rate = float(rospy.get_param('~runtime/policy_rate_hz', 5.0))
        self.save_every = int(rospy.get_param(
            '~runtime/save_checkpoint_every_steps', 1))
        self.initial_settle_sim_s = float(rospy.get_param(
            '~runtime/initial_observation_settle_sim_s', 5.0))
        self.initial_ready_sim_time = None
        self.candidate_wait_timeout_sim_s = float(rospy.get_param(
            '~runtime/candidate_wait_timeout_sim_s', 5.0))
        self.no_candidate_since_sim_time = None
        self.timer = rospy.Timer(rospy.Duration(1.0 / rate), self.timer_callback)
        rospy.on_shutdown(self.shutdown)
        rospy.loginfo(
            'Terrain-Graph-DRL-v0 mode=%s training=%s deterministic=%s seed=%d',
            self.policy_mode, self.training, self.deterministic, self.seed)

    def _prepare_transition_csv(self):
        with open(self.transition_csv, 'w', newline='') as stream:
            csv.writer(stream).writerow([
                'episode', 'step', 'policy_mode', 'training', 'seed',
                'node_id', 'action_probability', 'candidate_count', 'outcome',
                'outcome_reason', 'execution_failure',
                'reward', 'exploration_gain_m2', 'travel_distance_m',
                'terrain_cost_risk_m', 'known_area_m2',
                'known_area_gain_m2', 'exploration_ratio',
                'total_travel_distance_m', 'failure_count',
                'policy_loss', 'value_loss', 'entropy', 'advantage',
                'grad_norm',
                'area_reward', 'distance_penalty', 'terrain_penalty',
                'failure_penalty', 'success_bonus', 'total_reward',
                'critic_value', 'total_loss', 'checkpoint_updates',
                'failed_entry_edge_count', 'newly_blocked_entry_edge',
            ])

    def graph_callback(self, message):
        with self._lock:
            self.nodes = nodes_from_message(message.nodes)
            self.edges = edges_from_message(message.edges)

    def odom_callback(self, message):
        point = message.pose.pose.position
        with self._lock:
            self.robot_position = (float(point.x), float(point.y))
            stamp = message.header.stamp.to_sec()
            self.last_odom = (float(point.x), float(point.y), stamp,
                              message.header.frame_id)
            if self.trajectory_risk is not None and self.initialized:
                self.trajectory_risk.add_pose(*self.last_odom)

    def terrain_map_callback(self, message):
        try:
            info = message.info
            grid = TerrainGrid(info.origin.position.x, info.origin.position.y,
                               info.resolution, info.width, info.height,
                               message.data)
        except ValueError as error:
            rospy.logwarn_throttle(10.0, 'invalid terrain map: %s', error)
            return
        stamp = message.header.stamp.to_sec() or self._sim_time()
        with self._lock:
            self.trajectory_risk.set_map(grid, stamp, message.header.frame_id)

    def map_callback(self, message):
        known = sum(value >= 0 for value in message.data)
        with self._lock:
            self.known_area_m2 = known * message.info.resolution ** 2

    def execution_callback(self, message):
        try:
            state = json.loads(message.data)
        except (TypeError, ValueError):
            return
        with self._lock:
            self.execution_state = state
            with open(self.audit_path, 'a') as stream:
                stream.write(json.dumps({'kind': 'execution_state',
                                         'state': state}) + '\n')
            self.total_travel_distance_m = float(
                state.get('total_travel_distance', self.total_travel_distance_m))

    @staticmethod
    def _sim_time():
        return rospy.Time.now().to_sec()

    def _update_environment_state(self):
        self.environment.update_state(
            self.nodes, self.edges, self.robot_position,
            self.known_area_m2, self.total_travel_distance_m,
            self._sim_time())

    def _publish_invalid_target(self, reason):
        message = GreedyTarget()
        message.header.stamp = rospy.Time.now()
        message.header.frame_id = 'map'
        message.node_id = -1
        message.current_node_id = -1
        message.valid = False
        message.reason = reason
        self.target_pub.publish(message)

    def _publish_action(self, observation, node_id):
        candidate = observation.candidate_for_node(node_id)
        current_id = observation.node_ids[observation.current_index]
        message = GreedyTarget()
        message.header.stamp = rospy.Time.now()
        message.header.frame_id = 'map'
        message.node_id = candidate.node_id
        message.current_node_id = current_id
        message.position = Point(candidate.x, candidate.y, 0.0)
        message.score = self.pending_probability
        message.frontier_utility = candidate.frontier_utility
        message.terrain_risk = candidate.terrain_risk
        message.path_distance = candidate.path_distance
        message.path_mean_risk = candidate.path_mean_risk
        message.path_max_risk = candidate.path_max_risk
        message.path_integrated_risk = candidate.path_integrated_risk
        message.valid = True
        message.target_switched = False
        message.reason = '{} selected legal node'.format(self.policy_mode)
        self.pending_target_message = message
        self.target_pub.publish(message)
        self._record_refresh(message)

    def _record_refresh(self, message):
        state = self.execution_state or {}
        with open(self.refresh_path, 'a', newline='') as stream:
            csv.writer(stream).writerow([
                self.environment.steps + 1, message.node_id,
                message.header.stamp.to_sec(), state.get('state'),
                state.get('active_target_id'), message.position.x,
                message.position.y])

    def _refresh_pending_target(self):
        """保持已锁定 action 新鲜；只刷新时间戳，不重新选点或改变内容。"""
        if self.pending_target_message is None:
            return
        self.pending_target_message.header.stamp = rospy.Time.now()
        self.target_pub.publish(self.pending_target_message)
        self._record_refresh(self.pending_target_message)

    def _select_and_publish(self, observation):
        self.pending_candidate_count = len(observation.candidates)
        if self.policy_mode == 'random':
            position = self.random.randrange(len(observation.candidates))
            node_id = observation.candidates[position].node_id
            self.pending_policy = None
            self.pending_probability = 1.0 / len(observation.candidates)
        else:
            self.pending_policy = self.trainer.select_action(
                observation, deterministic=self.deterministic)
            node_id = self.pending_policy.node_id
            self.pending_probability = self.pending_policy.probability
        self.action_mask_checks += 1
        if node_id not in {candidate.node_id for candidate in observation.candidates}:
            self.action_mask_violations += 1
            raise ValueError('policy selected a masked action: {}'.format(node_id))
        self.environment.begin_step(node_id)
        probabilities = (list(self.pending_policy.probabilities)
                         if self.pending_policy else
                         [1.0 / len(observation.candidates)] * len(observation.candidates))
        self.action_evidence = {
            'kind': 'action', 'step': self.environment.steps + 1,
            'node_id': node_id, 'deterministic': self.deterministic,
            'node_ids': observation.node_ids,
            'candidate_indices': observation.candidate_indices,
            'candidate_ids': [c.node_id for c in observation.candidates],
            'action_mask': observation.action_mask,
            'probabilities': probabilities,
            'entropy': -sum(p * math.log(p) for p in probabilities if p > 0),
            'critic_value': (float(self.pending_policy.value.detach().cpu())
                             if self.pending_policy else None),
            'observation': asdict(observation),
            'selected_candidate': asdict(observation.candidate_for_node(node_id)),
            'known_area_before': self.environment.pending.known_area_before_m2,
            'travel_before': self.environment.pending.travel_before_m,
            'start_sim_time': self._sim_time()}
        with open(self.audit_path, 'a') as stream:
            stream.write(json.dumps(self.action_evidence) + '\n')
        self.pending_started_wall = time.time()
        self._publish_action(observation, node_id)
        rospy.loginfo('DRL action step=%d node=%d p=%.4f candidates=%d',
                      self.environment.steps + 1, node_id,
                      self.pending_probability, len(observation.candidates))

    def _record_transition(self, result, train_metrics):
        terms = result.info['reward_terms']
        row = [
            self.episode_index, result.info['step'], self.policy_mode,
            self.training, self.seed, result.info['action_node_id'],
            self.pending_probability, self.pending_candidate_count,
            result.info['outcome'], result.info['outcome_reason'],
            result.info['execution_failure'], result.reward,
            terms['exploration_gain_positive_m2'], terms['travel_distance_m'],
            terms['terrain_cost_risk_m'], result.info['known_area_m2'],
            result.info['known_area_gain_m2'], result.info['exploration_ratio'],
            result.info['total_travel_distance_m'],
            result.info['failure_count'], train_metrics['policy_loss'],
            train_metrics['value_loss'], train_metrics['entropy'],
            train_metrics['advantage'], train_metrics['grad_norm'],
            terms['exploration_term'], terms['travel_term'], terms['terrain_term'],
            terms['failure_term'], terms['finish_term'], result.reward,
            train_metrics.get('critic_value'), train_metrics.get('total_loss', 0),
            self.trainer.update_count if self.trainer else 0,
            result.info.get('failed_entry_edge_count', 0),
            result.info.get('newly_blocked_entry_edge'),
        ]
        with open(self.transition_csv, 'a', newline='') as stream:
            csv.writer(stream).writerow(row)
        self.transition_rows.append(row)
        self.total_terrain_cost += terms['terrain_cost_risk_m']
        with open(self.audit_path, 'a') as stream:
            stream.write(json.dumps({
                'kind': 'transition', 'step': result.info['step'],
                'info': result.info, 'train_metrics': train_metrics,
                'reward': result.reward, 'end_sim_time': self._sim_time(),
                'known_area_after': self.known_area_m2,
                'travel_after': self.total_travel_distance_m}) + '\n')

    def _save_checkpoint(self):
        if self.trainer is None or not self.training or not self.checkpoint_path:
            return
        self.trainer.save(self.checkpoint_path, {
            'policy_mode': self.policy_mode,
            'last_episode_index': self.episode_index,
            'seed': self.seed,
            'feature_names': self.feature_names,
        })

    def _complete_pending(self, outcome):
        self._publish_invalid_target('waiting for next DRL action')
        self._update_environment_state()
        outcome_reason = str(self.execution_state.get('reason', ''))
        result = self.environment.complete_step(outcome, outcome_reason)
        if self.trainer is not None and self.pending_policy is not None:
            train_metrics = self.trainer.update(
                self.pending_policy, result.reward,
                result.observation, result.done or outcome == 'SAFE_STOP')
        else:
            train_metrics = {
                'policy_loss': 0.0, 'value_loss': 0.0, 'entropy': 0.0,
                'advantage': 0.0, 'grad_norm': 0.0}
        self._record_transition(result, train_metrics)
        if (self.training and self.save_every > 0 and
                self.environment.steps % self.save_every == 0):
            self._save_checkpoint()
        self.pending_policy = None
        self.pending_started_wall = None
        self.pending_target_message = None
        rospy.loginfo('DRL transition step=%d outcome=%s reward=%.4f gain=%.2f',
                      result.info['step'], outcome, result.reward,
                      result.info['known_area_gain_m2'])
        if result.done or outcome == 'SAFE_STOP':
            self._finish_episode(result.info, 'ENV_DONE')

    def _finish_episode(self, info, reason):
        if self.finished:
            return
        self.finished = True
        self._publish_invalid_target('DRL episode finished')
        if self.trainer is not None and self.training:
            try:
                self._save_checkpoint()
            except (ValueError, RuntimeError) as error:
                self.last_error = repr(error)
        gain = (self.known_area_m2 - self.environment.initial_known_area_m2
                if self.initialized else 0.0)
        travel = (self.total_travel_distance_m -
                  self.environment.initial_travel_distance_m
                  if self.initialized else 0.0)
        terminal = info.get('terminal', {}) if info else {}
        summary = {
            'version': 'Terrain-Graph-DRL-v0',
            'episode_index': self.episode_index,
            'policy_mode': self.policy_mode,
            'training': self.training,
            'deterministic': self.deterministic,
            'seed': self.seed,
            'finish_reason': reason,
            'success': bool(terminal.get('success', False)),
            # success 只表示达到配置的面积增益代理阈值；当前没有可靠的
            # ground-truth 可探索区域 mask，不能把它解释为全场景覆盖完成。
            'success_is_known_area_proxy': True,
            'success_known_area_gain_threshold_m2': (
                self.episode_config.success_known_area_gain_m2),
            'full_scene_coverage_ratio': None,
            'episode_reward': self.environment.total_reward,
            'exploration_ratio': min(1.0, max(
                0.0, gain /
                self.episode_config.success_known_area_gain_m2)),
            'known_area_start_m2': (
                self.environment.initial_known_area_m2 if self.initialized else None),
            'known_area_end_m2': self.known_area_m2,
            'known_area_gain_m2': gain,
            'episode_steps': self.environment.steps,
            'path_length_m': travel,
            'terrain_cost_risk_m': self.total_terrain_cost,
            'failure_count': self.environment.failure_count,
            'failed_entry_edge_count': len(
                self.environment.failed_entry_edges),
            'failed_entry_edges': sorted(self.environment.failed_entry_edges),
            'action_mask_checks': self.action_mask_checks,
            'action_mask_violations': self.action_mask_violations,
            'terminal': terminal,
            'checkpoint_path': self.checkpoint_path,
            'checkpoint_updates': (
                self.trainer.update_count if self.trainer is not None else 0),
            'wall_duration_s': time.time() - self.started_wall,
            'error': self.last_error,
            'audit_start': self.audit_start,
            'audit_end': self.trainer.audit_state() if self.trainer else None,
            'episode_sim_duration_s': (self._sim_time() -
                self.environment.started_sim_time_s if self.initialized else 0),
        }
        if self.trajectory_risk is not None:
            summary['trajectory_risk'] = self.trajectory_risk.snapshot()
        atomic_json(self.summary_json, summary)
        self.policy_state_pub.publish(String(json.dumps(summary, sort_keys=True)))
        rospy.loginfo('DRL episode finished: %s', summary)
        rospy.signal_shutdown('DRL episode finished: ' + reason)

    def timer_callback(self, _event):
        with self._lock:
            if self.finished:
                return
            try:
                if (not self.nodes or self.robot_position is None or
                        self.known_area_m2 <= 0.0 or self.execution_state is None):
                    return
                state = self.execution_state.get('state')
                self._update_environment_state()
                if not self.initialized:
                    if state != WAITING_STATE:
                        self.initial_ready_sim_time = None
                        return
                    if self.initial_ready_sim_time is None:
                        self.initial_ready_sim_time = self._sim_time()
                        return
                    if (self._sim_time() - self.initial_ready_sim_time <
                            self.initial_settle_sim_s):
                        return
                    observation = self.environment.reset()
                    if self.trajectory_risk is not None:
                        self.trajectory_risk.reset(*self.last_odom)
                    self.initialized = True
                    if not observation.candidates:
                        self.no_candidate_since_sim_time = self._sim_time()
                        return
                    self._select_and_publish(observation)
                    return

                if self.environment.pending is not None and state in TERMINAL_STATES:
                    self._complete_pending(state)
                    return

                if self.environment.pending is not None:
                    self._refresh_pending_target()
                    return

                if self.environment.pending is None and state == WAITING_STATE:
                    observation_error = None
                    try:
                        observation = self.environment.get_observation()
                    except ValueError as error:
                        observation = None
                        observation_error = str(error)
                    if observation is None or not observation.candidates:
                        now = self._sim_time()
                        if self.no_candidate_since_sim_time is None:
                            self.no_candidate_since_sim_time = now
                            return
                        if (now - self.no_candidate_since_sim_time <
                                self.candidate_wait_timeout_sim_s):
                            return
                        terminal = {'no_candidate': True}
                        if observation_error is not None:
                            terminal['observation_error'] = observation_error
                        self._finish_episode(
                            {'terminal': terminal}, 'NO_CANDIDATE_TIMEOUT')
                        return
                    self.no_candidate_since_sim_time = None
                    self._select_and_publish(observation)
            except Exception as error:  # 保留证据并安全停止，不让异常静默丢失。
                self.last_error = repr(error)
                rospy.logerr('Terrain-Graph-DRL policy error: %r', error)
                self._finish_episode(
                    {'terminal': {'policy_error': repr(error)}}, 'POLICY_ERROR')

    def shutdown(self):
        try:
            self._publish_invalid_target('DRL policy shutdown')
        except rospy.ROSException:
            pass


if __name__ == '__main__':
    rospy.init_node('terrain_graph_drl_policy')
    TerrainGraphDRLPolicyNode()
    rospy.spin()
