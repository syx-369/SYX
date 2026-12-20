#!/usr/bin/env python3
"""未知环境、已知终点的分层子目标基线；不加载旧探索 PPO。"""

import json
import math
import os
import sys
import threading
import time

if '/usr/lib/python3/dist-packages' not in sys.path:
    sys.path.append('/usr/lib/python3/dist-packages')
import rospy
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from std_msgs.msg import String

from terrain_graph.drl_observation import (
    ObservationConfig, build_observation, edges_from_message,
    nodes_from_message,
)
from terrain_graph.full_exploration import MapToWorld
from terrain_graph.goal_dwell_hold import GoalDwellHold
from terrain_graph.goal_navigation import choose_goal_frontier
from terrain_graph.known_goal_core import choose_near_goal_node
from terrain_graph.msg import GreedyTarget, TerrainGraph


def atomic_json(path, payload):
    temporary = path + '.tmp'
    with open(temporary, 'w', encoding='utf-8') as stream:
        json.dump(payload, stream, ensure_ascii=False, sort_keys=True,
                  indent=2, allow_nan=False)
        stream.write('\n')
    os.replace(temporary, path)


def inverse_project(transform, world_x, world_y):
    determinant = transform.r00 * transform.r11 - transform.r01 * transform.r10
    if abs(determinant) < 1e-6:
        raise ValueError('invalid world/map rotation')
    dx, dy = world_x - transform.tx, world_y - transform.ty
    return ((transform.r11 * dx - transform.r01 * dy) / determinant,
            (-transform.r10 * dx + transform.r00 * dy) / determinant)


class KnownGoalPolicyNode:
    def __init__(self):
        self.output_dir = os.path.abspath(rospy.get_param('~output_dir'))
        os.makedirs(self.output_dir, exist_ok=True)
        self.goal_world = (float(rospy.get_param('~goal_world_x')),
                           float(rospy.get_param('~goal_world_y')))
        self.spawn_world = (float(rospy.get_param('~spawn_world_x')),
                            float(rospy.get_param('~spawn_world_y')))
        self.goal_radius = float(rospy.get_param('~goal_radius_m', 1.5))
        self.max_steps = int(rospy.get_param('~max_subgoal_decisions', 100))
        self.max_sim_time = float(rospy.get_param('~max_sim_time_s', 850.0))
        self.settle_sim = float(rospy.get_param('~initial_settle_sim_s', 2.0))
        self.no_candidate_timeout = float(rospy.get_param(
            '~no_candidate_timeout_sim_s', 20.0))
        self.goal_dwell_hold = GoalDwellHold(self.goal_radius, float(
            rospy.get_param('~goal_dwell_hold_sim_s', 0.0)))
        if (self.goal_radius <= 0 or self.max_steps < 1 or
                self.max_sim_time <= 0 or self.settle_sim < 0 or
                self.no_candidate_timeout <= 0 or
                not all(math.isfinite(v) for v in
                        (*self.goal_world, *self.spawn_world))):
            raise ValueError('invalid known-goal policy configuration')
        self.observation_config = ObservationConfig(
            path_planner='terrain_astar')
        self.lock = threading.RLock()
        self.nodes = ()
        self.edges = ()
        self.robot_map = None
        self.goal_map = None
        self.map_to_world = None
        self.execution_state = None
        self.goal_reached = False
        self.arrival_sim_time = None
        self.start_sim_time = None
        self.ready_since = None
        self.no_candidate_since = None
        self.pending = None
        self.pending_started = None
        self.pending_sequence = None
        self.last_published = None
        self.steps = 0
        self.failure_count = 0
        self.excluded_ids = set()
        self.last_completed_sequence = 0
        self.finished = False
        self.started_wall = time.time()
        self.target_pub = rospy.Publisher(
            '/terrain_graph/greedy_target', GreedyTarget,
            queue_size=1, latch=True)
        rospy.Subscriber('/terrain_graph/informative_graph', TerrainGraph,
                         self.graph_callback, queue_size=2)
        rospy.Subscriber('/laser_odom_init', Odometry,
                         self.odom_callback, queue_size=20)
        rospy.Subscriber('/terrain_graph/execution_state', String,
                         self.execution_callback, queue_size=10)
        rospy.Subscriber('/terrain_graph/known_goal_result', String,
                         self.goal_result_callback, queue_size=2)
        self.timer = rospy.Timer(rospy.Duration(0.2), self.timer_callback)
        atomic_json(os.path.join(self.output_dir, 'policy_start.json'), {
            'version': 'Known-Goal-Frontier-v0',
            'training': False, 'uses_old_ppo_checkpoint': False,
            'goal_world_xy': self.goal_world,
            'spawn_world_xy': self.spawn_world,
            'goal_radius_m': self.goal_radius,
            'max_subgoal_decisions': self.max_steps,
            'goal_dwell_hold_sim_s': self.goal_dwell_hold.max_wait_sim_s,
            'max_sim_time_s': self.max_sim_time,
            'world_truth_used_for_action_selection': False,
        })

    def graph_callback(self, message):
        with self.lock:
            self.nodes = nodes_from_message(message.nodes)
            self.edges = edges_from_message(message.edges)

    def odom_callback(self, message):
        point = message.pose.pose.position
        quaternion = message.pose.pose.orientation
        with self.lock:
            self.robot_map = (float(point.x), float(point.y))
            if self.map_to_world is None:
                self.map_to_world = MapToWorld.from_pose_pair(
                    (self.spawn_world[0], self.spawn_world[1], 0.),
                    (0., 0., 0., 1.),
                    (point.x, point.y, point.z),
                    (quaternion.x, quaternion.y, quaternion.z, quaternion.w))
                self.goal_map = inverse_project(
                    self.map_to_world, *self.goal_world)
                atomic_json(os.path.join(self.output_dir,
                                         'goal_frame_calibration.json'), {
                    'source': 'configured initial spawn pose and first SLAM odometry',
                    'map_to_world': self.map_to_world.__dict__,
                    'goal_map_xy': self.goal_map,
                    'uses_gazebo_world_ground_truth': False,
                })

    def execution_callback(self, message):
        try:
            state = json.loads(message.data)
        except (ValueError, TypeError):
            return
        with self.lock:
            self.execution_state = state

    def goal_result_callback(self, message):
        try:
            payload = json.loads(message.data)
        except (ValueError, TypeError):
            return
        with self.lock:
            self.goal_reached = bool(payload.get('reached', False))
            self.arrival_sim_time = payload.get('first_arrival_sim_time_s')

    def publish_invalid(self, reason):
        message = GreedyTarget()
        message.header.stamp = rospy.Time.now()
        message.header.frame_id = 'map'
        message.node_id = -1
        message.current_node_id = -1
        message.valid = False
        message.reason = reason
        self.target_pub.publish(message)

    def publish_choice(self, node, path_distance, path_mean_risk,
                       path_max_risk, path_integrated_risk, mode, score):
        message = GreedyTarget()
        message.header.stamp = rospy.Time.now()
        message.header.frame_id = 'map'
        message.node_id = node.node_id
        message.current_node_id = -1
        message.position = Point(node.x, node.y, 0.)
        message.score = score
        message.frontier_utility = node.frontier_utility
        message.terrain_risk = node.terrain_risk
        message.path_distance = path_distance
        message.path_mean_risk = path_mean_risk
        message.path_max_risk = path_max_risk
        message.path_integrated_risk = path_integrated_risk
        message.valid = True
        message.reason = mode
        self.pending = (node.node_id, mode)
        self.pending_started = rospy.Time.now().to_sec()
        self.pending_sequence = int(self.execution_state.get('target_sequence', 0))
        self.last_published = message
        self.target_pub.publish(message)
        with open(os.path.join(self.output_dir, 'goal_decisions.jsonl'), 'a',
                  encoding='utf-8') as stream:
            stream.write(json.dumps({
                'sim_time_s': self.pending_started,
                'decision_index': self.steps + 1,
                'mode': mode, 'node_id': node.node_id,
                'node_map_xy': [node.x, node.y],
                'goal_map_xy': self.goal_map,
                'score': score,
                'path_distance_m': path_distance,
                'path_mean_risk': path_mean_risk,
            }, ensure_ascii=False) + '\n')

    def on_subgoal_finished(self, outcome):
        """子类可在清除 pending 前冻结 PPO transition。"""
        return

    def resolve_unaccepted_subgoal(self):
        """Record rejection as a failed decision before clearing pending."""
        if self.pending is None:
            return
        self.on_subgoal_finished('NOT_ACCEPTED')
        self.steps += 1
        self.failure_count += 1
        self.excluded_ids.add(self.pending[0])
        self.pending = None
        self.last_published = None
        self.publish_invalid('subgoal was not accepted')

    def choose(self):
        if not self.nodes or self.robot_map is None or self.goal_map is None:
            return False
        state = self.execution_state or {}
        completed = set(state.get('completed_target_ids', []))
        excluded = self.excluded_ids | completed
        near = choose_near_goal_node(
            self.nodes, self.edges, self.robot_map, self.goal_map,
            search_radius_m=2.5, excluded_node_ids=excluded)
        if near is not None and near.path.distance >= 0.3:
            self.publish_choice(
                near.node, near.path.distance, near.path.mean_risk,
                near.path.max_risk,
                near.path.mean_risk * near.path.distance,
                'near_goal_graph_path', -near.goal_error_m)
            return True
        try:
            observation = build_observation(
                self.nodes, self.edges, self.robot_map,
                self.observation_config,
                excluded_node_ids=frozenset(excluded))
        except ValueError as error:
            rospy.logwarn_throttle(10, 'known goal observation: %s', error)
            return False
        choice = choose_goal_frontier(
            observation, self.goal_map[0], self.goal_map[1])
        if choice is None:
            return False
        c = choice.candidate
        node = next(node for node in self.nodes if node.node_id == c.node_id)
        self.publish_choice(
            node, c.path_distance, c.path_mean_risk,
            c.path_max_risk, c.path_integrated_risk,
            'goal_guided_frontier', choice.score)
        return True

    def finish(self, reason, error=None):
        if self.finished:
            return
        self.finished = True
        self.publish_invalid('known goal episode finished')
        state = self.execution_state or {}
        atomic_json(os.path.join(self.output_dir, 'episode_summary.json'), {
            'version': 'Known-Goal-Frontier-v0',
            'policy_mode': 'goal_guided_subgoal',
            'goal_world_xy': self.goal_world,
            'goal_map_xy': self.goal_map,
            'success': reason == 'GOAL_REACHED',
            'success_is_known_area_proxy': False,
            'finish_reason': reason,
            'episode_steps': self.steps,
            'failure_count': self.failure_count,
            'path_length_m': state.get('total_travel_distance'),
            'episode_sim_duration_s': (
                rospy.Time.now().to_sec() - self.start_sim_time
                if self.start_sim_time is not None else None),
            'first_arrival_sim_time_s': self.arrival_sim_time,
            'wall_duration_s': time.time() - self.started_wall,
            'error': error,
        })
        rospy.signal_shutdown('known goal episode finished: ' + reason)

    def timer_callback(self, _event):
        with self.lock:
            if self.finished:
                return
            now = rospy.Time.now().to_sec()
            if self.goal_reached:
                self.finish('GOAL_REACHED')
                return
            state = self.execution_state or {}
            if self.pending is not None or state.get('state') != 'WAITING_FOR_VALID_TARGET':
                self.goal_dwell_hold.entered_sim_s = None
            if self.start_sim_time is None:
                if (self.robot_map is None or self.goal_map is None or
                        not self.nodes or
                        state.get('state') != 'WAITING_FOR_VALID_TARGET'):
                    self.ready_since = None
                    return
                if self.ready_since is None:
                    self.ready_since = now
                    return
                if now - self.ready_since < self.settle_sim:
                    return
                self.start_sim_time = now
            if now - self.start_sim_time >= self.max_sim_time:
                self.finish('TIME_LIMIT')
                return
            if self.steps >= self.max_steps:
                self.finish('DECISION_LIMIT')
                return
            if state.get('state') == 'SAFE_STOP':
                self.finish('SAFE_STOP')
                return
            if self.pending is not None:
                sequence = int(state.get('target_sequence', 0))
                if (sequence > self.pending_sequence and
                        state.get('state') in
                        ('REACHED', 'FAILED', 'CANCELLED')):
                    self.on_subgoal_finished(state['state'])
                    self.steps += 1
                    if state['state'] != 'REACHED':
                        self.failure_count += 1
                        self.excluded_ids.add(self.pending[0])
                    self.last_completed_sequence = sequence
                    self.pending = None
                    self.last_published = None
                    self.publish_invalid('waiting for next subgoal')
                    return
                if (sequence == self.pending_sequence and
                        now - self.pending_started >= 15.0):
                    self.resolve_unaccepted_subgoal()
                    return
                if self.last_published is not None:
                    self.last_published.header.stamp = rospy.Time.now()
                    self.target_pub.publish(self.last_published)
                return
            if state.get('state') != 'WAITING_FOR_VALID_TARGET':
                return
            if (self.goal_dwell_hold.max_wait_sim_s > 0 and
                    self.robot_map is not None and self.goal_map is not None):
                distance = math.hypot(
                    self.robot_map[0] - self.goal_map[0],
                    self.robot_map[1] - self.goal_map[1])
                was_outside = self.goal_dwell_hold.entered_sim_s is None
                if self.goal_dwell_hold.update(distance, now):
                    if was_outside:
                        with open(os.path.join(self.output_dir,
                                               'goal_dwell_hold.jsonl'), 'a',
                                  encoding='utf-8') as stream:
                            stream.write(json.dumps({
                                'sim_time_s': now, 'estimated_goal_error_m': distance,
                                'event': 'HOLD_STARTED',
                            }) + '\n')
                    self.no_candidate_since = None
                    self.publish_invalid('waiting for goal dwell confirmation')
                    return
            if self.choose():
                self.no_candidate_since = None
            else:
                if self.no_candidate_since is None:
                    self.no_candidate_since = now
                elif now - self.no_candidate_since >= self.no_candidate_timeout:
                    self.finish('NO_CANDIDATE_TIMEOUT')


if __name__ == '__main__':
    rospy.init_node('terrain_graph_known_goal_policy')
    KnownGoalPolicyNode()
    rospy.spin()
