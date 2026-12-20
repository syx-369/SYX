#!/usr/bin/env python3
"""Greedy target 到原 LRAE localPlanner 的独立目标生命周期管理器。"""

import csv
import json
import math
import os
import threading
import time

import psutil
import rospy
from geometry_msgs.msg import Point, PointStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import ColorRGBA, Int8, String
from std_srvs.srv import Trigger, TriggerResponse
from visualization_msgs.msg import Marker

from terrain_graph.execution_manager import (
    ExecutionConfig, ExecutionEdge, ExecutionManagerCore, ExecutionNode,
    SAFE_STOP, TargetInput,
)
from terrain_graph.msg import GreedyTarget, TerrainGraph


class GreedyExecutionManagerNode:
    def __init__(self):
        self.config = ExecutionConfig(
            enable_execution=rospy.get_param('~enable_execution', False),
            max_robot_node_distance=rospy.get_param(
                '~max_robot_node_distance', 3.0),
            max_target_terrain_risk=rospy.get_param(
                '~max_target_terrain_risk', 0.8),
            waypoint_lookahead_distance=rospy.get_param(
                '~waypoint_lookahead_distance', 3.0),
            goal_tolerance=rospy.get_param('~goal_tolerance', 1.5),
            base_timeout=rospy.get_param('~base_timeout', 20.0),
            timeout_per_meter=rospy.get_param('~timeout_per_meter', 8.0),
            stale_timeout=rospy.get_param('~stale_timeout', 5.0),
            planner_grace_time=rospy.get_param('~planner_grace_time', 5.0),
            planner_failure_timeout=rospy.get_param(
                '~planner_failure_timeout', 5.0),
            graph_revalidation_grace_time=rospy.get_param(
                '~graph_revalidation_grace_time', 2.5),
            target_reassociation_distance=rospy.get_param(
                '~target_reassociation_distance', 2.1),
            terminal_hold_time=rospy.get_param('~terminal_hold_time', 1.0),
            max_target_failures=rospy.get_param('~max_target_failures', 2),
            blacklist_duration=rospy.get_param('~blacklist_duration', 30.0),
            max_odom_jump=rospy.get_param('~max_odom_jump', 2.0),
            path_planner=rospy.get_param(
                '~path_planner', 'distance_dijkstra'),
            terrain_mean_weight=rospy.get_param(
                '~terrain_mean_weight', 2.0),
            terrain_max_weight=rospy.get_param(
                '~terrain_max_weight', 1.0),
            unknown_weight=rospy.get_param('~unknown_weight', 0.5),
            risk_constraint_max_edge_risk=rospy.get_param(
                '~risk_constraint_max_edge_risk', 0.65),
            risk_constraint_max_unknown_ratio=rospy.get_param(
                '~risk_constraint_max_unknown_ratio', 0.5),
            progress_timeout=rospy.get_param('~progress_timeout', 0.0),
            progress_min_distance=rospy.get_param(
                '~progress_min_distance', 0.5),
            progress_grace_time=rospy.get_param(
                '~progress_grace_time', 10.0),
        )
        self.core = ExecutionManagerCore(self.config)
        self.core.start()
        self.goal_cycles_csv = rospy.get_param('~goal_cycles_csv', '')
        self.runtime_csv = rospy.get_param('~runtime_csv', '')
        self._lock = threading.Lock()
        self._known_cells = 0
        self._known_area = 0.0
        self._frontier_cells = 0
        self._frontier_clusters = 0
        self._visited_nodes = 0
        self._last_goal = None
        self._last_cmd_vel = (0.0, 0.0)
        self._counts = {
            'velodyne': 0, 'registered': 0, 'plane': 0,
            'graph': 0, 'greedy': 0, 'planner': 0,
        }
        self._last_counts = dict(self._counts)
        self._last_metric_wall = time.monotonic()
        self._last_metric_ros = rospy.Time.now().to_sec()
        self._processes = {}
        self._prepare_files()

        self.goal_pub = rospy.Publisher(
            '/look_ahead_goal', PointStamped, queue_size=1, latch=True)
        self.stop_pub = rospy.Publisher('/stop', Int8, queue_size=1, latch=True)
        self.state_pub = rospy.Publisher(
            '/terrain_graph/execution_state', String, queue_size=1, latch=True)
        self.metrics_pub = rospy.Publisher(
            '/terrain_graph/closed_loop_metrics', String, queue_size=10)
        self.goal_marker_pub = rospy.Publisher(
            '/terrain_graph/planner_goal_marker', Marker, queue_size=1, latch=True)

        rospy.Subscriber('/terrain_graph/greedy_target', GreedyTarget,
                         self.target_callback, queue_size=5)
        rospy.Subscriber('/terrain_graph/informative_graph', TerrainGraph,
                         self.graph_callback, queue_size=5)
        rospy.Subscriber('/laser_odom_init', Odometry,
                         self.odom_callback, queue_size=20)
        rospy.Subscriber('/plane_OccMap', OccupancyGrid,
                         self.map_callback, queue_size=5)
        rospy.Subscriber('/path', Path, self.path_callback, queue_size=10)
        rospy.Subscriber('/cmd_vel', Twist, self.cmd_vel_callback, queue_size=20)
        rospy.Subscriber('/terrain_graph/informative_metrics', String,
                         self.informative_metrics_callback, queue_size=10)
        rospy.Subscriber('/velodyne_points', PointCloud2,
                         self.velodyne_callback, queue_size=2)
        rospy.Subscriber('/registered_point_cloud', PointCloud2,
                         self.registered_callback, queue_size=2)
        rospy.Service('/terrain_graph/resume_execution', Trigger,
                      self.resume_callback)
        self.timer = rospy.Timer(rospy.Duration(0.1), self.timer_callback)
        self.metrics_timer = rospy.Timer(
            rospy.Duration(1.0), self.metrics_timer_callback)
        rospy.on_shutdown(self.shutdown)
        self.stop_pub.publish(Int8(2))

    @staticmethod
    def _now():
        return rospy.Time.now().to_sec()

    def _prepare_files(self):
        for path in (self.goal_cycles_csv, self.runtime_csv):
            if path and os.path.dirname(path):
                os.makedirs(os.path.dirname(path), exist_ok=True)
        if (self.goal_cycles_csv and
                (not os.path.exists(self.goal_cycles_csv) or
                 os.path.getsize(self.goal_cycles_csv) == 0)):
            with open(self.goal_cycles_csv, 'a', newline='') as stream:
                csv.writer(stream).writerow([
                    'target_sequence', 'target_id', 'selected_time',
                    'accepted_time', 'finished_time', 'target_x', 'target_y',
                    'initial_score', 'initial_frontier_utility',
                    'initial_path_distance', 'initial_path_risk', 'result',
                    'actual_travel_distance', 'execution_duration',
                    'cancel_reason', 'target_reassociation_count',
                    'last_reassociation_distance_m',
                    'best_goal_distance_m', 'goal_progress_age_s',
                ])
        if (self.runtime_csv and
                (not os.path.exists(self.runtime_csv) or
                 os.path.getsize(self.runtime_csv) == 0)):
            with open(self.runtime_csv, 'a', newline='') as stream:
                csv.writer(stream).writerow([
                    'wall_timestamp', 'ros_timestamp', 'state', 'state_reason',
                    'active_target_id', 'target_sequence', 'known_cells',
                    'known_area_m2', 'frontier_cells', 'frontier_clusters',
                    'visited_nodes', 'travelled_distance_m',
                    'velodyne_hz_sim', 'registered_hz_sim', 'plane_hz_sim',
                    'informative_graph_hz_sim', 'greedy_hz_sim',
                    'local_planner_hz_sim', 'gazebo_rtf',
                    'sensor_conversion_cpu', 'fitplane_cpu',
                    'cmd_linear_x', 'cmd_angular_z',
                    'active_graph_target_id', 'graph_validation_issue',
                    'graph_validation_issue_age_s',
                    'target_reassociation_count',
                    'last_reassociation_distance_m',
                    'best_goal_distance_m', 'goal_progress_age_s',
                    'active_target_present',
                    'active_target_nearest_node_id',
                    'active_target_nearest_distance_m',
                    'current_goal_distance_m',
                ])

    def target_callback(self, message):
        now = self._now()
        target = TargetInput(
            target_id=message.node_id, x=message.position.x,
            y=message.position.y, score=message.score,
            frontier_utility=message.frontier_utility,
            terrain_risk=message.terrain_risk,
            path_distance=message.path_distance,
            path_mean_risk=message.path_mean_risk,
            valid=message.valid, received_time=now, reason=message.reason)
        with self._lock:
            self.core.update_target(target, now)
            self._counts['greedy'] += 1

    def graph_callback(self, message):
        now = self._now()
        nodes = tuple(ExecutionNode(
            node.id, node.position.x, node.position.y,
            node.terrain_risk, node.visited) for node in message.nodes)
        edges = tuple(ExecutionEdge(
            edge.from_id, edge.to_id, edge.distance,
            edge.mean_risk, edge.max_risk, edge.execution_safe,
            edge.unknown_ratio)
            for edge in message.edges)
        with self._lock:
            self.core.update_graph(nodes, edges, now)
            self._visited_nodes = sum(node.visited for node in message.nodes)
            self._counts['graph'] += 1

    def odom_callback(self, message):
        now = self._now()
        position = message.pose.pose.position
        with self._lock:
            self.core.update_pose(position.x, position.y, now)

    def map_callback(self, message):
        now = self._now()
        known = sum(value >= 0 for value in message.data)
        with self._lock:
            self.core.update_map(now)
            self._known_cells = known
            self._known_area = known * message.info.resolution ** 2
            self._counts['plane'] += 1

    def path_callback(self, message):
        now = self._now()
        with self._lock:
            self.core.update_planner_path(len(message.poses), now)
            self._counts['planner'] += 1

    def cmd_vel_callback(self, message):
        with self._lock:
            self._last_cmd_vel = (message.linear.x, message.angular.z)

    def informative_metrics_callback(self, message):
        try:
            values = json.loads(message.data)
        except (ValueError, TypeError):
            return
        with self._lock:
            self._frontier_cells = int(values.get('frontier_cells', 0))
            self._frontier_clusters = int(values.get('frontier_clusters', 0))

    def velodyne_callback(self, _message):
        with self._lock:
            self._counts['velodyne'] += 1

    def registered_callback(self, _message):
        with self._lock:
            self._counts['registered'] += 1

    def timer_callback(self, _event):
        now = self._now()
        with self._lock:
            actions = self.core.tick(now)
            state_record = self._state_record(now)
        for action in actions:
            if action.kind == 'SEND_GOAL':
                self._publish_goal(action.waypoint_x, action.waypoint_y, now)
            elif action.kind == 'RELEASE_STOP':
                self.stop_pub.publish(Int8(0))
            elif action.kind == 'STOP':
                self.stop_pub.publish(Int8(2))
            elif action.kind == 'CYCLE_FINISHED' and action.cycle is not None:
                self._append_cycle(action.cycle)
        self.state_pub.publish(String(json.dumps(state_record, sort_keys=True)))

    def _publish_goal(self, x, y, now):
        goal = PointStamped()
        goal.header.stamp = rospy.Time.from_sec(now)
        goal.header.frame_id = 'map'
        goal.point = Point(x, y, 0.0)
        self.goal_pub.publish(goal)
        self._last_goal = (x, y)
        marker = Marker()
        marker.header = goal.header
        marker.ns = 'local_planner_goal'
        marker.id = 0
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        marker.pose.position = Point(x, y, 0.58)
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.65
        marker.scale.y = 0.65
        marker.scale.z = 0.28
        marker.color = ColorRGBA(1.0, 0.75, 0.0, 0.95)
        self.goal_marker_pub.publish(marker)

    def _state_record(self, now):
        active = self.core.active_target
        record = {
            'ros_timestamp': now,
            'state': self.core.state,
            'reason': self.core.state_reason,
            'enable_execution': self.config.enable_execution,
            'active_target_id': active.target_id if active else None,
            'target_sequence': self.core.target_sequence,
            'deadline': self.core.deadline,
            'active_path_node_ids': (
                list(self.core.active_path.node_ids)
                if self.core.active_path else []),
            'planner_goal': self._last_goal,
            'total_travel_distance': self.core.total_travel_distance,
            'failure_counts': dict(self.core.failure_counts),
            'completed_target_ids': sorted(self.core.completed_target_ids),
        }
        record.update(self.core.graph_diagnostics(now))
        return record

    def _append_cycle(self, cycle):
        if not self.goal_cycles_csv:
            return
        with open(self.goal_cycles_csv, 'a', newline='') as stream:
            csv.writer(stream).writerow(cycle.values())

    def _cpu_samples(self):
        matches = {'sensor_conversion': 'slam_sim_output_node',
                   'fitplane': 'Traversibility_mapping'}
        result = {name: 0.0 for name in matches}
        live_pids = set()
        for process in psutil.process_iter(['pid', 'cmdline']):
            try:
                command = ' '.join(process.info['cmdline'] or [])
            except (psutil.NoSuchProcess, psutil.AccessDenied):
                continue
            for name, pattern in matches.items():
                if pattern in command:
                    live_pids.add(process.pid)
                    tracked = self._processes.setdefault(
                        process.pid, psutil.Process(process.pid))
                    try:
                        result[name] += tracked.cpu_percent(None)
                    except (psutil.NoSuchProcess, psutil.AccessDenied):
                        pass
        self._processes = {pid: process for pid, process in self._processes.items()
                           if pid in live_pids}
        return result

    def metrics_timer_callback(self, _event):
        wall_now = time.monotonic()
        ros_now = self._now()
        with self._lock:
            wall_delta = max(1e-9, wall_now - self._last_metric_wall)
            ros_delta = max(1e-9, ros_now - self._last_metric_ros)
            rates = {key: (self._counts[key] - self._last_counts[key]) / ros_delta
                     for key in self._counts}
            self._last_counts = dict(self._counts)
            self._last_metric_wall = wall_now
            self._last_metric_ros = ros_now
            active = self.core.active_target
            values = {
                'wall_timestamp': time.time(),
                'ros_timestamp': ros_now,
                'state': self.core.state,
                'state_reason': self.core.state_reason,
                'active_target_id': active.target_id if active else -1,
                'target_sequence': self.core.target_sequence,
                'known_cells': self._known_cells,
                'known_area_m2': self._known_area,
                'frontier_cells': self._frontier_cells,
                'frontier_clusters': self._frontier_clusters,
                'visited_nodes': self._visited_nodes,
                'travelled_distance_m': self.core.total_travel_distance,
                'velodyne_hz_sim': rates['velodyne'],
                'registered_hz_sim': rates['registered'],
                'plane_hz_sim': rates['plane'],
                'informative_graph_hz_sim': rates['graph'],
                'greedy_hz_sim': rates['greedy'],
                'local_planner_hz_sim': rates['planner'],
                'gazebo_rtf': ros_delta / wall_delta,
                'sensor_conversion_cpu': 0.0,
                'fitplane_cpu': 0.0,
                'cmd_linear_x': self._last_cmd_vel[0],
                'cmd_angular_z': self._last_cmd_vel[1],
            }
            values.update(self.core.graph_diagnostics(ros_now))
        cpu = self._cpu_samples()
        values['sensor_conversion_cpu'] = cpu['sensor_conversion']
        values['fitplane_cpu'] = cpu['fitplane']
        rendered = json.dumps(values, sort_keys=True)
        self.metrics_pub.publish(String(rendered))
        if self.runtime_csv:
            with open(self.runtime_csv, 'a', newline='') as stream:
                csv.writer(stream).writerow(values.values())

    def resume_callback(self, _request):
        with self._lock:
            resumed = self.core.resume_from_safe_stop()
        if resumed:
            self.stop_pub.publish(Int8(2))
            return TriggerResponse(success=True, message='resumed to WAITING')
        return TriggerResponse(success=False, message='not in SAFE_STOP')

    def shutdown(self):
        try:
            self.stop_pub.publish(Int8(2))
        except rospy.ROSException:
            pass


if __name__ == '__main__':
    rospy.init_node('greedy_execution_manager')
    GreedyExecutionManagerNode()
    rospy.spin()
