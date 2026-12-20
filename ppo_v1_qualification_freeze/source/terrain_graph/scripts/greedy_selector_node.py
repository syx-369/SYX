#!/usr/bin/env python3
"""只发布目标与图最短路径，不向机器人发送任何运动命令。"""

import csv
import json
import os
import threading
import time

import rospy
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from std_msgs.msg import ColorRGBA, Header, String
from visualization_msgs.msg import Marker

from terrain_graph.greedy_selector import (
    SelectorConfig, SelectorEdge, SelectorNode, select_greedy_target,
)
from terrain_graph.msg import GreedyTarget, TerrainGraph


class GreedySelectorNode:
    def __init__(self):
        self.config = SelectorConfig(
            max_robot_node_distance=rospy.get_param(
                '~max_robot_node_distance', 3.0),
            min_frontier_utility=rospy.get_param(
                '~min_frontier_utility', 0.1),
            max_target_terrain_risk=rospy.get_param(
                '~max_target_terrain_risk', 0.8),
            w_info=rospy.get_param('~w_info', 1.0),
            w_dist=rospy.get_param('~w_dist', 0.3),
            w_risk=rospy.get_param('~w_risk', 0.5),
            target_switch_margin=rospy.get_param(
                '~target_switch_margin', 0.1),
            tie_epsilon=rospy.get_param('~tie_epsilon', 1e-9),
        )
        self.config.validate()
        self.metrics_csv = rospy.get_param('~metrics_csv', '')
        self.ranking_jsonl = rospy.get_param('~ranking_jsonl', '')
        self._lock = threading.Lock()
        self._robot_position = None
        self._current_target_id = None
        self._target_switch_count = 0
        self._received_graph = False
        self._prepare_outputs()

        self.target_pub = rospy.Publisher(
            'greedy_target', GreedyTarget, queue_size=1, latch=True)
        self.target_marker_pub = rospy.Publisher(
            'greedy_target_marker', Marker, queue_size=1, latch=True)
        self.current_marker_pub = rospy.Publisher(
            'greedy_current_node', Marker, queue_size=1, latch=True)
        self.path_pub = rospy.Publisher(
            'greedy_path', Marker, queue_size=1, latch=True)
        self.ranking_pub = rospy.Publisher(
            'greedy_ranking', String, queue_size=1, latch=True)
        self.metrics_pub = rospy.Publisher(
            'greedy_metrics', String, queue_size=10)

        self.pose_sub = rospy.Subscriber(
            '/laser_odom_init', Odometry, self.pose_callback, queue_size=10)
        self.graph_sub = rospy.Subscriber(
            '/terrain_graph/informative_graph', TerrainGraph,
            self.graph_callback, queue_size=2)
        self.no_graph_timer = rospy.Timer(
            rospy.Duration(1.0), self.no_graph_timer_callback)

    def _prepare_outputs(self):
        for path in (self.metrics_csv, self.ranking_jsonl):
            parent = os.path.dirname(path)
            if path and parent:
                os.makedirs(parent, exist_ok=True)
        if (self.metrics_csv and
                (not os.path.exists(self.metrics_csv) or
                 os.path.getsize(self.metrics_csv) == 0)):
            with open(self.metrics_csv, 'a', newline='') as stream:
                csv.writer(stream).writerow([
                    'wall_timestamp', 'ros_timestamp', 'map_sequence',
                    'nodes', 'edges', 'execution_safe_edges',
                    'eligible_candidate_count', 'reachable_candidate_count',
                    'dijkstra_runtime_ms', 'score_runtime_ms',
                    'total_decision_runtime_ms', 'selected_target_id',
                    'frontier_only_target_id', 'distance_aware_target_id',
                    'terrain_aware_best_id', 'selected_score',
                    'kept_by_hysteresis', 'target_switched',
                    'target_switch_count', 'valid', 'reason',
                ])

    def pose_callback(self, message):
        with self._lock:
            self._robot_position = (
                message.pose.pose.position.x, message.pose.pose.position.y)

    @staticmethod
    def _convert_nodes(graph):
        return tuple(SelectorNode(
            node_id=node.id, x=node.position.x, y=node.position.y,
            terrain_risk=node.terrain_risk,
            frontier_utility=node.normalized_frontier_utility,
            visited=node.visited) for node in graph.nodes)

    @staticmethod
    def _convert_edges(graph):
        return tuple(SelectorEdge(
            from_id=edge.from_id, to_id=edge.to_id,
            distance=edge.distance, mean_risk=edge.mean_risk,
            max_risk=edge.max_risk,
            execution_safe=edge.execution_safe) for edge in graph.edges)

    def graph_callback(self, graph):
        with self._lock:
            self._received_graph = True
            robot_position = self._robot_position
            previous_target_id = self._current_target_id
        result = select_greedy_target(
            self._convert_nodes(graph), self._convert_edges(graph),
            robot_position, self.config, previous_target_id)

        with self._lock:
            if result.valid:
                if result.target_switched:
                    self._target_switch_count += 1
                self._current_target_id = result.selected_target_id
            else:
                self._current_target_id = None
            switch_count = self._target_switch_count

        self.target_pub.publish(self._target_message(graph, result))
        self.target_marker_pub.publish(self._target_marker(graph, result))
        self.current_marker_pub.publish(self._current_marker(graph, result))
        self.path_pub.publish(self._path_marker(graph, result))
        ranking = self._ranking_record(graph, result, switch_count)
        rendered = json.dumps(ranking, sort_keys=True)
        self.ranking_pub.publish(String(rendered))
        if self.ranking_jsonl:
            with open(self.ranking_jsonl, 'a') as stream:
                stream.write(rendered + '\n')
        metrics = self._metrics_record(graph, result, switch_count)
        self.metrics_pub.publish(String(json.dumps(metrics, sort_keys=True)))
        self._append_metrics(metrics)
        rospy.loginfo(
            'greedy selector: valid=%s current=%s target=%s candidates=%d '
            'reason="%s" total=%.3f ms', result.valid,
            result.current_node_id, result.selected_target_id,
            result.reachable_candidate_count, result.reason,
            result.total_runtime_ms)

    def no_graph_timer_callback(self, _event):
        """即使从未收到 Graph，也显式发布 invalid，而不是静默等待。"""
        with self._lock:
            if self._received_graph:
                return
        header = Header(stamp=rospy.Time.now(), frame_id='map')
        target = GreedyTarget()
        target.header = header
        target.node_id = -1
        target.current_node_id = -1
        target.valid = False
        target.reason = 'no graph'
        self.target_pub.publish(target)
        self.target_marker_pub.publish(
            self._delete_marker(header, 'greedy_target'))
        self.current_marker_pub.publish(
            self._delete_marker(header, 'greedy_current_node'))
        self.path_pub.publish(
            self._delete_marker(header, 'greedy_shortest_path'))
        record = {
            'wall_timestamp': time.time(),
            'ros_timestamp': header.stamp.to_sec(),
            'map_sequence': 0,
            'valid': False,
            'reason': 'no graph',
            'current_node_id': None,
            'selected_target_id': None,
            'candidates': [],
        }
        rendered = json.dumps(record, sort_keys=True)
        self.ranking_pub.publish(String(rendered))
        if self.ranking_jsonl:
            with open(self.ranking_jsonl, 'a') as stream:
                stream.write(rendered + '\n')
        metrics = {
            'wall_timestamp': record['wall_timestamp'],
            'ros_timestamp': record['ros_timestamp'],
            'map_sequence': 0,
            'nodes': 0,
            'edges': 0,
            'execution_safe_edges': 0,
            'eligible_candidate_count': 0,
            'reachable_candidate_count': 0,
            'dijkstra_runtime_ms': 0.0,
            'score_runtime_ms': 0.0,
            'total_decision_runtime_ms': 0.0,
            'selected_target_id': -1,
            'frontier_only_target_id': -1,
            'distance_aware_target_id': -1,
            'terrain_aware_best_id': -1,
            'selected_score': 0.0,
            'kept_by_hysteresis': False,
            'target_switched': False,
            'target_switch_count': self._target_switch_count,
            'valid': False,
            'reason': 'no graph',
        }
        self.metrics_pub.publish(String(json.dumps(metrics, sort_keys=True)))
        self._append_metrics(metrics)

    @staticmethod
    def _target_message(graph, result):
        message = GreedyTarget()
        message.header = graph.header
        message.node_id = result.selected_target_id if result.valid else -1
        message.current_node_id = (
            result.current_node_id if result.current_node_id is not None else -1)
        message.valid = result.valid
        message.target_switched = result.target_switched
        message.reason = result.reason
        if result.selected is not None:
            selected = result.selected
            message.position = Point(selected.x, selected.y, 0.0)
            message.score = selected.score
            message.frontier_utility = selected.frontier_utility
            message.terrain_risk = selected.terrain_risk
            message.path_distance = selected.path_distance
            message.path_mean_risk = selected.path_mean_risk
            message.path_max_risk = selected.path_max_risk
            message.path_integrated_risk = selected.path_integrated_risk
        return message

    @staticmethod
    def _delete_marker(header, namespace, marker_id=0):
        marker = Marker()
        marker.header = header
        marker.ns = namespace
        marker.id = marker_id
        marker.action = Marker.DELETE
        return marker

    def _target_marker(self, graph, result):
        if not result.valid:
            return self._delete_marker(graph.header, 'greedy_target')
        marker = Marker()
        marker.header = graph.header
        marker.ns = 'greedy_target'
        marker.id = 0
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        marker.pose.position = Point(result.selected.x, result.selected.y, 0.65)
        marker.pose.orientation.w = 1.0
        marker.scale.x = 1.15
        marker.scale.y = 1.15
        marker.scale.z = 0.45
        marker.color = ColorRGBA(1.0, 0.05, 0.05, 0.95)
        return marker

    def _current_marker(self, graph, result):
        by_id = {node.id: node for node in graph.nodes}
        node = by_id.get(result.current_node_id)
        if node is None:
            return self._delete_marker(graph.header, 'greedy_current_node')
        marker = Marker()
        marker.header = graph.header
        marker.ns = 'greedy_current_node'
        marker.id = 0
        marker.type = Marker.CYLINDER
        marker.action = Marker.ADD
        marker.pose.position = Point(node.position.x, node.position.y, 0.52)
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.8
        marker.scale.y = 0.8
        marker.scale.z = 0.22
        marker.color = ColorRGBA(0.05, 0.75, 1.0, 0.95)
        return marker

    def _path_marker(self, graph, result):
        if not result.valid:
            return self._delete_marker(graph.header, 'greedy_shortest_path')
        by_id = {node.id: node for node in graph.nodes}
        marker = Marker()
        marker.header = graph.header
        marker.ns = 'greedy_shortest_path'
        marker.id = 0
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.16
        marker.color = ColorRGBA(1.0, 0.1, 0.1, 0.95)
        marker.points = [Point(
            by_id[node_id].position.x, by_id[node_id].position.y, 0.48)
            for node_id in result.selected.path_node_ids if node_id in by_id]
        return marker

    @staticmethod
    def _candidate_dict(candidate):
        return {
            'rank': candidate.rank,
            'node_id': candidate.node_id,
            'x': candidate.x,
            'y': candidate.y,
            'frontier_utility': candidate.frontier_utility,
            'terrain_risk': candidate.terrain_risk,
            'path_distance': candidate.path_distance,
            'normalized_distance': candidate.normalized_distance,
            'path_mean_risk': candidate.path_mean_risk,
            'path_max_risk': candidate.path_max_risk,
            'path_integrated_risk': candidate.path_integrated_risk,
            'score': candidate.score,
            'path_node_ids': list(candidate.path_node_ids),
        }

    def _ranking_record(self, graph, result, switch_count):
        return {
            'wall_timestamp': time.time(),
            'ros_timestamp': graph.header.stamp.to_sec(),
            'map_sequence': graph.header.seq,
            'valid': result.valid,
            'reason': result.reason,
            'current_node_id': result.current_node_id,
            'current_node_distance': result.current_node_distance,
            'selected_target_id': result.selected_target_id,
            'selected_rank': result.selected.rank if result.selected else None,
            'frontier_only_target_id': result.frontier_only_target_id,
            'distance_aware_target_id': result.distance_aware_target_id,
            'terrain_aware_best_id': result.terrain_aware_best_id,
            'kept_by_hysteresis': result.kept_by_hysteresis,
            'target_switched': result.target_switched,
            'target_switch_count': switch_count,
            'weights': {
                'w_info': self.config.w_info,
                'w_dist': self.config.w_dist,
                'w_risk': self.config.w_risk,
            },
            'candidates': [self._candidate_dict(candidate)
                           for candidate in result.candidates],
        }

    @staticmethod
    def _metrics_record(graph, result, switch_count):
        return {
            'wall_timestamp': time.time(),
            'ros_timestamp': graph.header.stamp.to_sec(),
            'map_sequence': graph.header.seq,
            'nodes': len(graph.nodes),
            'edges': len(graph.edges),
            'execution_safe_edges': result.safe_edge_count,
            'eligible_candidate_count': result.eligible_candidate_count,
            'reachable_candidate_count': result.reachable_candidate_count,
            'dijkstra_runtime_ms': result.dijkstra_runtime_ms,
            'score_runtime_ms': result.score_runtime_ms,
            'total_decision_runtime_ms': result.total_runtime_ms,
            'selected_target_id': (
                result.selected_target_id if result.selected_target_id is not None else -1),
            'frontier_only_target_id': (
                result.frontier_only_target_id
                if result.frontier_only_target_id is not None else -1),
            'distance_aware_target_id': (
                result.distance_aware_target_id
                if result.distance_aware_target_id is not None else -1),
            'terrain_aware_best_id': (
                result.terrain_aware_best_id
                if result.terrain_aware_best_id is not None else -1),
            'selected_score': result.selected.score if result.selected else 0.0,
            'kept_by_hysteresis': result.kept_by_hysteresis,
            'target_switched': result.target_switched,
            'target_switch_count': switch_count,
            'valid': result.valid,
            'reason': result.reason,
        }

    def _append_metrics(self, metrics):
        if not self.metrics_csv:
            return
        with open(self.metrics_csv, 'a', newline='') as stream:
            csv.writer(stream).writerow(metrics.values())


if __name__ == '__main__':
    rospy.init_node('greedy_selector')
    GreedySelectorNode()
    rospy.spin()
