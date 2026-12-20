#!/usr/bin/env python3
"""为 Terrain Graph 独立增加 Frontier utility、visited 和 execution-safe 标记。"""

import copy
import csv
import json
import math
import os
import threading
import time
from collections import OrderedDict

import rospy
from geometry_msgs.msg import Point
from nav_msgs.msg import OccupancyGrid, Odometry
from std_msgs.msg import ColorRGBA, String
from visualization_msgs.msg import Marker, MarkerArray

from terrain_graph.core import TerrainGrid
from terrain_graph.frontier import (
    SparseTerrainMemory, VisitedTracker, associate_frontier_utilities,
    cluster_frontiers, detect_frontiers, is_execution_safe,
)
from terrain_graph.msg import TerrainGraph


class InformativeGraphNode:
    def __init__(self):
        self.frontier_radius = rospy.get_param('~frontier_radius', 6.0)
        self.visited_radius = rospy.get_param('~visited_radius', 2.1)
        self.use_global_frontier_memory = bool(rospy.get_param(
            '~use_global_frontier_memory', False))
        self.revisit_exclusion_radius = float(rospy.get_param(
            '~revisit_exclusion_radius', 0.0))
        self.trajectory_sample_spacing = float(rospy.get_param(
            '~trajectory_sample_spacing', 0.5))
        self.max_execution_unknown_ratio = rospy.get_param(
            '~max_execution_unknown_ratio', 0.3)
        self.bootstrap_max_execution_unknown_ratio = rospy.get_param(
            '~bootstrap_max_execution_unknown_ratio', 0.4)
        self.bootstrap_max_nodes = rospy.get_param('~bootstrap_max_nodes', 2)
        if not (0.0 <= self.max_execution_unknown_ratio <= 1.0 and
                0.0 <= self.bootstrap_max_execution_unknown_ratio <= 1.0):
            raise ValueError('execution unknown-ratio limits must be in [0, 1]')
        if self.bootstrap_max_nodes < 1:
            raise ValueError('bootstrap_max_nodes must be >= 1')
        if (self.revisit_exclusion_radius < 0.0 or
                self.trajectory_sample_spacing < 0.0):
            raise ValueError('trajectory memory parameters must be non-negative')
        self._bootstrap_completed = False
        self.metrics_csv = rospy.get_param('~metrics_csv', '')
        self._lock = threading.Lock()
        self._grids = OrderedDict()
        self._robot_position = None
        self._visited = VisitedTracker()
        self._global_memory = SparseTerrainMemory()
        self._prepare_metrics_file()

        self.graph_pub = rospy.Publisher(
            'informative_graph', TerrainGraph, queue_size=1, latch=True)
        self.frontier_pub = rospy.Publisher(
            'frontiers', MarkerArray, queue_size=1, latch=True)
        self.cluster_pub = rospy.Publisher(
            'frontier_clusters', MarkerArray, queue_size=1, latch=True)
        self.cluster_data_pub = rospy.Publisher(
            'frontier_cluster_data', String, queue_size=1, latch=True)
        self.node_pub = rospy.Publisher(
            'informative_nodes', MarkerArray, queue_size=1, latch=True)
        self.visited_pub = rospy.Publisher(
            'visited_nodes', MarkerArray, queue_size=1, latch=True)
        self.robot_pub = rospy.Publisher(
            'robot_position', Marker, queue_size=1, latch=True)
        self.safe_edge_pub = rospy.Publisher(
            'execution_edges', MarkerArray, queue_size=1, latch=True)
        self.global_map_pub = rospy.Publisher(
            'global_known_map', OccupancyGrid, queue_size=1, latch=True)
        self.metrics_pub = rospy.Publisher(
            'informative_metrics', String, queue_size=10)

        self.map_sub = rospy.Subscriber(
            '/plane_OccMap', OccupancyGrid, self.map_callback, queue_size=10)
        self.pose_sub = rospy.Subscriber(
            '/laser_odom_init', Odometry, self.pose_callback, queue_size=10)
        self.graph_sub = rospy.Subscriber(
            '/terrain_graph/graph', TerrainGraph, self.graph_callback, queue_size=2)

    @staticmethod
    def _key(header):
        # Header.seq 会被每一级 ROS publisher 重写；stamp 才能跨 topic 对齐同一帧地图。
        return header.stamp.to_nsec()

    def _prepare_metrics_file(self):
        if not self.metrics_csv:
            return
        parent = os.path.dirname(self.metrics_csv)
        if parent:
            os.makedirs(parent, exist_ok=True)
        if os.path.exists(self.metrics_csv) and os.path.getsize(self.metrics_csv) > 0:
            return
        with open(self.metrics_csv, 'a', newline='') as stream:
            csv.writer(stream).writerow([
                'wall_timestamp', 'ros_timestamp', 'map_sequence', 'nodes', 'edges',
                'frontier_cells', 'frontier_clusters', 'visited_nodes',
                'mean_raw_frontier_utility', 'max_raw_frontier_utility',
                'mean_normalized_frontier_utility', 'max_normalized_frontier_utility',
                'execution_safe_edges', 'execution_unsafe_edges',
                'informative_graph_build_time_ms', 'map_exact_match',
                'bootstrap_safety_active', 'execution_unknown_ratio_limit',
                'trajectory_positions', 'global_memory_enabled',
                'global_known_cells', 'global_known_area_m2',
            ])

    def map_callback(self, message):
        try:
            grid = TerrainGrid(
                message.info.origin.position.x, message.info.origin.position.y,
                message.info.resolution, message.info.width, message.info.height,
                message.data)
        except ValueError as error:
            rospy.logerr_throttle(2.0, '拒绝非法 frontier terrain map: %s', error)
            return
        with self._lock:
            self._grids[self._key(message.header)] = grid
            while len(self._grids) > 30:
                self._grids.popitem(last=False)
            if self.use_global_frontier_memory:
                self._global_memory.update(grid)

    def pose_callback(self, message):
        with self._lock:
            self._robot_position = (
                message.pose.pose.position.x, message.pose.pose.position.y)
            if self.revisit_exclusion_radius > 0.0:
                self._visited.record_position(
                    self._robot_position[0], self._robot_position[1],
                    self.trajectory_sample_spacing)

    def graph_callback(self, graph_message):
        start = time.perf_counter()
        with self._lock:
            graph_key = self._key(graph_message.header)
            grid = self._grids.get(graph_key)
            exact_match = grid is not None
            if grid is None and self._grids:
                grid = next(reversed(self._grids.values()))
            robot_position = self._robot_position
            global_grid = (self._global_memory.to_grid()
                           if self.use_global_frontier_memory else None)
            global_known_cells = self._global_memory.known_cell_count
            global_known_area = self._global_memory.known_area_m2
        if grid is None:
            rospy.logwarn_throttle(5.0, 'informative graph 等待 /plane_OccMap')
            return
        if not exact_match:
            rospy.logwarn_throttle(5.0, '未找到 graph header 对应地图，使用最新快照')

        frontier_grid = global_grid if global_grid is not None else grid
        frontiers = detect_frontiers(frontier_grid)
        clusters = cluster_frontiers(frontiers, frontier_grid.resolution)
        utilities = associate_frontier_utilities(
            graph_message.nodes, frontiers, self.frontier_radius)
        bootstrap_active = (
            not self._bootstrap_completed and
            len(graph_message.nodes) <= self.bootstrap_max_nodes)
        with self._lock:
            if robot_position is not None:
                self._visited.update(
                    graph_message.nodes, robot_position[0], robot_position[1],
                    self.visited_radius)
            if not bootstrap_active and self.revisit_exclusion_radius > 0.0:
                self._visited.mark_trajectory_neighborhood(
                    graph_message.nodes, self.revisit_exclusion_radius)
            visited_ids = self._visited.visited_ids
            trajectory_positions = self._visited.position_count

        output = copy.deepcopy(graph_message)
        for node in output.nodes:
            utility = utilities[node.id]
            node.frontier_utility = float(utility.raw_count)
            node.normalized_frontier_utility = utility.normalized
            node.visited = node.id in visited_ids
        visited_count = sum(node.visited for node in output.nodes)
        if len(output.nodes) > self.bootstrap_max_nodes or visited_count > 1:
            self._bootstrap_completed = True
        unknown_ratio_limit = (
            max(self.max_execution_unknown_ratio,
                self.bootstrap_max_execution_unknown_ratio)
            if bootstrap_active else self.max_execution_unknown_ratio)
        for edge in output.edges:
            edge.execution_safe = is_execution_safe(
                edge.blocked, edge.unknown_ratio,
                unknown_ratio_limit)

        build_ms = (time.perf_counter() - start) * 1000.0
        self.graph_pub.publish(output)
        self.frontier_pub.publish(self._frontier_markers(
            output.header, frontiers, frontier_grid.resolution))
        self.cluster_pub.publish(self._cluster_markers(output.header, clusters))
        self.cluster_data_pub.publish(String(json.dumps({
            'map_sequence': output.header.seq,
            'clusters': [self._cluster_dict(cluster) for cluster in clusters],
        }, sort_keys=True)))
        self.node_pub.publish(self._node_markers(output))
        self.visited_pub.publish(self._visited_markers(output))
        self.safe_edge_pub.publish(self._edge_markers(output))
        if global_grid is not None:
            self.global_map_pub.publish(
                self._occupancy_message(output.header, global_grid))
        if robot_position is not None:
            self.robot_pub.publish(self._robot_marker(output.header, *robot_position))
        self._record_metrics(
            output, frontiers, clusters, build_ms, exact_match,
            bootstrap_active, unknown_ratio_limit, trajectory_positions,
            global_known_cells, global_known_area)

    @staticmethod
    def _occupancy_message(header, grid):
        message = OccupancyGrid()
        message.header = header
        message.info.resolution = grid.resolution
        message.info.width = grid.width
        message.info.height = grid.height
        message.info.origin.position.x = grid.origin_x
        message.info.origin.position.y = grid.origin_y
        message.info.origin.orientation.w = 1.0
        message.data = list(grid.data)
        return message

    @staticmethod
    def _cluster_dict(cluster):
        return {
            'cluster_id': cluster.cluster_id,
            'centroid_x': cluster.centroid_x,
            'centroid_y': cluster.centroid_y,
            'number_of_cells': cluster.number_of_cells,
            'physical_size': cluster.physical_size,
            'mean_terrain_risk': cluster.mean_terrain_risk,
            'max_terrain_risk': cluster.max_terrain_risk,
            'unknown_neighborhood_ratio': cluster.unknown_neighborhood_ratio,
        }

    @staticmethod
    def _clear():
        return Marker(action=Marker.DELETEALL)

    @staticmethod
    def _risk_color(risk, alpha=1.0):
        risk = max(0.0, min(1.0, risk))
        return ColorRGBA(risk, 1.0 - risk, 0.08, alpha)

    def _frontier_markers(self, header, frontiers, resolution):
        marker = Marker()
        marker.header = header
        marker.ns = 'frontier_cells'
        marker.id = 0
        marker.type = Marker.POINTS
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.scale.x = max(0.08, resolution * 0.55)
        marker.scale.y = marker.scale.x
        marker.color = ColorRGBA(0.95, 0.1, 0.95, 0.95)
        marker.points = [Point(cell.x, cell.y, 0.32) for cell in frontiers]
        return MarkerArray([self._clear(), marker])

    def _cluster_markers(self, header, clusters):
        markers = [self._clear()]
        for cluster in clusters:
            marker = Marker()
            marker.header = header
            marker.ns = 'frontier_clusters'
            marker.id = cluster.cluster_id
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD
            marker.pose.position = Point(cluster.centroid_x, cluster.centroid_y, 0.42)
            marker.pose.orientation.w = 1.0
            diameter = min(1.2, 0.25 + 0.05 * math.sqrt(cluster.number_of_cells))
            marker.scale.x = diameter
            marker.scale.y = diameter
            marker.scale.z = 0.12
            marker.color = ColorRGBA(1.0, 0.8, 0.05, 0.9)
            markers.append(marker)
        return MarkerArray(markers)

    def _node_markers(self, graph):
        markers = [self._clear()]
        for node in graph.nodes:
            marker = Marker()
            marker.header = graph.header
            marker.ns = 'informative_nodes'
            marker.id = node.id
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD
            marker.pose.position = Point(node.position.x, node.position.y, 0.18)
            marker.pose.orientation.w = 1.0
            diameter = 0.28 + 0.62 * node.normalized_frontier_utility
            marker.scale.x = diameter
            marker.scale.y = diameter
            marker.scale.z = 0.16
            marker.color = self._risk_color(node.terrain_risk)
            markers.append(marker)
        return MarkerArray(markers)

    def _visited_markers(self, graph):
        markers = [self._clear()]
        next_id = 0
        for node in graph.nodes:
            if not node.visited:
                continue
            marker = Marker()
            marker.header = graph.header
            marker.ns = 'visited_nodes'
            marker.id = next_id
            next_id += 1
            marker.type = Marker.LINE_STRIP
            marker.action = Marker.ADD
            marker.pose.orientation.w = 1.0
            marker.scale.x = 0.08
            marker.color = ColorRGBA(0.1, 0.55, 1.0, 1.0)
            radius = 0.52
            marker.points = [Point(
                node.position.x + radius * math.cos(2.0 * math.pi * step / 24),
                node.position.y + radius * math.sin(2.0 * math.pi * step / 24),
                0.31) for step in range(25)]
            markers.append(marker)
        return MarkerArray(markers)

    def _edge_markers(self, graph):
        safe = Marker()
        unsafe = Marker()
        for marker, namespace, marker_id, color in (
                (safe, 'execution_safe_edges', 0, ColorRGBA(0.1, 0.9, 0.25, 0.7)),
                (unsafe, 'exploration_only_edges', 1, ColorRGBA(1.0, 0.45, 0.05, 0.75))):
            marker.header = graph.header
            marker.ns = namespace
            marker.id = marker_id
            marker.type = Marker.LINE_LIST
            marker.action = Marker.ADD
            marker.pose.orientation.w = 1.0
            marker.scale.x = 0.055
            marker.color = color
        by_id = {node.id: node for node in graph.nodes}
        for edge in graph.edges:
            marker = safe if edge.execution_safe else unsafe
            left = by_id[edge.from_id].position
            right = by_id[edge.to_id].position
            marker.points.extend([
                Point(left.x, left.y, 0.08), Point(right.x, right.y, 0.08)])
        return MarkerArray([self._clear(), safe, unsafe])

    @staticmethod
    def _robot_marker(header, x, y):
        marker = Marker()
        marker.header = header
        marker.ns = 'robot_position'
        marker.id = 0
        marker.type = Marker.CYLINDER
        marker.action = Marker.ADD
        marker.pose.position = Point(x, y, 0.4)
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.55
        marker.scale.y = 0.55
        marker.scale.z = 0.35
        marker.color = ColorRGBA(0.15, 0.45, 1.0, 1.0)
        return marker

    def _record_metrics(self, graph, frontiers, clusters, build_ms, exact_match,
                        bootstrap_active, unknown_ratio_limit,
                        trajectory_positions, global_known_cells,
                        global_known_area):
        raw_utilities = [node.frontier_utility for node in graph.nodes]
        normalized = [node.normalized_frontier_utility for node in graph.nodes]
        safe_edges = sum(1 for edge in graph.edges if edge.execution_safe)
        values = {
            'wall_timestamp': time.time(),
            'ros_timestamp': graph.header.stamp.to_sec(),
            'map_sequence': graph.header.seq,
            'nodes': len(graph.nodes),
            'edges': len(graph.edges),
            'frontier_cells': len(frontiers),
            'frontier_clusters': len(clusters),
            'visited_nodes': sum(1 for node in graph.nodes if node.visited),
            'mean_raw_frontier_utility': (
                sum(raw_utilities) / len(raw_utilities) if raw_utilities else 0.0),
            'max_raw_frontier_utility': max(raw_utilities, default=0.0),
            'mean_normalized_frontier_utility': (
                sum(normalized) / len(normalized) if normalized else 0.0),
            'max_normalized_frontier_utility': max(normalized, default=0.0),
            'execution_safe_edges': safe_edges,
            'execution_unsafe_edges': len(graph.edges) - safe_edges,
            'informative_graph_build_time_ms': build_ms,
            'map_exact_match': exact_match,
            'bootstrap_safety_active': bootstrap_active,
            'execution_unknown_ratio_limit': unknown_ratio_limit,
            'trajectory_positions': trajectory_positions,
            'global_memory_enabled': self.use_global_frontier_memory,
            'global_known_cells': global_known_cells,
            'global_known_area_m2': global_known_area,
        }
        rendered = json.dumps(values, sort_keys=True)
        self.metrics_pub.publish(String(rendered))
        if self.metrics_csv:
            with open(self.metrics_csv, 'a', newline='') as stream:
                csv.writer(stream).writerow(values.values())
        rospy.loginfo(
            'informative graph: %d frontiers, %d clusters, %d visited, %.2f ms',
            len(frontiers), len(clusters), values['visited_nodes'], build_ms)


if __name__ == '__main__':
    rospy.init_node('informative_graph')
    InformativeGraphNode()
    rospy.spin()
