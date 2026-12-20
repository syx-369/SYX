#!/usr/bin/env python3
"""订阅 LRAE /plane_OccMap，在线重建并发布 terrain-aware graph。"""

import csv
import json
import math
import os
import threading
import time

import rospy
from geometry_msgs.msg import Point
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import ColorRGBA, String
from visualization_msgs.msg import Marker, MarkerArray

from terrain_graph.core import TerrainGrid, build_graph
from terrain_graph.frontier import is_execution_safe
from terrain_graph.msg import TerrainEdge, TerrainGraph, TerrainNode


class TerrainGraphNode:
    def __init__(self):
        self.node_resolution = rospy.get_param('~node_resolution', 2.0)
        self.edge_radius = rospy.get_param('~edge_radius', 4.5)
        self.neighborhood_radius = rospy.get_param('~neighborhood_radius', 0.9)
        self.sample_step = rospy.get_param('~sample_step', 0.15)
        self.update_rate = rospy.get_param('~update_rate', 1.0)
        self.max_execution_unknown_ratio = rospy.get_param('~max_execution_unknown_ratio', 0.3)
        self.mode = rospy.get_param('~graph_mode', os.environ.get('LRAE_GRAPH_MODE', 'grid'))
        self.sampler = None
        if self.mode != 'grid':
            from terrain_graph.sampled_graph import SampledGraph
            self.sampler = SampledGraph(
                mode=self.mode, seed=int(rospy.get_param('~sampling_seed', 7501)),
                minimum=rospy.get_param('~min_spacing', 0.55),
                maximum=rospy.get_param('~max_spacing', 1.25),
                radius=rospy.get_param('~sample_radius', 2.4),
                trials=int(rospy.get_param('~expansion_trials', 14)),
                degree=int(rospy.get_param('~target_degree', 10)),
                step=min(self.sample_step, 0.10), neighborhood=self.neighborhood_radius,
                unknown_limit=self.max_execution_unknown_ratio)
            self.node_resolution = self.sampler.spacing
            rospy.loginfo('Incremental graph mode: %s', self.mode)
        self.metrics_csv = rospy.get_param('~metrics_csv', '')
        self._lock = threading.Lock()
        self._latest = None
        self._latest_header = None
        self._last_map_key = None

        self.kappa = float(os.environ.get('LRAE_DIRECTION_KAPPA', '0'))
        if not math.isfinite(self.kappa) or self.kappa < 0:
            raise ValueError('LRAE_DIRECTION_KAPPA must be a finite nonnegative number')
        self.cloud = None
        if self.kappa:
            from sensor_msgs.msg import PointCloud2
            from terrain_graph.directional_risk import GroundSamples
            self.ground = GroundSamples()
            rospy.loginfo('Directional edges active: kappa=%s', self.kappa)
            path = (os.path.join(os.path.dirname(self.metrics_csv), 'direction_edges.csv')
                    if self.metrics_csv else os.devnull)
            os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
            self.audit = open(path, 'w', newline='')
            rospy.on_shutdown(self.audit.close)
            self.writer = csv.writer(self.audit)
            self.writer.writerow(('stamp','src','dst','pitch','cross','z','mean0','mean','max0','max'))
            self.cloud_sub = rospy.Subscriber('/registered_point_cloud', PointCloud2,
                                              self.on_cloud, queue_size=1, buff_size=2**23)
        self.graph_pub = rospy.Publisher('graph', TerrainGraph, queue_size=1, latch=True)
        self.nodes_pub = rospy.Publisher('nodes', MarkerArray, queue_size=1, latch=True)
        self.edges_pub = rospy.Publisher('edges', MarkerArray, queue_size=1, latch=True)
        self.metrics_pub = rospy.Publisher('metrics', String, queue_size=10)
        self.map_sub = rospy.Subscriber('/plane_OccMap', OccupancyGrid, self.map_callback, queue_size=1)
        self.timer = rospy.Timer(rospy.Duration(1.0 / self.update_rate), self.rebuild)
        self._prepare_metrics_file()

    def _prepare_metrics_file(self):
        if not self.metrics_csv:
            return
        parent = os.path.dirname(self.metrics_csv)
        if parent:
            os.makedirs(parent, exist_ok=True)
        needs_header = not os.path.exists(self.metrics_csv) or os.path.getsize(self.metrics_csv) == 0
        if not needs_header:
            return
        with open(self.metrics_csv, 'a', newline='') as stream:
            csv.writer(stream).writerow([
                'wall_timestamp', 'ros_timestamp', 'map_sequence', 'nodes', 'edges',
                'map_width', 'map_height', 'origin_x', 'origin_y', 'build_time_ms',
                'mean_node_risk', 'mean_edge_risk', 'blocked_edge_count',
                'unknown_edge_ratio_mean',
            ])

    def map_callback(self, message):
        try:
            snapshot = TerrainGrid(
                message.info.origin.position.x, message.info.origin.position.y,
                message.info.resolution, message.info.width, message.info.height,
                message.data,
            )
        except ValueError as error:
            rospy.logerr_throttle(2.0, '拒绝非法 terrain map: %s', error)
            return
        with self._lock:
            self._latest = snapshot
            self._latest_header = message.header

    def on_cloud(self, msg):
        with self._lock:
            self.cloud = msg

    def rebuild(self, _event):
        with self._lock:
            cloud = self.cloud
            grid = self._latest
            header = self._latest_header
        if grid is None:
            rospy.logwarn_throttle(5.0, '等待 /plane_OccMap')
            return
        map_key = (header.seq, header.stamp.to_nsec())
        if map_key == self._last_map_key:
            return
        if self._last_map_key and map_key[1] < self._last_map_key[1]:
            if self.sampler:
                self.sampler.reset()
            if self.kappa:
                self.ground.cells.clear()
                cloud = None
        self._last_map_key = map_key
        start = time.perf_counter()
        if self.sampler:
            graph = self.sampler.build(grid)
        else:
            graph = build_graph(
                grid, self.node_resolution, self.edge_radius,
                self.neighborhood_radius, self.sample_step,
            )
        if self.kappa:
            import numpy as np
            if cloud is not None and cloud.header.frame_id.strip('/') == 'map':
                offsets = {f.name: f.offset for f in cloud.fields}
                dtype = np.dtype(dict(names=list('xyz'), formats=['<f4']*3,
                                      offsets=[offsets[k] for k in 'xyz'], itemsize=cloud.point_step))
                cloud_view = np.ndarray((cloud.height,cloud.width), dtype=dtype, buffer=cloud.data,
                                        strides=(cloud.row_step, cloud.point_step))
                self.ground.add(np.stack([cloud_view[k].ravel() for k in 'xyz'],axis=1))
            graph = self.ground.apply(graph, grid, self.kappa, header.stamp.to_sec(), self.writer)
            self.audit.flush()
        build_ms = (time.perf_counter() - start) * 1000.0
        self.graph_pub.publish(self._to_message(header, graph, build_ms))
        self.nodes_pub.publish(self._node_markers(header, graph))
        self.edges_pub.publish(self._edge_markers(header, graph))
        self._record_metrics(header, grid, graph, build_ms)

    def _to_message(self, header, graph, build_ms):
        output = TerrainGraph()
        output.header = header
        output.node_resolution = self.node_resolution
        output.blocked_edge_count = graph.blocked_edge_count
        output.build_time_ms = build_ms
        for node in graph.nodes:
            message = TerrainNode()
            message.id = node.node_id
            message.position = Point(node.x, node.y, 0.15)
            message.terrain_risk = node.terrain_risk
            message.terrain_known = node.terrain_known
            message.neighborhood_mean_risk = node.neighborhood_mean_risk
            message.neighborhood_max_risk = node.neighborhood_max_risk
            message.unknown_ratio = node.unknown_ratio
            message.frontier_utility = node.frontier_utility
            message.normalized_frontier_utility = 0.0
            message.visited = node.visited
            output.nodes.append(message)
        for edge in graph.edges:
            message = TerrainEdge()
            message.from_id = edge.from_id
            message.to_id = edge.to_id
            message.distance = edge.distance
            message.mean_risk = edge.mean_risk
            message.max_risk = edge.max_risk
            message.unknown_ratio = edge.unknown_ratio
            message.blocked = edge.blocked
            message.execution_safe = is_execution_safe(
                edge.blocked, edge.unknown_ratio, self.max_execution_unknown_ratio)
            output.edges.append(message)
        return output

    @staticmethod
    def _risk_color(risk, alpha=1.0):
        risk = max(0.0, min(1.0, risk))
        return ColorRGBA(risk, 1.0 - risk, 0.1, alpha)

    def _node_markers(self, header, graph):
        clear = Marker(action=Marker.DELETEALL)
        marker = Marker()
        marker.header = header
        marker.ns = 'terrain_nodes'
        marker.id = 0
        marker.type = Marker.SPHERE_LIST
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.35
        marker.scale.y = 0.35
        marker.scale.z = 0.18
        marker.lifetime = rospy.Duration(1.5 / self.update_rate)
        for node in graph.nodes:
            marker.points.append(Point(node.x, node.y, 0.2))
            marker.colors.append(self._risk_color(node.terrain_risk))
        return MarkerArray([clear, marker])

    def _edge_markers(self, header, graph):
        clear = Marker(action=Marker.DELETEALL)
        marker = Marker()
        marker.header = header
        marker.ns = 'terrain_edges'
        marker.id = 0
        marker.type = Marker.LINE_LIST
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.06
        marker.lifetime = rospy.Duration(1.5 / self.update_rate)
        by_id = {node.node_id: node for node in graph.nodes}
        for edge in graph.edges:
            left, right = by_id[edge.from_id], by_id[edge.to_id]
            color = self._risk_color(edge.max_risk, 0.75)
            marker.points.extend([Point(left.x, left.y, 0.1), Point(right.x, right.y, 0.1)])
            marker.colors.extend([color, color])
        return MarkerArray([clear, marker])

    def _record_metrics(self, header, grid, graph, build_ms):
        mean_node = sum(node.terrain_risk for node in graph.nodes) / len(graph.nodes) if graph.nodes else 0.0
        mean_edge = sum(edge.mean_risk for edge in graph.edges) / len(graph.edges) if graph.edges else 0.0
        mean_unknown = sum(edge.unknown_ratio for edge in graph.edges) / len(graph.edges) if graph.edges else 0.0
        values = {
            'wall_timestamp': time.time(), 'ros_timestamp': header.stamp.to_sec(),
            'map_sequence': header.seq, 'nodes': len(graph.nodes), 'edges': len(graph.edges),
            'map_width': grid.width, 'map_height': grid.height,
            'origin_x': grid.origin_x, 'origin_y': grid.origin_y,
            'build_time_ms': build_ms, 'mean_node_risk': mean_node,
            'mean_edge_risk': mean_edge, 'blocked_edge_count': graph.blocked_edge_count,
            'unknown_edge_ratio_mean': mean_unknown,
        }
        self.metrics_pub.publish(String(json.dumps(values, sort_keys=True)))
        if self.metrics_csv:
            with open(self.metrics_csv, 'a', newline='') as stream:
                csv.writer(stream).writerow(values.values())
        rospy.loginfo('terrain graph: %d nodes, %d edges, %d blocked candidates, %.2f ms',
                      len(graph.nodes), len(graph.edges), graph.blocked_edge_count, build_ms)


if __name__ == '__main__':
    rospy.init_node('terrain_graph')
    TerrainGraphNode()
    rospy.spin()
