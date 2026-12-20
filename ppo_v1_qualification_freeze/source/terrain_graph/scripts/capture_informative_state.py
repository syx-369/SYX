#!/usr/bin/env python3
"""捕获一帧 header 对齐的信息图，用于静态/动态可复核验证。"""

import argparse
import json
import threading
import time
from collections import OrderedDict
from pathlib import Path

import rospy
from nav_msgs.msg import OccupancyGrid, Odometry
from visualization_msgs.msg import Marker, MarkerArray

from terrain_graph.core import TerrainGrid
from terrain_graph.frontier import (
    associate_frontier_utilities, cluster_frontiers, detect_frontiers,
    is_execution_safe,
)
from terrain_graph.msg import TerrainGraph


def node_dict(node):
    return {
        'id': node.id,
        'x': node.position.x,
        'y': node.position.y,
        'terrain_risk': node.terrain_risk,
        'terrain_unknown_ratio': node.unknown_ratio,
        'raw_frontier_utility': node.frontier_utility,
        'normalized_frontier_utility': node.normalized_frontier_utility,
        'visited': node.visited,
    }


def choose_cases(nodes):
    if not nodes:
        return {'A_good_high': None, 'B_bad_high': None,
                'C_good_low': None, 'D_visited': None}
    positive = [node for node in nodes if node.normalized_frontier_utility > 0.0]
    high = [node for node in positive if node.normalized_frontier_utility >= 0.5]
    if not high:
        maximum = max(node.normalized_frontier_utility for node in nodes)
        high = [node for node in nodes if node.normalized_frontier_utility == maximum]
    low = [node for node in nodes if node.normalized_frontier_utility <= 0.25]
    if not low:
        minimum = min(node.normalized_frontier_utility for node in nodes)
        low = [node for node in nodes if node.normalized_frontier_utility == minimum]
    visited = [node for node in nodes if node.visited]
    return {
        'A_good_high': node_dict(min(
            high, key=lambda node: (node.terrain_risk, -node.normalized_frontier_utility))),
        'B_bad_high': node_dict(max(
            high, key=lambda node: (node.terrain_risk, node.normalized_frontier_utility))),
        'C_good_low': node_dict(min(
            low, key=lambda node: (node.terrain_risk, node.normalized_frontier_utility))),
        'D_visited': node_dict(min(
            visited, key=lambda node: node.id)) if visited else None,
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', required=True)
    parser.add_argument('--frontier-radius', type=float, default=6.0)
    parser.add_argument('--execution-threshold', type=float, default=0.3)
    parser.add_argument('--timeout', type=float, default=60.0)
    args = parser.parse_args()

    rospy.init_node('capture_informative_state', anonymous=True)
    lock = threading.Lock()
    maps = OrderedDict()
    graphs = OrderedDict()
    latest_pose = None

    def key(header):
        # Header.seq 在 /plane_OccMap → graph → informative_graph 间会被 publisher 重编号。
        return header.stamp.to_nsec()

    def map_callback(message):
        try:
            grid = TerrainGrid(
                message.info.origin.position.x, message.info.origin.position.y,
                message.info.resolution, message.info.width, message.info.height,
                message.data)
        except ValueError:
            return
        with lock:
            maps[key(message.header)] = grid
            while len(maps) > 50:
                maps.popitem(last=False)

    def graph_callback(message):
        with lock:
            graphs[key(message.header)] = message
            while len(graphs) > 10:
                graphs.popitem(last=False)

    def pose_callback(message):
        nonlocal latest_pose
        with lock:
            latest_pose = [message.pose.pose.position.x, message.pose.pose.position.y]

    rospy.Subscriber('/plane_OccMap', OccupancyGrid, map_callback, queue_size=20)
    rospy.Subscriber('/terrain_graph/informative_graph', TerrainGraph, graph_callback, queue_size=5)
    rospy.Subscriber('/laser_odom_init', Odometry, pose_callback, queue_size=5)

    selected = None
    deadline = time.monotonic() + args.timeout
    while time.monotonic() < deadline and not rospy.is_shutdown():
        with lock:
            matches = [item for item in graphs.items() if item[0] in maps]
            if matches:
                graph_key, graph = matches[-1]
                selected = graph, maps[graph_key], latest_pose
                break
        time.sleep(0.05)
    if selected is None:
        raise RuntimeError('超时：没有捕获到 informative graph 与完全对应的 terrain map')

    graph, grid, robot_position = selected
    frontiers = detect_frontiers(grid)
    clusters = cluster_frontiers(frontiers, grid.resolution)
    utilities = associate_frontier_utilities(graph.nodes, frontiers, args.frontier_radius)
    utility_errors = [
        abs(node.normalized_frontier_utility - utilities[node.id].normalized)
        for node in graph.nodes
    ]
    safety_errors = [
        edge.execution_safe != is_execution_safe(
            edge.blocked, edge.unknown_ratio, args.execution_threshold)
        for edge in graph.edges
    ]

    marker_counts = {}
    marker_topics = {
        '/terrain_graph/frontiers': MarkerArray,
        '/terrain_graph/frontier_clusters': MarkerArray,
        '/terrain_graph/informative_nodes': MarkerArray,
        '/terrain_graph/visited_nodes': MarkerArray,
        '/terrain_graph/execution_edges': MarkerArray,
        '/terrain_graph/robot_position': Marker,
    }
    for topic, message_type in marker_topics.items():
        try:
            message = rospy.wait_for_message(topic, message_type, timeout=3.0)
            marker_counts[topic] = len(message.markers) if isinstance(message, MarkerArray) else 1
        except rospy.ROSException:
            marker_counts[topic] = 0

    nodes = list(graph.nodes)
    result = {
        'header': {
            'sequence': graph.header.seq,
            'stamp': graph.header.stamp.to_sec(),
            'frame_id': graph.header.frame_id,
            'map_exact_match': True,
        },
        'robot_position': robot_position,
        'counts': {
            'nodes': len(nodes),
            'edges': len(graph.edges),
            'frontier_cells': len(frontiers),
            'frontier_clusters': len(clusters),
            'visited_nodes': sum(1 for node in nodes if node.visited),
            'execution_safe_edges': sum(1 for edge in graph.edges if edge.execution_safe),
            'exploration_only_edges': sum(1 for edge in graph.edges if not edge.execution_safe),
        },
        'utility': {
            'raw_mean': sum(node.frontier_utility for node in nodes) / len(nodes) if nodes else 0.0,
            'raw_max': max((node.frontier_utility for node in nodes), default=0.0),
            'normalized_mean': (
                sum(node.normalized_frontier_utility for node in nodes) / len(nodes)
                if nodes else 0.0),
            'normalized_max': max(
                (node.normalized_frontier_utility for node in nodes), default=0.0),
            'recalculation_max_abs_error': max(utility_errors, default=0.0),
        },
        'edge_safety_recalculation_mismatches': sum(safety_errors),
        'clusters': [{
            'cluster_id': cluster.cluster_id,
            'centroid_x': cluster.centroid_x,
            'centroid_y': cluster.centroid_y,
            'number_of_cells': cluster.number_of_cells,
            'physical_size': cluster.physical_size,
            'mean_terrain_risk': cluster.mean_terrain_risk,
            'max_terrain_risk': cluster.max_terrain_risk,
            'unknown_neighborhood_ratio': cluster.unknown_neighborhood_ratio,
        } for cluster in clusters],
        'frontier_cells': [{
            'col': cell.col, 'row': cell.row, 'x': cell.x, 'y': cell.y,
            'raw_cost': cell.raw_cost,
        } for cell in frontiers],
        'cases': choose_cases(nodes),
        'marker_message_counts': marker_counts,
        'selection_rules': {
            'high_frontier': 'normalized utility >= 0.5；若为空则使用当帧最大值',
            'low_frontier': 'normalized utility <= 0.25；若为空则使用当帧最小值',
            'good_bad': '分别在候选集合中选 terrain_risk 最小/最大节点',
        },
    }
    output = Path(args.output)
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(result, ensure_ascii=False, indent=2) + '\n')
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
