#!/usr/bin/env python3
"""在真实 LRAE 地图上验证四种典型边/节点情况，并保存可复核 JSON。"""

import json
import math
import os

import rospy
from nav_msgs.msg import OccupancyGrid

from terrain_graph.core import TerrainGrid, build_graph


def edge_dict(left, right, stats):
    mean_risk, max_risk, unknown_ratio, blocked = stats
    return {
        'from': left.node_id, 'to': right.node_id,
        'from_xy': [left.x, left.y], 'to_xy': [right.x, right.y],
        'distance': math.hypot(right.x - left.x, right.y - left.y),
        'mean_risk': mean_risk, 'max_risk': max_risk,
        'unknown_ratio': unknown_ratio, 'blocked': blocked,
    }


def main():
    rospy.init_node('validate_live_graph', anonymous=True)
    output = rospy.get_param('~output', '')
    message = rospy.wait_for_message('/plane_OccMap', OccupancyGrid, timeout=20.0)
    grid = TerrainGrid(
        message.info.origin.position.x, message.info.origin.position.y,
        message.info.resolution, message.info.width, message.info.height, message.data)
    graph = build_graph(grid, 2.0, 4.5, 0.9, 0.15)
    by_id = {node.node_id: node for node in graph.nodes}
    valid_edges = []
    for edge in graph.edges:
        left, right = by_id[edge.from_id], by_id[edge.to_id]
        valid_edges.append(edge_dict(left, right, (
            edge.mean_risk, edge.max_risk, edge.unknown_ratio, edge.blocked)))
    blocked_edges = []
    nodes = list(graph.nodes)
    for left_index, left in enumerate(nodes):
        for right in nodes[left_index + 1:]:
            distance = math.hypot(right.x - left.x, right.y - left.y)
            if distance > 4.5 + 1e-9:
                continue
            stats = grid.line_statistics(left.x, left.y, right.x, right.y, 0.15)
            if stats[3]:
                blocked_edges.append(edge_dict(left, right, stats))
    low_edge = min(valid_edges, key=lambda item: item['max_risk']) if valid_edges else None
    unknown_edges = [item for item in valid_edges if item['unknown_ratio'] > 0.0]
    result = {
        'map_sequence': message.header.seq,
        'node_count': len(graph.nodes), 'edge_count': len(graph.edges),
        'case_1_low_risk_connected_edge': low_edge,
        'case_2_blocked_candidate_rejected': blocked_edges[0] if blocked_edges else None,
        'case_2_blocked_candidate_count': len(blocked_edges),
        'case_3_unknown_but_retained_edge': max(unknown_edges, key=lambda item: item['unknown_ratio']) if unknown_edges else None,
        'case_4_low_risk_node': vars(min(nodes, key=lambda node: node.terrain_risk)) if nodes else None,
        'case_4_high_risk_node': vars(max(nodes, key=lambda node: node.terrain_risk)) if nodes else None,
    }
    rendered = json.dumps(result, ensure_ascii=False, indent=2)
    print(rendered)
    if output:
        os.makedirs(os.path.dirname(output), exist_ok=True)
        with open(output, 'w') as stream:
            stream.write(rendered + '\n')


if __name__ == '__main__':
    main()
