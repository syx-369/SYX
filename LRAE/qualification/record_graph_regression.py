#!/usr/bin/env python3
"""记录修复后 terrain_graph 的接口、规模和典型边统计。"""

import argparse
import json
from pathlib import Path

import rospy
from terrain_graph.msg import TerrainGraph


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', required=True)
    parser.add_argument('--timeout', type=float, default=30.0)
    args = parser.parse_args()
    rospy.init_node('graph_regression_recorder', anonymous=True)
    graph = rospy.wait_for_message('/terrain_graph/graph', TerrainGraph, timeout=args.timeout)
    unknown_edges = [edge for edge in graph.edges if edge.unknown_ratio > 0.0]
    result = {
        'header': {
            'sequence': graph.header.seq,
            'stamp': graph.header.stamp.to_sec(),
            'frame_id': graph.header.frame_id,
        },
        'node_resolution': graph.node_resolution,
        'number_of_nodes': len(graph.nodes),
        'number_of_edges': len(graph.edges),
        'blocked_candidate_count': graph.blocked_edge_count,
        'graph_build_time_ms': graph.build_time_ms,
        'published_blocked_edges': sum(1 for edge in graph.edges if edge.blocked),
        'edges_with_unknown': len(unknown_edges),
        'max_unknown_ratio': max((edge.unknown_ratio for edge in unknown_edges), default=0.0),
        'min_node_risk': min((node.terrain_risk for node in graph.nodes), default=None),
        'max_node_risk': max((node.terrain_risk for node in graph.nodes), default=None),
    }
    output = Path(args.output)
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(result, ensure_ascii=False, indent=2) + '\n')
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
