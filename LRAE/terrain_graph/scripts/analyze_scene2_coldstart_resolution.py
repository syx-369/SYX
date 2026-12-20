#!/usr/bin/env python3
"""用 Scene 2 原始地图离线比较图分辨率，不放宽执行安全门槛。"""

import argparse
import csv
import gzip
import json
import math
from pathlib import Path

from terrain_graph.core import TerrainGrid, build_graph
from terrain_graph.drl_observation import (
    ObservationConfig, PolicyEdge, PolicyNode,
)
from terrain_graph.frontier import (
    associate_frontier_utilities, detect_frontiers, is_execution_safe,
)
from terrain_graph.goal_ppo import goal_observation


def analyze(snapshot, robot_x, robot_y, node_resolution):
    grid = TerrainGrid(
        snapshot['origin_x'], snapshot['origin_y'], snapshot['resolution'],
        snapshot['width'], snapshot['height'], snapshot['data'])
    graph = build_graph(grid, node_resolution=node_resolution,
                        edge_radius=4.5, neighborhood_radius=0.9,
                        sample_step=0.15)
    safe_edges = [edge for edge in graph.edges if is_execution_safe(
        edge.blocked, edge.unknown_ratio, 0.3)]
    frontiers = detect_frontiers(grid)
    utilities = associate_frontier_utilities(graph.nodes, frontiers, 6.0)
    nodes = tuple(PolicyNode(
        node.node_id, node.x, node.y, node.frontier_utility,
        node.terrain_risk,
        math.hypot(node.x - robot_x, node.y - robot_y) <= 2.1)
        for node in graph.nodes)
    # 上游 utility 是由同帧 Frontier 关联后按最大 raw count 归一化。
    nodes = tuple(PolicyNode(
        node.node_id, node.x, node.y,
        utilities[node.node_id].normalized, node.terrain_risk, node.visited)
        for node in nodes)
    edges = tuple(PolicyEdge(
        edge.from_id, edge.to_id, edge.distance, edge.mean_risk,
        edge.max_risk, is_execution_safe(
            edge.blocked, edge.unknown_ratio, 0.3), edge.unknown_ratio)
        for edge in graph.edges)
    result = {
        'sample_index': snapshot['sample_index'],
        'map_stamp': snapshot['map_stamp'],
        'node_resolution_m': node_resolution,
        'nodes': len(nodes),
        'base_edges': len(edges),
        'blocked_pairs': graph.blocked_edge_count,
        'safe_edges': len(safe_edges),
        'frontier_cells': len(frontiers),
        'nearest_node_m': min((math.hypot(
            node.x - robot_x, node.y - robot_y) for node in nodes),
            default=math.inf),
        'candidate_count': 0,
        'candidate_ids': '',
        'error': '',
    }
    if nodes:
        try:
            observation = goal_observation(
                nodes, edges, (robot_x, robot_y), (14.0, 4.0),
                config=ObservationConfig(path_planner='terrain_astar'))
            result['candidate_count'] = len(observation.candidates)
            result['candidate_ids'] = '|'.join(str(candidate.node_id)
                                               for candidate in observation.candidates)
        except ValueError as error:
            result['error'] = str(error)
    return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--diagnostic-dir', type=Path, required=True)
    parser.add_argument('--output-csv', type=Path, required=True)
    args = parser.parse_args()
    with (args.diagnostic_dir / 'scene3_coldstart_timeseries.csv').open(
            newline='') as stream:
        poses = {int(row['sample_index']): (
            float(row['laser_x']), float(row['laser_y']))
            for row in csv.DictReader(stream) if row['laser_x'] and row['laser_y']}
    results = []
    with gzip.open(args.diagnostic_dir / 'map_snapshots.jsonl.gz', 'rt') as stream:
        for line in stream:
            snapshot = json.loads(line)
            pose = poses.get(snapshot['sample_index'])
            if pose is None:
                continue
            for resolution in (2.0, 1.5, 1.0):
                results.append(analyze(snapshot, *pose, resolution))
    if not results:
        raise SystemExit('没有可分析的地图快照')
    args.output_csv.parent.mkdir(parents=True, exist_ok=True)
    with args.output_csv.open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=tuple(results[0]))
        writer.writeheader()
        writer.writerows(results)
    for resolution in (2.0, 1.5, 1.0):
        subset = [row for row in results if row['node_resolution_m'] == resolution]
        print('resolution={}m samples={} any_safe={} any_candidate={} max_nodes={} '
              'max_safe_edges={} max_candidates={}'.format(
                  resolution, len(subset),
                  sum(row['safe_edges'] > 0 for row in subset),
                  sum(row['candidate_count'] > 0 for row in subset),
                  max(row['nodes'] for row in subset),
                  max(row['safe_edges'] for row in subset),
                  max(row['candidate_count'] for row in subset)))


if __name__ == '__main__':
    main()
