#!/usr/bin/env python3
"""用确定性审计图比较 Dijkstra、terrain A* 与风险约束搜索。"""

import argparse
from dataclasses import asdict
import json
from pathlib import Path

from terrain_graph.drl_observation import (
    ObservationConfig, PolicyEdge, PolicyNode, build_observation)


def audit_graph():
    nodes = (
        PolicyNode(0, 0, 0, 0, .1, True),
        PolicyNode(1, 1, 0, 0, .9, False),
        PolicyNode(2, 0, 1, 0, .1, False),
        PolicyNode(3, 1, 1, 0, .1, False),
        PolicyNode(4, 2, 0, .9, .1, False))
    edges = (
        PolicyEdge(0, 1, 1., .9, .9, True, 0.),
        PolicyEdge(1, 4, 1., .9, .9, True, 0.),
        PolicyEdge(0, 2, 1., .1, .1, True, 0.),
        PolicyEdge(2, 3, 1., .1, .1, True, 0.),
        PolicyEdge(3, 4, 1., .1, .1, True, 0.))
    return nodes, edges


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    nodes, edges = audit_graph()
    result = {
        'scope': 'deterministic_synthetic_audit_graph',
        'warning': '该结果验证算法实现，不代表 Gazebo 真实场景收益。',
        'planners': {}}
    for planner in ('distance_dijkstra', 'terrain_astar', 'risk_constrained'):
        config = ObservationConfig(
            path_planner=planner,
            risk_constraint_max_edge_risk=.65)
        observation = build_observation(nodes, edges, (0, 0), config)
        candidate = observation.candidate_for_node(4)
        result['planners'][planner] = asdict(candidate)
    dijkstra = result['planners']['distance_dijkstra']
    astar = result['planners']['terrain_astar']
    result['comparison'] = {
        'astar_distance_change_m':
            astar['path_distance'] - dijkstra['path_distance'],
        'astar_integrated_risk_change':
            astar['path_integrated_risk'] -
            dijkstra['path_integrated_risk'],
        'astar_chose_different_path':
            astar['path_node_ids'] != dijkstra['path_node_ids']}
    path = Path(args.output)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(path.suffix + '.tmp')
    temporary.write_text(json.dumps(
        result, indent=2, ensure_ascii=False, sort_keys=True) + '\n')
    temporary.replace(path)
    print(json.dumps(result, ensure_ascii=False, sort_keys=True))


if __name__ == '__main__':
    main()
