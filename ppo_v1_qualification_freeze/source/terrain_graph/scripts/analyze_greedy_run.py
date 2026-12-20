#!/usr/bin/env python3
"""汇总 Greedy CSV/JSONL，并提取真实三策略差异与 hysteresis 例子。"""

import argparse
import collections
import csv
import json
import statistics
from pathlib import Path


def numeric_summary(rows, key):
    values = [float(row[key]) for row in rows]
    ordered = sorted(values)
    return {
        'mean': statistics.mean(values),
        'max': max(values),
        'p95': ordered[int(0.95 * (len(ordered) - 1))],
    }


def candidate_subset(record, node_ids):
    by_id = {candidate['node_id']: candidate for candidate in record['candidates']}
    fields = (
        'node_id', 'frontier_utility', 'terrain_risk', 'path_distance',
        'normalized_distance', 'path_mean_risk', 'path_max_risk', 'score', 'rank')
    return [{key: by_id[node_id][key] for key in fields}
            for node_id in dict.fromkeys(node_ids) if node_id in by_id]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--metrics', required=True)
    parser.add_argument('--rankings', required=True)
    parser.add_argument('--output', required=True)
    args = parser.parse_args()

    with open(args.metrics, newline='') as stream:
        rows = list(csv.DictReader(stream))
    records = [json.loads(line) for line in Path(args.rankings).read_text().splitlines()
               if line.strip()]
    if not rows or not records:
        raise RuntimeError('metrics/rankings 不能为空')

    comparison_examples = []
    seen = set()

    def add_example(record):
        targets = (
            record['frontier_only_target_id'],
            record['distance_aware_target_id'],
            record['terrain_aware_best_id'])
        if (not record['valid'] or targets in seen or
                (targets[0] == targets[2] and targets[1] == targets[2])):
            return False
        seen.add(targets)
        comparison_examples.append({
            'map_sequence': record['map_sequence'],
            'ros_timestamp': record['ros_timestamp'],
            'frontier_only_target_id': targets[0],
            'distance_aware_target_id': targets[1],
            'terrain_aware_best_id': targets[2],
            'selected_target_id_after_hysteresis': record['selected_target_id'],
            'reason': record['reason'],
            'candidates': candidate_subset(record, targets),
        })
        return True

    # 至少保留一个 Frontier-only 差异和一个由 terrain risk 改变 Distance-aware
    # 结果的例子，再补一个不同组合。
    for predicate in (
            lambda record: record['frontier_only_target_id'] != record['terrain_aware_best_id'],
            lambda record: record['distance_aware_target_id'] != record['terrain_aware_best_id'],
            lambda record: True):
        for record in records:
            if predicate(record) and add_example(record):
                break

    hysteresis_example = None
    for record in records:
        if record['kept_by_hysteresis']:
            candidates = candidate_subset(
                record, [record['selected_target_id'], record['terrain_aware_best_id']])
            hysteresis_example = {
                'map_sequence': record['map_sequence'],
                'selected_target_id': record['selected_target_id'],
                'instantaneous_best_id': record['terrain_aware_best_id'],
                'candidates': candidates,
            }
            break

    summary = {
        'updates': len(rows),
        'wall_duration_s': float(rows[-1]['wall_timestamp']) - float(rows[0]['wall_timestamp']),
        'sim_duration_s': float(rows[-1]['ros_timestamp']) - float(rows[0]['ros_timestamp']),
        'valid_updates': sum(row['valid'] == 'True' for row in rows),
        'invalid_updates': sum(row['valid'] == 'False' for row in rows),
        'node_range': [min(int(row['nodes']) for row in rows),
                       max(int(row['nodes']) for row in rows)],
        'edge_range': [min(int(row['edges']) for row in rows),
                       max(int(row['edges']) for row in rows)],
        'execution_safe_edge_range': [
            min(int(row['execution_safe_edges']) for row in rows),
            max(int(row['execution_safe_edges']) for row in rows)],
        'eligible_candidate_range': [
            min(int(row['eligible_candidate_count']) for row in rows),
            max(int(row['eligible_candidate_count']) for row in rows)],
        'reachable_candidate_range': [
            min(int(row['reachable_candidate_count']) for row in rows),
            max(int(row['reachable_candidate_count']) for row in rows)],
        'dijkstra_runtime_ms': numeric_summary(rows, 'dijkstra_runtime_ms'),
        'score_runtime_ms': numeric_summary(rows, 'score_runtime_ms'),
        'total_decision_runtime_ms': numeric_summary(rows, 'total_decision_runtime_ms'),
        'reason_counts': dict(collections.Counter(row['reason'] for row in rows)),
        'hysteresis_kept_frames': sum(
            row['kept_by_hysteresis'] == 'True' for row in rows),
        'target_switch_count': max(int(row['target_switch_count']) for row in rows),
        'frontier_vs_terrain_different_frames': sum(
            int(row['frontier_only_target_id']) != int(row['terrain_aware_best_id']) and
            int(row['terrain_aware_best_id']) >= 0 for row in rows),
        'distance_vs_terrain_different_frames': sum(
            int(row['distance_aware_target_id']) != int(row['terrain_aware_best_id']) and
            int(row['terrain_aware_best_id']) >= 0 for row in rows),
        'comparison_examples': comparison_examples,
        'hysteresis_example': hysteresis_example,
    }
    output = Path(args.output)
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(summary, ensure_ascii=False, indent=2) + '\n')
    print(json.dumps(summary, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
