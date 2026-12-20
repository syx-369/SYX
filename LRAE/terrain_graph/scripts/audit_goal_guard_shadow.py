#!/usr/bin/env python3
"""在冻结 PPO 观测上只读重放目标路径守护，并审计配对首帧。"""

import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
from types import SimpleNamespace

from terrain_graph.goal_path_guard import choose_guarded_candidate
from terrain_graph.ppo_buffer import observation_from_dict


def read_jsonl(path):
    with path.open(encoding='utf-8') as stream:
        return [json.loads(line) for line in stream if line.strip()]


def canonical_hash(value):
    encoded = json.dumps(value, sort_keys=True, separators=(',', ':'),
                         ensure_ascii=False, allow_nan=False).encode('utf-8')
    return hashlib.sha256(encoded).hexdigest()


def first_known_area(path):
    with path.open(newline='', encoding='utf-8') as stream:
        row = next(csv.DictReader(stream))
    return float(row['global_known_area_m2'])


def reconstruct_guard_input(observation, goal_xy):
    """仅由已保存的 goal-relative/current-relative 特征恢复在线规则输入。"""
    expected = ('relative_x', 'relative_y', 'relative_goal_x',
                'relative_goal_y')
    if not all(name in observation.feature_names for name in expected):
        raise ValueError('goal-relative/current-relative features missing')
    by_name = {name: observation.feature_names.index(name) for name in expected}
    current = observation.node_features[observation.current_index]
    current_goal = (current[by_name['relative_goal_x']],
                    current[by_name['relative_goal_y']])
    if any(abs(value) >= 1.0 - 1e-9 for value in current_goal):
        # 任一轴已截断到 40 m，能确定远在 8 m 触发范围外。
        return None, None, 'OUTSIDE_TRIGGER_CERTAIN_CLIPPED'
    current_xy = (goal_xy[0] - 40.0 * current_goal[0],
                  goal_xy[1] - 40.0 * current_goal[1])
    robot_relative = (current[by_name['relative_x']],
                      current[by_name['relative_y']])
    if any(abs(value) >= 1.0 - 1e-9 for value in robot_relative):
        return None, None, 'CURRENT_RELATIVE_CLIPPED'
    robot_xy = (current_xy[0] - 20.0 * robot_relative[0],
                current_xy[1] - 20.0 * robot_relative[1])
    nodes = []
    for node_id, row in zip(observation.node_ids,
                            observation.node_features):
        gx = row[by_name['relative_goal_x']]
        gy = row[by_name['relative_goal_y']]
        nodes.append(SimpleNamespace(node_id=node_id,
                                     x=goal_xy[0] - 40.0 * gx,
                                     y=goal_xy[1] - 40.0 * gy))
    by_id = {node.node_id: node for node in nodes}
    for candidate in observation.candidates:
        node = by_id[candidate.node_id]
        row = observation.node_features[candidate.node_index]
        if (abs(row[by_name['relative_goal_x']]) < 1.0 - 1e-9 and
                abs(row[by_name['relative_goal_y']]) < 1.0 - 1e-9 and
                math.hypot(node.x - candidate.x,
                           node.y - candidate.y) > 1e-5):
            raise ValueError('candidate/node coordinate mismatch')
    return nodes, robot_xy, None


def audit_original(run_dir):
    transitions = read_jsonl(run_dir / 'rollout.jsonl')
    decisions = read_jsonl(run_dir / 'goal_decisions.jsonl')
    if len(transitions) != len(decisions):
        raise ValueError('%s: decisions/rollout count differs: %d/%d' %
                         (run_dir, len(decisions), len(transitions)))
    rows = []
    for index, (transition, decision) in enumerate(zip(transitions, decisions), 1):
        node_id = int(transition['node_id'])
        if node_id != int(decision['node_id']):
            raise ValueError('%s: decision %d node ID differs' % (run_dir, index))
        observation = observation_from_dict(transition['observation'])
        goal_xy = tuple(decision['goal_map_xy'])
        nodes, robot_xy, skip = reconstruct_guard_input(observation, goal_xy)
        if skip is None:
            selected, detail = choose_guarded_candidate(
                observation, node_id, nodes, robot_xy, goal_xy)
            actual_id = selected.node_id
            reason = detail['reason']
            robot_goal_distance = detail['robot_goal_distance_m']
        elif skip == 'OUTSIDE_TRIGGER_CERTAIN_CLIPPED':
            actual_id = node_id
            reason = skip
            robot_goal_distance = None
        else:
            actual_id = None
            reason = skip
            robot_goal_distance = None
        rows.append({'decision_index': index, 'ppo_node_id': node_id,
                     'shadow_node_id': actual_id, 'shadow_reason': reason,
                     'would_override': actual_id is not None and
                     actual_id != node_id,
                     'robot_goal_distance_m': robot_goal_distance,
                     'legal_candidate_count': len(observation.candidates),
                     'observation_sha256': canonical_hash(
                         transition['observation'])})
    return {'run': run_dir.name, 'decision_count': len(rows),
            'shadow_override_count': sum(row['would_override'] for row in rows),
            'unresolved_count': sum(row['shadow_node_id'] is None for row in rows),
            'first_known_area_m2': first_known_area(
                run_dir / 'informative_runtime.csv'),
            'decisions': rows}


def verify_guarded_replay(rollout, decisions, guard_logs):
    if len(rollout) != len(decisions) or len(rollout) != len(guard_logs):
        raise ValueError('guarded rollout/decision/guard-log count differs')
    mismatches = []
    for index, (transition, decision, guard_log) in enumerate(
            zip(rollout, decisions, guard_logs), 1):
        observation = observation_from_dict(transition['observation'])
        goal_xy = tuple(decision['goal_map_xy'])
        nodes, robot_xy, skip = reconstruct_guard_input(observation, goal_xy)
        proposed = int(guard_log['proposed_ppo_node_id'])
        if skip == 'OUTSIDE_TRIGGER_CERTAIN_CLIPPED':
            replay_node_id, replay_reason = proposed, 'OUTSIDE_TRIGGER'
        elif skip is None:
            selected, detail = choose_guarded_candidate(
                observation, proposed, nodes, robot_xy, goal_xy)
            replay_node_id, replay_reason = selected.node_id, detail['reason']
        else:
            mismatches.append({'index': index, 'error': skip})
            continue
        if (replay_node_id != guard_log['executed_node_id'] or
                replay_reason != guard_log['guard']['reason'] or
                replay_node_id != transition['node_id']):
            mismatches.append({'index': index,
                               'replayed_node_id': replay_node_id,
                               'replayed_reason': replay_reason,
                               'logged_node_id': guard_log['executed_node_id'],
                               'logged_reason': guard_log['guard']['reason']})
    return mismatches


def audit_pair(root, seed):
    base = root / ('scene4_seed%d_v31' % seed)
    guarded = root / ('scene4_seed%d_v31_path_guard' % seed)
    original = audit_original(base)
    guarded_rollout = read_jsonl(guarded / 'rollout.jsonl')
    guarded_decisions = read_jsonl(guarded / 'goal_decisions.jsonl')
    if len(guarded_rollout) != len(guarded_decisions):
        raise ValueError('%s: guarded decisions/rollout count differs' % guarded)
    guard_logs = read_jsonl(guarded / 'goal_guard_decisions.jsonl')
    first_actual_divergence = None
    for index, (base_row, guard_row) in enumerate(zip(
            original['decisions'], guarded_decisions), 1):
        if base_row['ppo_node_id'] != guard_row['node_id']:
            first_actual_divergence = index
            break
    first_override = next((index for index, row in enumerate(guard_logs, 1)
                           if row.get('override')), None)
    first_guarded_obs_hash = canonical_hash(
        guarded_rollout[0]['observation']) if guarded_rollout else None
    guarded_replay_mismatches = verify_guarded_replay(
        guarded_rollout, guarded_decisions, guard_logs)
    return {'seed': seed, 'original': original,
            'guarded_run': guarded.name,
            'guarded_decision_count': len(guarded_decisions),
            'guarded_actual_node_ids': [row['node_id'] for row in guarded_decisions],
            'guarded_override_count': sum(bool(row.get('override'))
                                          for row in guard_logs),
            'first_guarded_override_index': first_override,
            'guarded_replay_mismatches': guarded_replay_mismatches,
            'first_actual_action_divergence_index': first_actual_divergence,
            'first_observation_identical': bool(original['decisions'] and
                original['decisions'][0]['observation_sha256'] ==
                first_guarded_obs_hash),
            'first_guarded_observation_sha256': first_guarded_obs_hash,
            'first_guarded_known_area_m2': first_known_area(
                guarded / 'informative_runtime.csv'),
            'first_original_candidate_ids': (
                [c['node_id'] for c in read_jsonl(base / 'rollout.jsonl')[0]
                 ['observation']['candidates']] if original['decisions'] else []),
            'first_guarded_candidate_ids': (
                [c['node_id'] for c in guarded_rollout[0]['observation']
                 ['candidates']] if guarded_rollout else [])}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--pair-root', type=Path, required=True)
    parser.add_argument('--seeds', nargs='+', type=int, default=[6421, 6422])
    parser.add_argument('--output', type=Path,
                        help='新 JSON 产物路径；已存在则拒绝覆盖')
    args = parser.parse_args()
    report = {'method': 'frozen_original_observation_shadow_guard',
              'limitations': 'Does not predict the trajectory after an override.',
              'pairs': [audit_pair(args.pair_root, seed) for seed in args.seeds]}
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        with args.output.open('x', encoding='utf-8') as stream:
            json.dump(report, stream, ensure_ascii=False, indent=2)
            stream.write('\n')
    for pair in report['pairs']:
        print(json.dumps({key: value for key, value in pair.items()
                          if key not in ('original',)}, ensure_ascii=False))
        print(json.dumps({'seed': pair['seed'],
                          'shadow_override_count':
                          pair['original']['shadow_override_count'],
                          'unresolved_count': pair['original']['unresolved_count'],
                          'shadow_decisions': [
                              {key: row[key] for key in
                               ('decision_index', 'ppo_node_id',
                                'shadow_node_id', 'shadow_reason')}
                              for row in pair['original']['decisions']]},
                         ensure_ascii=False))


if __name__ == '__main__':
    main()
