#!/usr/bin/env python3
"""离线重放冻结 Goal-PPO-v3 策略并审计目标距离与候选概率。"""

import argparse
from bisect import bisect_left
import csv
import datetime as dt
import hashlib
import json
import math
from pathlib import Path

from terrain_graph.goal_ppo_training_v3 import make_goal_ppo_v3_trainer
from terrain_graph.ppo_buffer import RolloutTransition


def read_jsonl(path):
    return [json.loads(line) for line in path.read_text().splitlines()
            if line.strip()]


def sha256(path):
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(block)
    return digest.hexdigest()


def closest_trace_index(times, stamp):
    position = bisect_left(times, stamp)
    if position == 0:
        return 0
    if position == len(times):
        return len(times) - 1
    return (position - 1 if stamp - times[position - 1] <=
            times[position] - stamp else position)


def audit_run(directory):
    start = json.loads((directory / 'policy_start.json').read_text())
    metadata = json.loads((directory / 'run_metadata.json').read_text())
    checkpoint = Path(start['checkpoint_path'])
    if not checkpoint.is_file():
        raise ValueError('冻结 checkpoint 不存在: {}'.format(checkpoint))
    transitions = [RolloutTransition.from_dict(row)
                   for row in read_jsonl(directory / 'rollout.jsonl')]
    decisions = read_jsonl(directory / 'goal_decisions.jsonl')
    if not transitions or len(transitions) > len(decisions):
        raise ValueError('rollout 数量大于已记录决策')
    matched = []
    unmatched = []
    cursor = 0
    for transition in transitions:
        while cursor < len(decisions) and decisions[cursor]['node_id'] != transition.node_id:
            unmatched.append(decisions[cursor])
            cursor += 1
        if cursor == len(decisions):
            raise ValueError('找不到 transition 对应的已记录决策')
        matched.append((decisions[cursor], cursor))
        cursor += 1
    unmatched.extend(decisions[cursor:])
    with (directory / 'known_goal_trace.csv').open(newline='') as stream:
        trace = [row for row in csv.DictReader(stream)]
    if not trace:
        raise ValueError('缺少目标距离真值轨迹')
    times = [float(row['sim_time_s']) for row in trace]
    errors = [float(row['goal_error_m']) for row in trace]
    if times != sorted(times):
        raise ValueError('目标距离轨迹时间戳乱序')
    trainer = make_goal_ppo_v3_trainer(
        seed=int(start['seed']), training=False, device='cpu',
        map_fusion='cross')
    trainer.load(str(checkpoint), load_optimizer=False)
    replay_hash = trainer.audit_state()['model_parameter_sha256']
    if replay_hash != start['policy_hash']:
        raise ValueError('冻结权重与当时策略哈希不符')
    rows = []
    for index, (transition, (decision, raw_index)) in enumerate(zip(transitions, matched)):
        observation = transition.observation
        replay = trainer.select_action(observation, deterministic=True)
        if (replay.node_id != transition.node_id or
                replay.action_position != transition.action_position):
            raise ValueError('冻结策略无法重放当时动作，step={}'.format(index + 1))
        log_error = abs(float(replay.log_probability) -
                        transition.old_log_probability)
        if log_error > 1e-4:
            raise ValueError('动作概率重放不一致，step={} error={}'.format(
                index + 1, log_error))
        probabilities = tuple(float(value) for value in replay.probabilities)
        if len(probabilities) != len(observation.candidates):
            raise ValueError('候选数量与概率数量不一致')
        goal_x, goal_y = map(float, decision['goal_map_xy'])
        candidates = []
        index_by_id = {node_id: pos for pos, node_id in enumerate(observation.node_ids)}
        for position, (candidate, probability) in enumerate(zip(
                observation.candidates, probabilities)):
            feature = observation.node_features[candidate.node_index]
            path_distances = []
            for path_id in candidate.path_node_ids:
                path_feature = observation.node_features[index_by_id[path_id]]
                path_distances.append((
                    math.hypot(path_feature[-2] * 40., path_feature[-1] * 40.),
                    abs(path_feature[-2]) >= .999 or abs(path_feature[-1]) >= .999))
            path_min, path_min_saturated = min(path_distances)
            candidates.append({
                'node_id': candidate.node_id, 'position': position,
                'x': candidate.x, 'y': candidate.y,
                'goal_distance_m': math.hypot(candidate.x - goal_x,
                                               candidate.y - goal_y),
                'path_distance_m': candidate.path_distance,
                'path_min_goal_distance_m': path_min,
                'path_min_goal_distance_exact': not path_min_saturated,
                'path_passes_within_3m_of_goal': path_min <= 3.0 and not path_min_saturated,
                'path_mean_risk': candidate.path_mean_risk,
                'probability': probability,
                'goal_feature_saturated': (abs(feature[-2]) >= 0.999 or
                                           abs(feature[-1]) >= 0.999),
                'selected': position == transition.action_position,
            })
        selected = candidates[transition.action_position]
        nearest = min(candidates, key=lambda item: item['goal_distance_m'])
        start_index = closest_trace_index(times, float(decision['sim_time_s']))
        nearest_path = min(candidates, key=lambda item: item['path_min_goal_distance_m'])
        end_stamp = (float(decisions[raw_index + 1]['sim_time_s'])
                     if raw_index + 1 < len(decisions) else times[-1])
        end_index = closest_trace_index(times, end_stamp)
        if end_index < start_index:
            raise ValueError('决策与轨迹时间对齐失败')
        row = {
            'step': index + 1, 'sim_time_s': float(decision['sim_time_s']),
            'goal_map_xy': [goal_x, goal_y], 'K': len(candidates),
            'logged_decision_position': raw_index + 1,
            'selected_node_id': selected['node_id'],
            'selected_goal_distance_m': selected['goal_distance_m'],
            'selected_probability': selected['probability'],
            'selected_probability_rank': 1 + sum(
                item['probability'] > selected['probability'] + 1e-8
                for item in candidates),
            'selected_goal_distance_rank': 1 + sum(
                item['goal_distance_m'] < selected['goal_distance_m'] - 1e-8
                for item in candidates),
            'nearest_node_id': nearest['node_id'],
            'nearest_goal_distance_m': nearest['goal_distance_m'],
            'nearest_probability': nearest['probability'],
            'selected_path_min_goal_distance_m': selected['path_min_goal_distance_m'],
            'nearest_path_node_id': nearest_path['node_id'],
            'nearest_path_min_goal_distance_m': nearest_path['path_min_goal_distance_m'],
            'near_goal_path_3m_candidate_count': sum(
                item['path_passes_within_3m_of_goal'] for item in candidates),
            'near_goal_path_3m_probability_mass': sum(
                item['probability'] for item in candidates
                if item['path_passes_within_3m_of_goal']),
            'near_goal_3m_probability_mass': sum(
                item['probability'] for item in candidates
                if item['goal_distance_m'] <= 3.0),
            'near_goal_3m_candidate_count': sum(
                item['goal_distance_m'] <= 3.0 for item in candidates),
            'goal_feature_saturated_candidate_count': sum(
                item['goal_feature_saturated'] for item in candidates),
            'actual_start_goal_error_m': errors[start_index],
            'actual_end_goal_error_m': errors[end_index],
            'actual_min_goal_error_in_cycle_m': min(
                errors[start_index:end_index + 1]),
            'outcome': transition.outcome,
            'replay_log_probability_abs_error': log_error,
            'candidates': candidates,
        }
        rows.append(row)
    summary = metadata.get('episode_summary') or {}
    return {
        'run_dir': str(directory), 'checkpoint_sha256': sha256(checkpoint),
        'policy_hash': replay_hash, 'status': metadata.get('status'),
        'success': bool(summary.get('success')),
        'finish_reason': summary.get('finish_reason'),
        'decision_count': len(rows),
        'logged_decision_count': len(decisions),
        'unmatched_logged_decisions': [
            {'node_id': item['node_id'], 'sim_time_s': item['sim_time_s'],
             'decision_index': item['decision_index']}
            for item in unmatched],
        'multicandidate_count': sum(row['K'] >= 2 for row in rows),
        'selected_not_nearest_by_2m_count': sum(
            row['K'] >= 2 and row['selected_goal_distance_m'] >
            row['nearest_goal_distance_m'] + 2.0 for row in rows),
        'near_goal_candidate_ignored_count': sum(
            row['near_goal_3m_candidate_count'] > 0 and
            row['selected_goal_distance_m'] > 6.0 for row in rows),
        'near_goal_path_ignored_count': sum(
            row['near_goal_path_3m_candidate_count'] > 0 and
            row['selected_path_min_goal_distance_m'] > 6.0 for row in rows),
        'actual_goal_error_increase_over_1m_count': sum(
            row['actual_end_goal_error_m'] >
            row['actual_start_goal_error_m'] + 1.0 for row in rows),
        'steps': rows,
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--run-dir', action='append', required=True)
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    result = {
        'version': 'goal_v31_candidate_replay_audit_v1',
        'generated_utc': dt.datetime.now(dt.timezone.utc).isoformat(),
        'world_truth_note': '轨迹真值仅用于离线诊断，策略推理只重放保存的在线观测',
        'runs': [audit_run(Path(directory).resolve())
                 for directory in args.run_dir],
    }
    output = Path(args.output)
    output.parent.mkdir(parents=True, exist_ok=True)
    if output.exists():
        raise SystemExit('诊断输出已存在，拒绝覆盖: {}'.format(output))
    output.write_text(json.dumps(result, ensure_ascii=False, indent=2,
                                 allow_nan=False) + '\n')
    for run in result['runs']:
        print('{} success={} decisions={} not_nearest={} near_ignored={} '
              'actual_away={}'.format(
                  Path(run['run_dir']).name, run['success'],
                  run['decision_count'],
                  run['selected_not_nearest_by_2m_count'],
                  run['near_goal_candidate_ignored_count'],
                  run['actual_goal_error_increase_over_1m_count']))
    print('output={}'.format(output))


if __name__ == '__main__':
    main()
