#!/usr/bin/env python3
"""冻结 PPO checkpoint 的地形输入反事实敏感性审计。

仅读取正式评估中的真实 K>=2 状态，不启动 ROS/Gazebo，不训练模型。保持图、
候选、action mask 和其他特征不变，只替换 node_features 中的 terrain_risk。
"""

import argparse
import csv
import datetime as dt
import hashlib
import json
import math
import pathlib
import random
import statistics
import sys

import torch
import yaml


PACKAGE = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / 'src'))

from terrain_graph.drl_model import GraphPointerActorCritic
from terrain_graph.ppo_buffer import observation_from_dict


DEFAULT_CHECKPOINT = (
    PACKAGE / 'artifacts/ppo_v1_longtrain/scene1_seed4777_long/checkpoints/final.pt')
DEFAULT_EPISODES = (
    PACKAGE / 'artifacts/ppo_v1_matched_eval/scene1_finalpt_10x2_20260922/episodes')
DEFAULT_OUTPUT = (
    PACKAGE / 'artifacts/terrain_feature_sensitivity/scene1_finalpt_20260922')
RISK_FIELDS = ('terrain_risk', 'path_mean_risk', 'path_max_risk',
               'path_integrated_risk', 'path_distance', 'frontier_utility')


def utc_now():
    return dt.datetime.now(dt.timezone.utc).isoformat()


def atomic_json(path, value):
    path = pathlib.Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(path.suffix + '.tmp')
    temporary.write_text(json.dumps(
        value, indent=2, sort_keys=True, ensure_ascii=False,
        allow_nan=False) + '\n')
    temporary.replace(path)


def file_sha256(path):
    digest = hashlib.sha256()
    with pathlib.Path(path).open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(block)
    return digest.hexdigest()


def model_sha256(model):
    digest = hashlib.sha256()
    for name, value in sorted(model.state_dict().items()):
        digest.update(name.encode())
        digest.update(value.detach().cpu().contiguous().numpy().tobytes())
    return digest.hexdigest()


def write_csv(path, rows):
    if not rows:
        return
    path = pathlib.Path(path)
    temporary = path.with_suffix(path.suffix + '.tmp')
    with temporary.open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    temporary.replace(path)


def mean(values):
    values = [float(value) for value in values if value is not None]
    return statistics.mean(values) if values else None


def median(values):
    values = [float(value) for value in values if value is not None]
    return statistics.median(values) if values else None


def quantile(values, fraction):
    values = sorted(float(value) for value in values if value is not None)
    if not values:
        return None
    position = (len(values) - 1) * fraction
    lower = int(math.floor(position))
    upper = int(math.ceil(position))
    if lower == upper:
        return values[lower]
    weight = position - lower
    return values[lower] * (1.0 - weight) + values[upper] * weight


def rankdata(values):
    order = sorted(range(len(values)), key=lambda index: values[index])
    ranks = [0.0] * len(values)
    cursor = 0
    while cursor < len(order):
        end = cursor + 1
        while end < len(order) and values[order[end]] == values[order[cursor]]:
            end += 1
        rank = (cursor + end - 1) / 2.0
        for position in range(cursor, end):
            ranks[order[position]] = rank
        cursor = end
    return ranks


def pearson(left, right):
    if len(left) != len(right) or len(left) < 2:
        return None
    left_mean = statistics.mean(left)
    right_mean = statistics.mean(right)
    numerator = sum((a - left_mean) * (b - right_mean)
                    for a, b in zip(left, right))
    left_scale = sum((a - left_mean) ** 2 for a in left)
    right_scale = sum((b - right_mean) ** 2 for b in right)
    denominator = math.sqrt(left_scale * right_scale)
    return numerator / denominator if denominator > 1e-15 else None


def spearman(left, right):
    return pearson(rankdata(left), rankdata(right))


def load_model(checkpoint):
    network = yaml.safe_load(
        (PACKAGE / 'config/terrain_graph_drl_v0.yaml').read_text())['network']
    state = torch.load(str(checkpoint), map_location='cpu')
    if state.get('version') != 'Terrain-Graph-PPO-v1':
        raise ValueError('checkpoint 不是 Terrain-Graph-PPO-v1')
    model = GraphPointerActorCritic(5, **network)
    model.load_state_dict(state['model_state'])
    model.eval()
    return model, state


def policy_output(model, observation):
    features = torch.tensor(observation.node_features, dtype=torch.float32)
    adjacency = torch.tensor(observation.adjacency, dtype=torch.bool)
    candidates = torch.tensor(observation.candidate_indices, dtype=torch.long)
    with torch.no_grad():
        logits, value = model(
            features, adjacency, observation.current_index, candidates)
        probabilities = torch.softmax(logits, dim=0).cpu().tolist()
    return tuple(float(value) for value in probabilities), float(value.cpu())


def replace_terrain(observation, values):
    terrain_index = observation.feature_names.index('terrain_risk')
    if len(values) != len(observation.node_features):
        raise ValueError('terrain replacement length mismatch')
    rows = []
    for row, value in zip(observation.node_features, values):
        row = list(row)
        row[terrain_index] = float(value)
        rows.append(tuple(row))
    data = {
        'node_ids': observation.node_ids,
        'node_features': tuple(rows),
        'adjacency': observation.adjacency,
        'current_index': observation.current_index,
        'candidate_indices': observation.candidate_indices,
        'candidates': observation.candidates,
        'feature_names': observation.feature_names,
    }
    return type(observation)(**data)


def distribution_distance(original, altered):
    epsilon = 1e-12
    return {
        'total_variation': 0.5 * sum(abs(a - b)
                                     for a, b in zip(original, altered)),
        'kl_original_to_altered': sum(
            a * math.log(max(a, epsilon) / max(b, epsilon))
            for a, b in zip(original, altered) if a > 0.0),
        'max_probability_change': max(
            abs(a - b) for a, b in zip(original, altered)),
    }


def selected_metrics(observation, position):
    candidate = observation.candidates[position]
    return {field: float(getattr(candidate, field)) for field in RISK_FIELDS}


def load_states(episodes_root):
    states = []
    sources = []
    for path in sorted(pathlib.Path(episodes_root).glob('block*_ppo/audit_events.jsonl')):
        episode = path.parent.name
        sources.append({'path': str(path), 'sha256': file_sha256(path)})
        for line in path.read_text().splitlines():
            event = json.loads(line)
            if event.get('kind') != 'action' or len(event['candidate_ids']) < 2:
                continue
            observation = observation_from_dict(event['observation'])
            states.append({
                'state_id': '{}_step{:02d}'.format(episode, int(event['step'])),
                'episode': episode,
                'step': int(event['step']),
                'observation': observation,
                'stored_probabilities': tuple(float(x) for x in event['probabilities']),
                'stored_node_id': int(event['node_id']),
            })
    return states, sources


def summarize_variant(rows, prefix):
    flip_values = [float(row[prefix + '_action_flip']) for row in rows]
    return {
        'states': len(rows),
        'states_with_any_action_flip': sum(value > 0.0 for value in flip_values),
        'mean_action_flip_rate': mean(flip_values),
        'mean_total_variation': mean(row[prefix + '_total_variation'] for row in rows),
        'median_total_variation': median(row[prefix + '_total_variation'] for row in rows),
        'p95_total_variation': quantile(
            [row[prefix + '_total_variation'] for row in rows], 0.95),
        'mean_kl_original_to_altered': mean(
            row[prefix + '_kl_original_to_altered'] for row in rows),
        'mean_original_action_probability_change': mean(
            row[prefix + '_original_action_probability_change'] for row in rows),
        'mean_value_change': mean(row[prefix + '_value_change'] for row in rows),
        **{'mean_selected_{}_delta'.format(field): mean(
            row['{}_selected_{}_delta'.format(prefix, field)] for row in rows)
           for field in RISK_FIELDS},
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--checkpoint', default=str(DEFAULT_CHECKPOINT))
    parser.add_argument('--episodes-root', default=str(DEFAULT_EPISODES))
    parser.add_argument('--output', default=str(DEFAULT_OUTPUT))
    parser.add_argument('--shuffle-repetitions', type=int, default=32)
    parser.add_argument('--shuffle-seed', type=int, default=20260922)
    args = parser.parse_args()
    if args.shuffle_repetitions < 1:
        parser.error('--shuffle-repetitions must be >= 1')

    torch.set_num_threads(1)
    checkpoint = pathlib.Path(args.checkpoint).resolve()
    episodes_root = pathlib.Path(args.episodes_root).resolve()
    output = pathlib.Path(args.output).resolve()
    output.mkdir(parents=True, exist_ok=True)
    runner_path = output / 'runner.json'
    atomic_json(runner_path, {
        'status': 'RUNNING', 'pid': __import__('os').getpid(),
        'started_utc': utc_now()})

    model, checkpoint_state = load_model(checkpoint)
    states, sources = load_states(episodes_root)
    if not states:
        raise RuntimeError('没有找到 K>=2 PPO action state')
    protocol = {
        'experiment': 'Terrain Feature Counterfactual Sensitivity Audit',
        'checkpoint': str(checkpoint),
        'checkpoint_sha256': file_sha256(checkpoint),
        'model_parameter_sha256': model_sha256(model),
        'checkpoint_update_count': int(checkpoint_state['update_count']),
        'episodes_root': str(episodes_root),
        'states': len(states),
        'state_filter': '正式 matched evaluation 的 PPO action 且 K>=2',
        'variants': {
            'zero': '所有节点 terrain_risk 输入置为 0',
            'state_mean': '所有节点 terrain_risk 替换为该状态节点均值',
            'shuffle': ('在状态内置乱所有节点 terrain_risk，其他输入不变；'
                        '{} 次/状态'.format(args.shuffle_repetitions)),
        },
        'shuffle_seed': args.shuffle_seed,
        'source_files': sources,
        'invariants': [
            '不启动 ROS/Gazebo', '不训练或写 checkpoint',
            '图结构、候选集合、action mask 和非 terrain node feature 不变',
            'ActionCandidate 中的真实 node/path risk 仅用于结果解释，不输入模型',
        ],
        'started_utc': utc_now(),
    }
    atomic_json(output / 'protocol.json', protocol)

    rng = random.Random(args.shuffle_seed)
    state_rows = []
    shuffle_rows = []
    max_reproduction_error = 0.0
    original_argmax_mismatch = []
    for state_index, state in enumerate(states, 1):
        observation = state['observation']
        original_probs, original_value = policy_output(model, observation)
        stored = state['stored_probabilities']
        reproduction_error = max(abs(a - b) for a, b in zip(original_probs, stored))
        max_reproduction_error = max(max_reproduction_error, reproduction_error)
        original_position = max(range(len(original_probs)), key=original_probs.__getitem__)
        original_node_id = observation.candidates[original_position].node_id
        if original_node_id != state['stored_node_id']:
            original_argmax_mismatch.append(state['state_id'])
        original_metrics = selected_metrics(observation, original_position)
        terrain_index = observation.feature_names.index('terrain_risk')
        terrain_values = [float(row[terrain_index]) for row in observation.node_features]

        row = {
            'state_id': state['state_id'], 'episode': state['episode'],
            'step': state['step'], 'candidate_count': len(observation.candidates),
            'node_count': len(observation.node_ids),
            'original_node_id': original_node_id,
            'original_probability': original_probs[original_position],
            'original_value': original_value,
            'probability_reproduction_max_error': reproduction_error,
            **{'original_selected_' + field: original_metrics[field]
               for field in RISK_FIELDS},
        }
        for field in RISK_FIELDS:
            candidate_values = [float(getattr(candidate, field))
                                for candidate in observation.candidates]
            row['original_selected_{}_minus_candidate_mean'.format(field)] = (
                original_metrics[field] - statistics.mean(candidate_values))
        candidate_risks = [candidate.terrain_risk for candidate in observation.candidates]
        candidate_path_risks = [candidate.path_mean_risk
                                for candidate in observation.candidates]
        row['spearman_probability_node_risk'] = spearman(
            list(original_probs), candidate_risks)
        row['spearman_probability_path_mean_risk'] = spearman(
            list(original_probs), candidate_path_risks)
        candidate_distances = [candidate.path_distance
                               for candidate in observation.candidates]
        row['spearman_probability_path_distance'] = spearman(
            list(original_probs), candidate_distances)
        row['spearman_path_distance_node_risk'] = spearman(
            candidate_distances, candidate_risks)
        row['spearman_path_distance_path_mean_risk'] = spearman(
            candidate_distances, candidate_path_risks)
        row['spearman_node_risk_path_mean_risk'] = spearman(
            candidate_risks, candidate_path_risks)

        variants = {
            'zero': [0.0] * len(terrain_values),
            'mean': [statistics.mean(terrain_values)] * len(terrain_values),
        }
        for prefix, replacement in variants.items():
            altered = replace_terrain(observation, replacement)
            probabilities, value = policy_output(model, altered)
            position = max(range(len(probabilities)), key=probabilities.__getitem__)
            metrics = selected_metrics(observation, position)
            distances = distribution_distance(original_probs, probabilities)
            row.update({
                prefix + '_node_id': observation.candidates[position].node_id,
                prefix + '_action_flip': position != original_position,
                prefix + '_original_action_probability_change': (
                    probabilities[original_position] - original_probs[original_position]),
                prefix + '_value_change': value - original_value,
                **{prefix + '_' + key: value for key, value in distances.items()},
                **{'{}_selected_{}_delta'.format(prefix, field):
                   metrics[field] - original_metrics[field] for field in RISK_FIELDS},
            })

        shuffle_flips = []
        shuffle_tvs = []
        shuffle_kls = []
        shuffle_probability_changes = []
        shuffle_value_changes = []
        shuffle_metric_deltas = {field: [] for field in RISK_FIELDS}
        for repetition in range(1, args.shuffle_repetitions + 1):
            replacement = list(terrain_values)
            rng.shuffle(replacement)
            altered = replace_terrain(observation, replacement)
            probabilities, value = policy_output(model, altered)
            position = max(range(len(probabilities)), key=probabilities.__getitem__)
            metrics = selected_metrics(observation, position)
            distances = distribution_distance(original_probs, probabilities)
            flip = position != original_position
            shuffle_flips.append(float(flip))
            shuffle_tvs.append(distances['total_variation'])
            shuffle_kls.append(distances['kl_original_to_altered'])
            shuffle_probability_changes.append(
                probabilities[original_position] - original_probs[original_position])
            shuffle_value_changes.append(value - original_value)
            for field in RISK_FIELDS:
                shuffle_metric_deltas[field].append(
                    metrics[field] - original_metrics[field])
            shuffle_rows.append({
                'state_id': state['state_id'], 'repetition': repetition,
                'action_flip': flip,
                'original_node_id': original_node_id,
                'altered_node_id': observation.candidates[position].node_id,
                'total_variation': distances['total_variation'],
                'kl_original_to_altered': distances['kl_original_to_altered'],
                'original_action_probability_change':
                    shuffle_probability_changes[-1],
                'value_change': shuffle_value_changes[-1],
                **{'selected_{}_delta'.format(field):
                   shuffle_metric_deltas[field][-1] for field in RISK_FIELDS},
            })
        row.update({
            'shuffle_action_flip': mean(shuffle_flips),
            'shuffle_total_variation': mean(shuffle_tvs),
            'shuffle_kl_original_to_altered': mean(shuffle_kls),
            'shuffle_max_probability_change': None,
            'shuffle_original_action_probability_change':
                mean(shuffle_probability_changes),
            'shuffle_value_change': mean(shuffle_value_changes),
            **{'shuffle_selected_{}_delta'.format(field):
               mean(shuffle_metric_deltas[field]) for field in RISK_FIELDS},
        })
        state_rows.append(row)
        if state_index % 10 == 0 or state_index == len(states):
            print('processed {}/{} states'.format(state_index, len(states)),
                  flush=True)

    if max_reproduction_error > 1e-5 or original_argmax_mismatch:
        raise RuntimeError(
            '原策略复现失败: max_error={} argmax_mismatch={}'.format(
                max_reproduction_error, original_argmax_mismatch))
    write_csv(output / 'state_sensitivity.csv', state_rows)
    write_csv(output / 'shuffle_trials.csv', shuffle_rows)

    original_selection = {
        'states': len(state_rows),
        **{'mean_selected_{}_minus_candidate_mean'.format(field): mean(
            row['original_selected_{}_minus_candidate_mean'.format(field)]
            for row in state_rows) for field in RISK_FIELDS},
        'mean_within_state_spearman_probability_node_risk': mean(
            row['spearman_probability_node_risk'] for row in state_rows),
        'mean_within_state_spearman_probability_path_mean_risk': mean(
            row['spearman_probability_path_mean_risk'] for row in state_rows),
        'mean_within_state_spearman_probability_path_distance': mean(
            row['spearman_probability_path_distance'] for row in state_rows),
        'mean_within_state_spearman_path_distance_node_risk': mean(
            row['spearman_path_distance_node_risk'] for row in state_rows),
        'mean_within_state_spearman_path_distance_path_mean_risk': mean(
            row['spearman_path_distance_path_mean_risk'] for row in state_rows),
        'mean_within_state_spearman_node_risk_path_mean_risk': mean(
            row['spearman_node_risk_path_mean_risk'] for row in state_rows),
    }
    summary = {
        'status': 'COMPLETED', 'completed_utc': utc_now(),
        'checkpoint_unchanged': file_sha256(checkpoint) == protocol['checkpoint_sha256'],
        'model_parameter_sha256': model_sha256(model),
        'states': len(state_rows),
        'shuffle_trials': len(shuffle_rows),
        'original_policy_reproduction': {
            'passed': True,
            'max_probability_error': max_reproduction_error,
            'argmax_mismatch_count': len(original_argmax_mismatch),
        },
        'original_selection': original_selection,
        'zero_terrain': summarize_variant(state_rows, 'zero'),
        'state_mean_terrain': summarize_variant(state_rows, 'mean'),
        'shuffled_terrain': summarize_variant(state_rows, 'shuffle'),
        'interpretation_guardrails': [
            '这是同一批已访问状态上的输入敏感性，不是重新训练后的性能消融',
            '动作翻转证明模型使用该输入，但不自动证明使用方向正确或闭环收益改善',
            'ActionCandidate 的 path risk 没有作为 actor 的直接输入',
        ],
    }
    atomic_json(output / 'summary.json', summary)
    atomic_json(runner_path, {
        'status': 'COMPLETED', 'pid': __import__('os').getpid(),
        'finished_utc': utc_now()})
    print(json.dumps(summary, indent=2, ensure_ascii=False), flush=True)
    return 0


if __name__ == '__main__':
    try:
        sys.exit(main())
    except Exception as error:
        print('terrain sensitivity audit failed: {!r}'.format(error),
              file=sys.stderr, flush=True)
        raise
