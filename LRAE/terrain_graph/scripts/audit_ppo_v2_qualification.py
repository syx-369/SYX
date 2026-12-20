#!/usr/bin/env python3
"""PPO-v2/v2.1 短资格训练的数值、反事实与工程门禁审计。"""

import argparse
import csv
import dataclasses
import json
import math
from pathlib import Path
import statistics

import torch
import yaml

from terrain_graph.drl_model import GraphPointerActorCritic
from terrain_graph.drl_model_v2 import PathAwareGraphPointerActorCritic
from terrain_graph.drl_model_v22 import PathCostAwareGraphPointerActorCritic
from terrain_graph.drl_training import observation_tensors
from terrain_graph.ppo_buffer import RolloutTransition
from terrain_graph.ppo_training_v2 import PPOV2Config, observation_tensors_v2


PACKAGE = Path(__file__).resolve().parents[1]


def read(path):
    return json.loads(Path(path).read_text())


def write(path, value):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(path.suffix + '.tmp')
    temporary.write_text(json.dumps(
        value, indent=2, ensure_ascii=False, sort_keys=True,
        allow_nan=False) + '\n')
    temporary.replace(path)


def mean(values):
    return statistics.mean(values) if values else None


def policy_v2(model, observation, config):
    features, adjacency, candidates, paths = observation_tensors_v2(
        observation, 'cpu', config)
    with torch.no_grad():
        logits, _ = model(features, adjacency, observation.current_index,
                          candidates, paths)
    return torch.softmax(logits, -1).cpu()


def policy_v1(model, observation):
    features, adjacency, candidates = observation_tensors(observation, 'cpu')
    with torch.no_grad():
        logits, _ = model(features, adjacency, observation.current_index,
                          candidates)
    return torch.softmax(logits, -1).cpu()


def swap_path_risks(observation):
    donors = tuple(reversed(observation.candidates))
    candidates = tuple(dataclasses.replace(
        target,
        path_mean_risk=donor.path_mean_risk,
        path_max_risk=donor.path_max_risk,
        path_integrated_risk=donor.path_integrated_risk)
        for target, donor in zip(observation.candidates, donors))
    return dataclasses.replace(observation, candidates=candidates)


def zero_node_terrain(observation):
    features = tuple(tuple(
        0.0 if index == 4 else value
        for index, value in enumerate(row))
        for row in observation.node_features)
    return dataclasses.replace(observation, node_features=features)


def zero_path_features(observation, include_distance=False):
    candidates = tuple(dataclasses.replace(
        candidate,
        path_distance=(0.0 if include_distance else candidate.path_distance),
        path_mean_risk=0.0, path_max_risk=0.0,
        path_integrated_risk=0.0)
        for candidate in observation.candidates)
    return dataclasses.replace(observation, candidates=candidates)


def distance(a, b):
    return {
        'total_variation': float(.5 * torch.abs(a - b).sum()),
        'max_probability_change': float(torch.abs(a - b).max()),
        'action_flip': int(a.argmax() != b.argmax())}


def aggregate_counterfactual(rows, prefix):
    return {
        'states': len(rows),
        'action_flips': sum(row[prefix + '_action_flip'] for row in rows),
        'action_flip_rate': mean([
            row[prefix + '_action_flip'] for row in rows]),
        'mean_total_variation': mean([
            row[prefix + '_total_variation'] for row in rows]),
        'mean_max_probability_change': mean([
            row[prefix + '_max_probability_change'] for row in rows]),
        'max_total_variation': max(
            [row[prefix + '_total_variation'] for row in rows], default=0.)}


def window(rows):
    keys = ('reward', 'known_area_gain_m2', 'path_length_m',
            'area_per_path', 'terrain_cost_risk_m',
            'terrain_cost_per_path', 'failures', 'decision_transitions')
    return {key: mean([float(row[key]) for row in rows]) for key in keys}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--root', required=True)
    parser.add_argument('--checkpoint')
    parser.add_argument('--v1-checkpoint', required=True)
    parser.add_argument('--output', required=True)
    parser.add_argument(
        '--variant', choices=('v2', 'v21', 'v22'), default='v2')
    args = parser.parse_args()
    root = Path(args.root).resolve()
    checkpoint = (Path(args.checkpoint).resolve() if args.checkpoint
                  else root / 'checkpoints/latest.pt')
    base = yaml.safe_load(
        (PACKAGE / 'config/terrain_graph_drl_v0.yaml').read_text())
    config_name = {
        'v2': 'terrain_graph_ppo_v2.yaml',
        'v21': 'terrain_graph_ppo_v21.yaml',
        'v22': 'terrain_graph_ppo_v22.yaml'}[args.variant]
    checkpoint_version = {
        'v2': 'Terrain-Graph-PPO-v2',
        'v21': 'Terrain-Graph-PPO-v2.1',
        'v22': 'Terrain-Graph-PPO-v2.2'}[args.variant]
    policy_name = {'v2': 'v2', 'v21': 'v2.1', 'v22': 'v2.2'}[args.variant]
    v2_yaml = yaml.safe_load((PACKAGE / 'config' / config_name).read_text())
    config = PPOV2Config(**v2_yaml['ppo'])
    no_terrain_config = dataclasses.replace(config, use_terrain_features=False)
    torch.set_num_threads(1)

    v2_state = torch.load(str(checkpoint), map_location='cpu')
    if v2_state.get('version') != checkpoint_version:
        raise ValueError('资格 checkpoint 不是 PPO-{}'.format(policy_name))
    network = v2_yaml['network']
    if args.variant == 'v22':
        v2 = PathCostAwareGraphPointerActorCritic(
            5, **base['network'],
            path_hidden_dim=network['path_hidden_dim'],
            path_cost_strength=network['path_cost_strength'],
            path_cost_weights=network['path_cost_weights'])
    else:
        v2 = PathAwareGraphPointerActorCritic(
            5, **base['network'],
            path_hidden_dim=network['path_hidden_dim'])
    v2.load_state_dict(v2_state['model_state'])
    v2.eval()
    v1_state = torch.load(args.v1_checkpoint, map_location='cpu')
    if v1_state.get('version') != 'Terrain-Graph-PPO-v1':
        raise ValueError('对照 checkpoint 不是 PPO-v1')
    v1 = GraphPointerActorCritic(5, **base['network'])
    v1.load_state_dict(v1_state['model_state'])
    v1.eval()

    updates = [read(path) for path in sorted((root / 'updates').glob(
        'update_*.json'))]
    update_metrics = [item['metrics'] for item in updates]
    numeric_values = [value for metrics in update_metrics
                      for value in metrics.values()
                      if isinstance(value, (int, float))]
    numerical = {
        'updates': len(updates),
        'all_metrics_finite': all(math.isfinite(value)
                                  for value in numeric_values),
        'max_value_loss': max(m['value_loss'] for m in update_metrics),
        'last_value_loss': update_metrics[-1]['value_loss'],
        'max_grad_norm_before_clipping': max(
            m['grad_norm'] for m in update_metrics),
        'max_approx_kl': max(m['approx_kl'] for m in update_metrics),
        'max_clip_fraction': max(m['clip_fraction'] for m in update_metrics),
        'path_encoder_total_update_l2': sum(
            m['path_encoder_parameter_delta_l2'] for m in update_metrics),
        'path_encoder_update_each_rollout': [
            m['path_encoder_parameter_delta_l2'] for m in update_metrics],
        'explained_variance_each_rollout': [
            m['explained_variance'] for m in update_metrics]}

    observations = []
    outcomes = {}
    reward_rows = []
    reward_episode_counts = {}
    for directory in sorted((root / 'train').glob('train*')):
        rollout = directory / 'rollout.jsonl'
        if rollout.exists():
            for line in rollout.read_text().splitlines():
                if not line.strip():
                    continue
                transition = RolloutTransition.from_dict(json.loads(line))
                if len(transition.observation.candidates) >= 2:
                    observations.append(transition.observation)
        transition_csv = directory / 'transitions.csv'
        if transition_csv.exists():
            for row in csv.DictReader(transition_csv.open()):
                outcomes[row['outcome']] = outcomes.get(row['outcome'], 0) + 1
                components = {
                    key: float(row[key]) for key in (
                        'area_reward', 'distance_penalty', 'terrain_penalty',
                        'failure_penalty', 'success_bonus')}
                reward = float(row['reward'])
                reward_rows.append({
                    'episode': directory.name,
                    'reward': reward,
                    **components,
                    'reconciliation_error': abs(
                        reward - sum(components.values()))})
                if components['success_bonus'] != 0.:
                    reward_episode_counts[directory.name] = (
                        reward_episode_counts.get(directory.name, 0) + 1)

    rows = []
    normalized_entropies = []
    maximum_probabilities = []
    for observation in observations:
        full = policy_v2(v2, observation, config)
        zero = policy_v2(v2, observation, no_terrain_config)
        zero_node = policy_v2(v2, zero_node_terrain(observation), config)
        zero_path_risk = policy_v2(
            v2, zero_path_features(observation), config)
        zero_all_path = policy_v2(
            v2, zero_path_features(observation, include_distance=True), config)
        swapped_observation = swap_path_risks(observation)
        swapped = policy_v2(v2, swapped_observation, config)
        v1_original = policy_v1(v1, observation)
        v1_swapped = policy_v1(v1, swapped_observation)
        full_zero = distance(full, zero)
        full_zero_node = distance(full, zero_node)
        full_zero_path_risk = distance(full, zero_path_risk)
        full_zero_all_path = distance(full, zero_all_path)
        full_swap = distance(full, swapped)
        v1_swap = distance(v1_original, v1_swapped)
        rows.append({
            **{'v2_zero_' + key: value for key, value in full_zero.items()},
            **{'v2_zero_node_' + key: value
               for key, value in full_zero_node.items()},
            **{'v2_zero_path_risk_' + key: value
               for key, value in full_zero_path_risk.items()},
            **{'v2_zero_all_path_' + key: value
               for key, value in full_zero_all_path.items()},
            **{'v2_swap_' + key: value for key, value in full_swap.items()},
            **{'v1_swap_' + key: value for key, value in v1_swap.items()}})
        entropy = float(-(full * torch.log(full.clamp_min(1e-12))).sum())
        normalized_entropies.append(entropy / math.log(len(full)))
        maximum_probabilities.append(float(full.max()))

    counterfactual = {
        'real_k_ge_2_states': len(observations),
        'v2_zero_all_terrain': aggregate_counterfactual(rows, 'v2_zero'),
        'v2_zero_node_terrain_only': aggregate_counterfactual(
            rows, 'v2_zero_node'),
        'v2_zero_path_risk_only': aggregate_counterfactual(
            rows, 'v2_zero_path_risk'),
        'v2_zero_all_path_features': aggregate_counterfactual(
            rows, 'v2_zero_all_path'),
        'v2_swap_path_risk_only': aggregate_counterfactual(rows, 'v2_swap'),
        'v1_swap_path_risk_only': aggregate_counterfactual(rows, 'v1_swap'),
        'final_policy': {
            'mean_normalized_entropy': mean(normalized_entropies),
            'mean_max_probability': mean(maximum_probabilities),
            'fraction_max_probability_above_0_95': mean([
                value > .95 for value in maximum_probabilities])}}

    summaries = read(root / 'training_episode_summaries.json')
    usable = [row for row in summaries if row['transitions'] > 0
              and row['path_length_m'] > 0]
    window_size = min(10, len(usable) // 2)
    early, late = usable[:window_size], usable[-window_size:]
    early_summary, late_summary = window(early), window(late)
    trends = {
        'usable_episodes': len(usable), 'window_size': window_size,
        'early': early_summary, 'late': late_summary,
        'late_minus_early': {
            key: late_summary[key] - early_summary[key]
            for key in early_summary}}
    reward_audit = {
        'transitions': len(reward_rows),
        'component_sums': {
            key: sum(row[key] for row in reward_rows) for key in (
                'area_reward', 'distance_penalty', 'terrain_penalty',
                'failure_penalty', 'success_bonus', 'reward')},
        'max_reward_reconciliation_error': max(
            [row['reconciliation_error'] for row in reward_rows], default=0.),
        'episodes_with_success_bonus': len(reward_episode_counts),
        'max_success_bonus_count_per_episode': max(
            reward_episode_counts.values(), default=0),
        'episodes_with_repeated_success_bonus': sorted(
            episode for episode, count in reward_episode_counts.items()
            if count > 1)}
    progress = read(root / 'progress.json')
    gates = {
        'training_complete': progress['status'] == 'TRAINING_COMPLETE',
        'action_mask_zero': progress['action_mask_violations'] == 0,
        'all_update_metrics_finite': numerical['all_metrics_finite'],
        'path_encoder_updated':
            numerical['path_encoder_total_update_l2'] > 1e-3,
        'real_path_risk_sensitivity': (
            counterfactual['v2_swap_path_risk_only']['mean_total_variation']
            > .005 and
            counterfactual['v2_swap_path_risk_only']['mean_total_variation']
            > counterfactual['v1_swap_path_risk_only']['mean_total_variation']
            + .005),
        'no_severe_policy_collapse': (
            counterfactual['final_policy']
            ['fraction_max_probability_above_0_95'] < .5 and
            counterfactual['final_policy']['mean_normalized_entropy'] > .2),
        'path_efficiency_not_collapsed': (
            late_summary['area_per_path'] >=
            .8 * early_summary['area_per_path']),
        'terrain_cost_per_path_not_worse': (
            late_summary['terrain_cost_per_path'] <=
            1.05 * early_summary['terrain_cost_per_path']),
        'reward_components_reconcile': (
            reward_audit['max_reward_reconciliation_error'] < 1e-6),
        'success_bonus_not_repeated': (
            args.variant not in ('v21', 'v22') or
            reward_audit['max_success_bonus_count_per_episode'] <= 1)}
    result = {
        'version': 'Terrain-Graph-PPO-{}-qualification-audit-v1'.format(
            policy_name),
        'variant': args.variant,
        'checkpoint': str(checkpoint), 'progress': progress,
        'numerical': numerical, 'counterfactual': counterfactual,
        'episode_trends': trends, 'reward_audit': reward_audit,
        'outcomes': outcomes,
        'gates': gates, 'passed': all(gates.values()),
        'interpretation': (
            '离线门禁通过仅授权冻结匹配评估，不代表 PPO-{} 已优于对照。'
            .format(policy_name))}
    write(args.output, result)
    print(json.dumps(result, ensure_ascii=False, sort_keys=True))
    return 0 if result['passed'] else 2


if __name__ == '__main__':
    raise SystemExit(main())
