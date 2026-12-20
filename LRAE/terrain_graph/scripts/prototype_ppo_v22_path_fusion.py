#!/usr/bin/env python3
"""在真实 PPO-v2.1 状态上离线筛选 v2.2 显式路径代价 logit。"""

import argparse
import dataclasses
import json
import math
from pathlib import Path
import statistics

import torch
import yaml

from terrain_graph.drl_model_v2 import PathAwareGraphPointerActorCritic
from terrain_graph.ppo_buffer import RolloutTransition
from terrain_graph.ppo_training_v2 import PPOV2Config, observation_tensors_v2


PACKAGE = Path(__file__).resolve().parents[1]


def mean(values):
    return statistics.mean(values) if values else None


def write(path, value):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(path.suffix + '.tmp')
    temporary.write_text(json.dumps(
        value, ensure_ascii=False, indent=2, sort_keys=True,
        allow_nan=False) + '\n')
    temporary.replace(path)


def swap_path_risks(observation):
    donors = tuple(reversed(observation.candidates))
    candidates = tuple(dataclasses.replace(
        target,
        path_mean_risk=donor.path_mean_risk,
        path_max_risk=donor.path_max_risk,
        path_integrated_risk=donor.path_integrated_risk)
        for target, donor in zip(observation.candidates, donors))
    return dataclasses.replace(observation, candidates=candidates)


def logits_and_paths(model, observation, config):
    features, adjacency, candidates, paths = observation_tensors_v2(
        observation, 'cpu', config)
    with torch.no_grad():
        logits, _ = model(features, adjacency, observation.current_index,
                          candidates, paths)
    return logits, paths


def path_cost(paths):
    # 与 Terrain A* 的风险侧重点一致，并给距离一个较弱的效率先验。
    return (0.25 * paths[:, 0] + 2.0 * paths[:, 1]
            + paths[:, 2] + 0.5 * paths[:, 3])


def probabilities(logits, paths, strength):
    costs = path_cost(paths)
    adjusted = logits - float(strength) * (costs - costs.mean())
    return torch.softmax(adjusted, -1), costs


def tv(a, b):
    return float(0.5 * torch.abs(a - b).sum())


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--root', required=True)
    parser.add_argument('--checkpoint', required=True)
    parser.add_argument('--output', required=True)
    parser.add_argument('--strengths', nargs='+', type=float,
                        default=(0., .25, .5, 1., 2.))
    args = parser.parse_args()
    root = Path(args.root).resolve()

    base = yaml.safe_load(
        (PACKAGE / 'config/terrain_graph_drl_v0.yaml').read_text())
    v21_yaml = yaml.safe_load(
        (PACKAGE / 'config/terrain_graph_ppo_v21.yaml').read_text())
    config = PPOV2Config(**v21_yaml['ppo'])
    model = PathAwareGraphPointerActorCritic(
        5, **base['network'],
        path_hidden_dim=v21_yaml['network']['path_hidden_dim'])
    state = torch.load(args.checkpoint, map_location='cpu')
    if state.get('version') != 'Terrain-Graph-PPO-v2.1':
        raise ValueError('checkpoint is not PPO-v2.1')
    model.load_state_dict(state['model_state'])
    model.eval()
    torch.set_num_threads(1)

    observations = []
    for rollout in sorted((root / 'train').glob('train*/rollout.jsonl')):
        for line in rollout.read_text().splitlines():
            if not line.strip():
                continue
            observation = RolloutTransition.from_dict(
                json.loads(line)).observation
            if len(observation.candidates) >= 2:
                observations.append(observation)

    prepared = []
    for observation in observations:
        logits, paths = logits_and_paths(model, observation, config)
        swapped_logits, swapped_paths = logits_and_paths(
            model, swap_path_risks(observation), config)
        baseline = torch.softmax(logits, -1)
        prepared.append((observation, baseline, logits, paths,
                         swapped_logits, swapped_paths))

    variants = {}
    for strength in args.strengths:
        rows = []
        for observation, baseline, logits, paths, swapped_logits, \
                swapped_paths in prepared:
            current, costs = probabilities(logits, paths, strength)
            swapped, _ = probabilities(
                swapped_logits, swapped_paths, strength)
            selected = int(current.argmax())
            candidate = observation.candidates[selected]
            entropy = float(-(current * torch.log(
                current.clamp_min(1e-12))).sum())
            rows.append({
                'baseline_flip': int(current.argmax() != baseline.argmax()),
                'baseline_tv': tv(current, baseline),
                'swap_flip': int(current.argmax() != swapped.argmax()),
                'swap_tv': tv(current, swapped),
                'normalized_entropy': entropy / math.log(len(current)),
                'max_probability': float(current.max()),
                'selected_cost': float(costs[selected]),
                'selected_distance_m': candidate.path_distance,
                'selected_mean_risk': candidate.path_mean_risk,
                'selected_max_risk': candidate.path_max_risk,
                'selected_integrated_risk': candidate.path_integrated_risk})
        variants[str(strength)] = {
            'states': len(rows),
            'change_from_v21': {
                'action_flip_rate': mean([row['baseline_flip'] for row in rows]),
                'mean_total_variation': mean([row['baseline_tv'] for row in rows])},
            'path_risk_swap': {
                'action_flip_rate': mean([row['swap_flip'] for row in rows]),
                'mean_total_variation': mean([row['swap_tv'] for row in rows]),
                'max_total_variation': max(
                    [row['swap_tv'] for row in rows], default=0.)},
            'policy': {
                'mean_normalized_entropy': mean(
                    [row['normalized_entropy'] for row in rows]),
                'mean_max_probability': mean(
                    [row['max_probability'] for row in rows]),
                'fraction_max_probability_above_0_95': mean([
                    row['max_probability'] > .95 for row in rows])},
            'selected_path': {
                key: mean([row[key] for row in rows]) for key in (
                    'selected_cost', 'selected_distance_m',
                    'selected_mean_risk', 'selected_max_risk',
                    'selected_integrated_risk')}}
    result = {
        'version': 'Terrain-Graph-PPO-v2.2-path-fusion-prototype-v1',
        'source_checkpoint': str(Path(args.checkpoint).resolve()),
        'real_k_ge_2_states': len(observations),
        'cost_formula': (
            '0.25*distance_norm + 2*mean_risk + max_risk '
            '+ 0.5*integrated_risk_norm'),
        'variants': variants}
    write(args.output, result)
    print(json.dumps(result, ensure_ascii=False, sort_keys=True))


if __name__ == '__main__':
    main()
