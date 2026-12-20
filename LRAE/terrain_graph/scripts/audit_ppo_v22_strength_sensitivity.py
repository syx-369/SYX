#!/usr/bin/env python3
"""在真实匹配评估状态上离线扫描PPO-v2.2路径代价强度。"""

import argparse
import json
import math
from pathlib import Path
import statistics

import torch
import yaml

from terrain_graph.drl_model_v22 import (
    PathCostAwareGraphPointerActorCritic)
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


def load_observations(summary_path):
    summary = json.loads(Path(summary_path).read_text())
    rows = []
    for episode in summary['episodes']:
        rollout = Path(episode['run_dir']) / 'rollout.jsonl'
        for line in rollout.read_text().splitlines():
            if not line.strip():
                continue
            transition = RolloutTransition.from_dict(json.loads(line))
            if len(transition.observation.candidates) < 2:
                continue
            rows.append({
                'source_policy': episode['policy'],
                'recorded_node_id': transition.node_id,
                'observation': transition.observation,
            })
    return rows


def summarize(model, config, rows, strength):
    model.path_cost_strength.fill_(float(strength))
    selected = []
    with torch.no_grad():
        for row in rows:
            observation = row['observation']
            features, adjacency, indices, paths = observation_tensors_v2(
                observation, 'cpu', config)
            logits, _ = model(
                features, adjacency, observation.current_index,
                indices, paths)
            probabilities = torch.softmax(logits, -1)
            action = int(probabilities.argmax())
            candidate = observation.candidates[action]
            costs = torch.sum(paths * model.path_cost_weights, dim=-1)
            entropy = float(-(probabilities * torch.log(
                probabilities.clamp_min(1e-12))).sum())
            selected.append({
                'source_policy': row['source_policy'],
                'node_id': candidate.node_id,
                'recorded_node_id': row['recorded_node_id'],
                'path_distance': candidate.path_distance,
                'path_mean_risk': candidate.path_mean_risk,
                'path_max_risk': candidate.path_max_risk,
                'path_integrated_risk': candidate.path_integrated_risk,
                'normalized_cost': float(costs[action]),
                'selected_minimum_cost': action == int(costs.argmin()),
                'max_probability': float(probabilities.max()),
                'normalized_entropy': entropy / math.log(len(probabilities)),
            })
    return selected


def aggregate(rows, reference):
    return {
        'states': len(rows),
        'action_flip_from_0.25': mean([
            row['node_id'] != ref['node_id']
            for row, ref in zip(rows, reference)]),
        'recorded_action_match_rate': mean([
            row['node_id'] == row['recorded_node_id'] for row in rows]),
        'selected_minimum_cost_rate': mean([
            row['selected_minimum_cost'] for row in rows]),
        'mean_max_probability': mean([
            row['max_probability'] for row in rows]),
        'mean_normalized_entropy': mean([
            row['normalized_entropy'] for row in rows]),
        'selected_path': {
            key: mean([row[key] for row in rows]) for key in (
                'path_distance', 'path_mean_risk', 'path_max_risk',
                'path_integrated_risk', 'normalized_cost')},
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--summary', required=True)
    parser.add_argument('--checkpoint', required=True)
    parser.add_argument('--output', required=True)
    parser.add_argument('--strengths', nargs='+', type=float,
                        default=(0.0, 0.1, 0.25, 0.5, 1.0, 2.0))
    args = parser.parse_args()

    base = yaml.safe_load(
        (PACKAGE / 'config/terrain_graph_drl_v0.yaml').read_text())
    v22 = yaml.safe_load(
        (PACKAGE / 'config/terrain_graph_ppo_v22.yaml').read_text())
    config = PPOV2Config(**v22['ppo'])
    model = PathCostAwareGraphPointerActorCritic(
        5, **base['network'],
        path_hidden_dim=v22['network']['path_hidden_dim'],
        path_cost_strength=v22['network']['path_cost_strength'],
        path_cost_weights=v22['network']['path_cost_weights'])
    checkpoint = torch.load(args.checkpoint, map_location='cpu')
    if checkpoint.get('version') != 'Terrain-Graph-PPO-v2.2':
        raise ValueError('checkpoint is not PPO-v2.2')
    model.load_state_dict(checkpoint['model_state'])
    model.eval()
    torch.set_num_threads(1)

    observations = load_observations(args.summary)
    by_strength = {
        strength: summarize(model, config, observations, strength)
        for strength in args.strengths}
    reference = by_strength.get(0.25)
    if reference is None:
        raise ValueError('strengths must include 0.25 as reference')
    variants = {}
    source_policies = sorted({row['source_policy'] for row in observations})
    for strength, rows in by_strength.items():
        variants[str(strength)] = {
            'all_states': aggregate(rows, reference),
            'by_source_policy': {
                policy: aggregate(
                    [row for row in rows
                     if row['source_policy'] == policy],
                    [row for row in reference
                     if row['source_policy'] == policy])
                for policy in source_policies},
        }
    result = {
        'version': 'Terrain-Graph-PPO-v2.2-strength-sensitivity-v1',
        'source_summary': str(Path(args.summary).resolve()),
        'source_checkpoint': str(Path(args.checkpoint).resolve()),
        'k_ge_2_states': len(observations),
        'interpretation_guardrail': (
            '固定真实状态上的离线反事实；不包含动作改变后的轨迹分布变化。'),
        'variants': variants,
    }
    write(args.output, result)
    print(json.dumps(result, ensure_ascii=False, sort_keys=True))


if __name__ == '__main__':
    main()
