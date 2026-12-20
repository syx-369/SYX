#!/usr/bin/env python3
"""PPO-v2 在启动 Gazebo 前必须通过的可复现离线门禁。"""

import argparse
import dataclasses
import json
from pathlib import Path
import tempfile

import torch

from terrain_graph.drl_model import GraphPointerActorCritic
from terrain_graph.drl_model_v2 import PathAwareGraphPointerActorCritic
from terrain_graph.drl_model_v22 import PathCostAwareGraphPointerActorCritic
from terrain_graph.drl_observation import (
    ObservationConfig, PolicyEdge, PolicyNode, build_observation)
from terrain_graph.drl_training import observation_tensors
from terrain_graph.ppo_training import PPOConfig, PPOTrainer
from terrain_graph.ppo_training_v2 import (
    PPOV2Config, PPOV2Trainer, observation_tensors_v2)
from terrain_graph.ppo_training_v22 import PPOV22Trainer


def make_observation(left_risk=.1, right_risk=.8, extra_nodes=0):
    # 两个主要候选的节点特征和图结构对称，只有路径风险不同。
    nodes = [
        PolicyNode(0, 0, 0, 0, .2, True),
        PolicyNode(1, 1, 0, .8, .2, False),
        PolicyNode(2, 1, 0, .8, .2, False)]
    edges = [
        PolicyEdge(0, 1, 1., left_risk, left_risk, True),
        PolicyEdge(0, 2, 1., right_risk, right_risk, True)]
    for offset in range(extra_nodes):
        node_id = 10 + offset
        nodes.append(PolicyNode(
            node_id, 2 + offset, 0, .8, .2, False))
        edges.append(PolicyEdge(0, node_id, 1., .2, .2, True))
    return build_observation(nodes, edges, (0, 0), ObservationConfig())


def probabilities_v2(model, observation, config):
    features, adjacency, indices, paths = observation_tensors_v2(
        observation, 'cpu', config)
    logits, _ = model(features, adjacency, observation.current_index,
                      indices, paths)
    return torch.softmax(logits, -1)


def probabilities_v1(model, observation):
    features, adjacency, indices = observation_tensors(observation, 'cpu')
    logits, _ = model(features, adjacency, observation.current_index, indices)
    return torch.softmax(logits, -1)


def zero_terrain(observation):
    features = tuple(tuple(
        0.0 if column == 4 else value for column, value in enumerate(row))
        for row in observation.node_features)
    candidates = tuple(dataclasses.replace(
        candidate, terrain_risk=0., path_mean_risk=0., path_max_risk=0.,
        path_integrated_risk=0.) for candidate in observation.candidates)
    return dataclasses.replace(
        observation, node_features=features, candidates=candidates)


def train_micro_graph(model, config, steps=400):
    optimizer = torch.optim.Adam(model.parameters(), lr=1e-2)
    observations = (
        (make_observation(.1, .8), 0),
        (make_observation(.8, .1), 1))
    first_loss = None
    for _ in range(steps):
        loss = 0.
        for observation, target in observations:
            probability = probabilities_v2(model, observation, config)
            loss = loss - torch.log(probability[target] + 1e-12)
        loss = loss / len(observations)
        if first_loss is None:
            first_loss = float(loss.detach())
        optimizer.zero_grad()
        loss.backward()
        optimizer.step()
    return first_loss, float(loss.detach())


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', required=True)
    parser.add_argument('--variant', choices=('v2', 'v22'), default='v2')
    args = parser.parse_args()
    torch.set_num_threads(1)
    torch.manual_seed(4777)
    config = PPOV2Config()
    model = (PathCostAwareGraphPointerActorCritic(5)
             if args.variant == 'v22'
             else PathAwareGraphPointerActorCritic(5))
    trainer = (PPOV22Trainer(model, config) if args.variant == 'v22'
               else PPOV2Trainer(model, config))
    gates = {}

    shapes = {}
    alignment = True
    for k in (1, 2, 5):
        observation = make_observation(extra_nodes=max(0, k - 2))
        if k == 1:
            observation = dataclasses.replace(
                observation,
                candidate_indices=observation.candidate_indices[:1],
                candidates=observation.candidates[:1])
        _, _, indices, paths = observation_tensors_v2(
            observation, 'cpu', config)
        shapes[str(k)] = list(paths.shape)
        alignment &= indices.tolist() == [
            candidate.node_index for candidate in observation.candidates]
    gates['candidate_alignment_and_variable_k'] = {
        'passed': alignment and shapes == {
            '1': [1, 4], '2': [2, 4], '5': [5, 4]},
        'shapes': shapes}

    observation = make_observation(extra_nodes=3)
    legal = {candidate.node_id for candidate in observation.candidates}
    selected = [trainer.select_action(observation).node_id
                for _ in range(1000)]
    gates['action_mask_1000_samples'] = {
        'passed': set(selected).issubset(legal),
        'legal_ids': sorted(legal), 'selected_ids': sorted(set(selected))}

    with tempfile.TemporaryDirectory() as directory:
        checkpoint = directory + '/v1.pt'
        PPOTrainer(GraphPointerActorCritic(5), PPOConfig()).save(checkpoint)
        rejected = False
        try:
            trainer.load(checkpoint)
        except ValueError as error:
            rejected = ('not a PPO-v2.2 checkpoint' in str(error)
                        if args.variant == 'v22'
                        else 'not a PPO-v2 checkpoint' in str(error))
    gates['v1_checkpoint_rejected'] = {'passed': rejected}

    initial_loss, final_loss = train_micro_graph(model, config)
    original = make_observation(.1, .8)
    swapped = make_observation(.8, .1)
    full_original = probabilities_v2(model, original, config).detach()
    full_swapped = probabilities_v2(model, swapped, config).detach()
    rank_follows_swap = (int(full_original.argmax()) == 0 and
                         int(full_swapped.argmax()) == 1)
    gates['fixed_graph_overfit'] = {
        'passed': final_loss < .05 and final_loss < initial_loss * .1,
        'initial_loss': initial_loss, 'final_loss': final_loss}
    gates['risk_swap_ranking'] = {
        'passed': rank_follows_swap,
        'original_probabilities': full_original.tolist(),
        'swapped_probabilities': full_swapped.tolist()}

    # v1 完全看不到 candidate path；同一节点图上交换路径风险应严格不变。
    torch.manual_seed(4777)
    v1 = GraphPointerActorCritic(5)
    v1_original = probabilities_v1(v1, original).detach()
    v1_swapped = probabilities_v1(v1, swapped).detach()
    v1_delta = float(torch.abs(v1_original - v1_swapped).max())
    zeroed = zero_terrain(original)
    full_zeroed = probabilities_v2(model, zeroed, config).detach()
    full_zero_delta = float(torch.abs(full_original - full_zeroed).max())
    full_swap_delta = float(torch.abs(full_original - full_swapped).max())
    gates['terrain_counterfactual_sensitivity'] = {
        'passed': (v1_delta < 1e-8 and full_swap_delta > .5 and
                   full_zero_delta > .2),
        'v1_path_risk_swap_max_probability_delta': v1_delta,
        'v2_path_risk_swap_max_probability_delta': full_swap_delta,
        'v2_zero_terrain_max_probability_delta': full_zero_delta,
        'v2_zero_terrain_probabilities': full_zeroed.tolist()}

    result = {
        'version': 'Terrain-Graph-PPO-{}-offline-gate-v1'.format(
            'v2.2' if args.variant == 'v22' else 'v2'),
        'passed': all(gate['passed'] for gate in gates.values()),
        'gates': gates,
        'limitations': [
            '固定小图只证明网络具备使用路径风险的能力，不代表真实策略收益。',
            '真实 Gazebo 路径与 terrain 指标仍须由后续冒烟和短训练验证。']}
    path = Path(args.output)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(path.suffix + '.tmp')
    temporary.write_text(json.dumps(
        result, indent=2, ensure_ascii=False, sort_keys=True) + '\n')
    temporary.replace(path)
    print(json.dumps(result, ensure_ascii=False, sort_keys=True))
    return 0 if result['passed'] else 2


if __name__ == '__main__':
    raise SystemExit(main())
