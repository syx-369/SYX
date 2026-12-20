#!/usr/bin/env python3
"""从冻结 PPO-v2.1 创建独立 PPO-v2.2 初始 checkpoint。"""

import argparse
import hashlib
import json
from pathlib import Path

import torch
import yaml

from terrain_graph.drl_model_v22 import PathCostAwareGraphPointerActorCritic
from terrain_graph.ppo_training_v2 import PPOV2Config
from terrain_graph.ppo_training_v22 import PPOV22Trainer


PACKAGE = Path(__file__).resolve().parents[1]


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', required=True)
    parser.add_argument('--v21-checkpoint', required=True)
    args = parser.parse_args()
    output = Path(args.output).resolve()
    if output.exists():
        raise SystemExit('拒绝覆盖已有 v2.2 checkpoint: ' + str(output))
    source = Path(args.v21_checkpoint).resolve()
    state = torch.load(str(source), map_location='cpu')
    if state.get('version') != 'Terrain-Graph-PPO-v2.1':
        raise ValueError('输入不是 Terrain-Graph-PPO-v2.1 checkpoint')
    base = yaml.safe_load(
        (PACKAGE / 'config/terrain_graph_drl_v0.yaml').read_text())
    values = yaml.safe_load(
        (PACKAGE / 'config/terrain_graph_ppo_v22.yaml').read_text())
    torch.set_num_threads(1)
    torch.manual_seed(values['ppo']['seed'])
    network = values['network']
    model = PathCostAwareGraphPointerActorCritic(
        5, **base['network'],
        path_hidden_dim=network['path_hidden_dim'],
        path_cost_strength=network['path_cost_strength'],
        path_cost_weights=network['path_cost_weights'])
    report = model.load_v21_model(state['model_state'])
    trainer = PPOV22Trainer(
        model, PPOV2Config(**values['ppo']), training=True)
    metadata = {
        'initialized_from': str(source),
        'v21_checkpoint_sha256': sha256(source),
        'compatible_tensor_count': len(report['loaded']),
        'new_v22_tensors': list(report['missing']),
        'path_cost_strength': network['path_cost_strength'],
        'path_cost_weights': network['path_cost_weights'],
        'consumed_training_episodes': [],
        'trained_transitions': 0,
        'trained_decision_transitions': 0,
        'optimizer_initialization': 'fresh_for_v22_actor'}
    trainer.save(str(output), metadata)
    result = {
        'checkpoint': str(output), 'checkpoint_sha256': sha256(output),
        'audit': trainer.audit_state(), 'metadata': metadata}
    manifest = output.with_suffix('.initialization.json')
    temporary = manifest.with_suffix(manifest.suffix + '.tmp')
    temporary.write_text(json.dumps(
        result, ensure_ascii=False, indent=2, sort_keys=True) + '\n')
    temporary.replace(manifest)
    print(json.dumps(result, ensure_ascii=False, sort_keys=True))


if __name__ == '__main__':
    main()
