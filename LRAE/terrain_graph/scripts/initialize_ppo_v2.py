#!/usr/bin/env python3
"""从已冻结 v1 backbone 创建独立、带版本标记的 PPO-v2 初始 checkpoint。"""

import argparse
import hashlib
import json
from pathlib import Path

import torch
import yaml

from terrain_graph.drl_model_v2 import PathAwareGraphPointerActorCritic
from terrain_graph.ppo_training_v2 import PPOV2Config, PPOV2Trainer
from terrain_graph.ppo_training_v21 import PPOV21Trainer


PACKAGE = Path(__file__).resolve().parents[1]


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', required=True)
    parser.add_argument('--v1-checkpoint', required=True)
    parser.add_argument('--variant', choices=('v2', 'v21'), default='v2')
    args = parser.parse_args()
    output = Path(args.output).resolve()
    if output.exists():
        raise SystemExit('拒绝覆盖已有 v2 checkpoint: ' + str(output))
    v1_path = Path(args.v1_checkpoint).resolve()
    v1 = torch.load(str(v1_path), map_location='cpu')
    if v1.get('version') != 'Terrain-Graph-PPO-v1':
        raise ValueError('输入不是 Terrain-Graph-PPO-v1 checkpoint')
    base = yaml.safe_load(
        (PACKAGE / 'config/terrain_graph_drl_v0.yaml').read_text())
    config_name = ('terrain_graph_ppo_v21.yaml' if args.variant == 'v21'
                   else 'terrain_graph_ppo_v2.yaml')
    v2 = yaml.safe_load((PACKAGE / 'config' / config_name).read_text())
    torch.set_num_threads(1)
    torch.manual_seed(v2['ppo']['seed'])
    model = PathAwareGraphPointerActorCritic(
        5, **base['network'], path_hidden_dim=v2['network']['path_hidden_dim'])
    fresh_value_head = {
        name: value.detach().clone()
        for name, value in model.value_head.state_dict().items()}
    report = model.load_v1_backbone(v1['model_state'])
    # v2.1 改变了 reward 尺度；沿用旧 critic 会让初始 value 约 480，和新
    # return 严重不匹配。Actor/encoder 仍继承 v1，critic 按同一 seed 重新初始化。
    if args.variant == 'v21':
        model.value_head.load_state_dict(fresh_value_head)
    trainer_class = PPOV21Trainer if args.variant == 'v21' else PPOV2Trainer
    trainer = trainer_class(
        model, PPOV2Config(**v2['ppo']), training=True)
    metadata = {
        'initialized_from': str(v1_path),
        'v1_checkpoint_sha256': sha256(v1_path),
        'v1_model_parameter_sha256': v1.get('metadata', {}).get(
            'model_parameter_sha256'),
        'compatible_tensor_count': len(report['loaded']),
        'new_v2_tensors': list(report['missing']),
        'consumed_training_episodes': [],
        'trained_transitions': 0,
        'trained_decision_transitions': 0}
    metadata['variant'] = args.variant
    metadata['critic_initialization'] = (
        'fresh_seed4777_for_new_reward_scale'
        if args.variant == 'v21' else 'imported_v1')
    trainer.save(str(output), metadata)
    result = {
        'checkpoint': str(output), 'checkpoint_sha256': sha256(output),
        'audit': trainer.audit_state(), 'metadata': metadata}
    manifest = output.with_suffix('.initialization.json')
    temporary = manifest.with_suffix(manifest.suffix + '.tmp')
    temporary.write_text(json.dumps(
        result, indent=2, ensure_ascii=False, sort_keys=True) + '\n')
    temporary.replace(manifest)
    print(json.dumps(result, ensure_ascii=False, sort_keys=True))


if __name__ == '__main__':
    main()
