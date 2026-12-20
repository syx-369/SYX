#!/usr/bin/env python3
"""创建独立 Goal-PPO-v3 权重；可从同一个 v1 backbone 做随机/预训练配对。"""

import argparse
import json
from pathlib import Path

import torch

from terrain_graph.goal_ppo_training_v3 import (
    load_goal_v1_backbone, make_goal_ppo_v3_trainer)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--goal-v1-checkpoint', required=True)
    parser.add_argument('--pretrained-map', default='')
    parser.add_argument('--output', required=True)
    parser.add_argument('--map-fusion', choices=('cross', 'mean', 'none'),
                        default='cross')
    parser.add_argument('--seed', type=int, default=4777)
    args = parser.parse_args()
    destination = Path(args.output).resolve()
    if destination.exists():
        raise FileExistsError('refusing to overwrite v3 checkpoint')
    if '/ppo_v3/' not in str(destination):
        raise ValueError('v3 checkpoint must live in an independent ppo_v3 directory')
    trainer = make_goal_ppo_v3_trainer(
        seed=args.seed, training=True, map_fusion=args.map_fusion)
    imported = load_goal_v1_backbone(
        trainer.model, args.goal_v1_checkpoint)
    pretraining = None
    if args.pretrained_map:
        checkpoint = torch.load(args.pretrained_map, map_location='cpu')
        trainer.model.load_pretrained_map(checkpoint)
        pretraining = str(Path(args.pretrained_map).resolve())
    metadata = {
        'initial_goal_v1': str(Path(args.goal_v1_checkpoint).resolve()),
        'imported_goal_parameters': imported,
        'pretrained_map': pretraining,
        'map_fusion': args.map_fusion,
        'seed': args.seed,
        'formal_result': False,
        'consumed_episodes': [],
        'trained_transitions': 0,
        'trained_decisions': 0,
        'rollout_updates': 0}
    trainer.save(str(destination), metadata)
    print(json.dumps({
        'checkpoint': str(destination),
        'map_pretraining': pretraining,
        'policy_hash': trainer.audit_state()['model_parameter_sha256'],
        'imported_goal_parameters': imported}, ensure_ascii=False))


if __name__ == '__main__':
    main()
