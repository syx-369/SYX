#!/usr/bin/env python3
"""用已有在线观测的启发式伪标签初始化目标条件 PPO actor。

只读原训练记录与 checkpoint；新模型写入独立目录。episode004 是留出集，
不参与梯度更新。此步骤是行为克隆初始化，不是 PPO 更新或真实成功率评估。
"""

import argparse
from copy import deepcopy
import hashlib
import json
from pathlib import Path
import random

import torch
import torch.nn.functional as F

from terrain_graph.goal_navigation import choose_goal_frontier
from terrain_graph.goal_ppo_training import make_goal_ppo_trainer
from terrain_graph.ppo_buffer import RolloutTransition
from terrain_graph.ppo_training_v2 import observation_tensors_v2


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def read_examples(root):
    examples = {}
    sources = {}
    for episode in sorted((root / 'train').glob('episode[0-9][0-9][0-9]')):
        rollout = episode / 'rollout.jsonl'
        decisions = episode / 'goal_decisions.jsonl'
        if not rollout.is_file() or not decisions.is_file():
            raise ValueError('缺少 rollout 或目标记录: {}'.format(episode))
        transitions = [RolloutTransition.from_dict(json.loads(line))
                       for line in rollout.read_text().splitlines() if line.strip()]
        goals = [json.loads(line)['goal_map_xy']
                 for line in decisions.read_text().splitlines() if line.strip()]
        if len(transitions) != len(goals):
            raise ValueError('rollout 与 goal_decisions 未严格对齐: {}'.format(episode))
        rows = []
        for transition, goal in zip(transitions, goals):
            observation = transition.observation
            if len(observation.candidates) < 2:
                continue
            choice = choose_goal_frontier(observation, *goal)
            label = next((i for i, candidate in enumerate(observation.candidates)
                          if candidate.node_id == choice.candidate.node_id), None)
            if label is None or observation.candidate_indices[label] != choice.candidate.node_index:
                raise ValueError('伪标签与合法动作掩码不一致: {}'.format(episode))
            rows.append((observation, label, transition.node_id))
        examples[episode.name] = rows
        sources[episode.name] = {'rollout_sha256': sha256(rollout),
                                 'goal_decisions_sha256': sha256(decisions),
                                 'all_transitions': len(transitions),
                                 'multi_candidate_examples': len(rows)}
    if len(examples) != 4 or any(not rows for rows in examples.values()):
        raise ValueError('只接受原始 4 回合、且每回合有 K>=2 数据')
    return examples, sources


def logits_for(trainer, observation):
    features, adjacency, candidates, paths = observation_tensors_v2(
        observation, trainer.device, trainer.config)
    logits, _ = trainer.model(features, adjacency,
                              observation.current_index, candidates, paths)
    return logits


def measure(trainer, examples):
    if not examples:
        raise ValueError('空评估集')
    trainer.model.eval()
    correct = 0
    loss = 0.0
    teacher_probability = 0.0
    with torch.no_grad():
        for observation, label, _ in examples:
            logits = logits_for(trainer, observation)
            if not torch.isfinite(logits).all():
                raise ValueError('actor logits 非有限值')
            correct += int(torch.argmax(logits).item() == label)
            loss += float(F.cross_entropy(logits.unsqueeze(0),
                                          torch.tensor([label])).item())
            teacher_probability += float(torch.softmax(logits, 0)[label].item())
    count = len(examples)
    return {'count': count, 'teacher_top1': correct / count,
            'teacher_probability': teacher_probability / count,
            'cross_entropy': loss / count}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--source-root', type=Path, required=True)
    parser.add_argument('--parent-checkpoint', type=Path, required=True)
    parser.add_argument('--output-root', type=Path, required=True)
    parser.add_argument('--epochs', type=int, default=12)
    parser.add_argument('--learning-rate', type=float, default=3e-4)
    parser.add_argument('--seed', type=int, default=4777)
    args = parser.parse_args()
    if args.epochs < 1 or not 0 < args.learning_rate <= 1e-2:
        raise ValueError('无效训练超参数')
    if args.output_root.exists() and any(args.output_root.iterdir()):
        raise FileExistsError('输出目录非空，不覆盖: {}'.format(args.output_root))
    examples, source_hashes = read_examples(args.source_root)
    heldout_name = 'episode004'
    train_rows = [row for name, rows in examples.items()
                  if name != heldout_name for row in rows]
    validation_rows = examples[heldout_name]
    trainer = make_goal_ppo_trainer(args.seed, training=True)
    parent_metadata = trainer.load(str(args.parent_checkpoint), load_optimizer=False)
    parent_hash = sha256(args.parent_checkpoint)
    before_train = measure(trainer, train_rows)
    before_validation = measure(trainer, validation_rows)
    optimizer = torch.optim.Adam(trainer.model.parameters(), lr=args.learning_rate)
    rng = random.Random(args.seed)
    best_state = None
    best_loss = float('inf')
    best_epoch = None
    history = []
    for epoch in range(1, args.epochs + 1):
        order = list(range(len(train_rows)))
        rng.shuffle(order)
        trainer.model.train()
        for start in range(0, len(order), 8):
            batch = order[start:start + 8]
            optimizer.zero_grad()
            for index in batch:
                observation, label, _ = train_rows[index]
                logits = logits_for(trainer, observation)
                loss = F.cross_entropy(logits.unsqueeze(0),
                                       torch.tensor([label]))
                if not torch.isfinite(loss):
                    raise ValueError('行为克隆损失非有限值')
                (loss / len(batch)).backward()
            norm = torch.nn.utils.clip_grad_norm_(trainer.model.parameters(), 1.0)
            if not torch.isfinite(norm):
                raise ValueError('行为克隆梯度非有限值')
            optimizer.step()
        train_metric = measure(trainer, train_rows)
        validation_metric = measure(trainer, validation_rows)
        history.append({'epoch': epoch, 'train': train_metric,
                        'validation': validation_metric})
        print('epoch', epoch, 'train_top1', round(train_metric['teacher_top1'], 3),
              'heldout_top1', round(validation_metric['teacher_top1'], 3), flush=True)
        if validation_metric['cross_entropy'] < best_loss:
            best_loss = validation_metric['cross_entropy']
            best_state = deepcopy(trainer.model.state_dict())
            best_epoch = epoch
    trainer.model.load_state_dict(best_state)
    after_train = measure(trainer, train_rows)
    after_validation = measure(trainer, validation_rows)
    # 同场景留出集只作为工程门禁，不能据此声称泛化或真实到达。
    qualified = (after_validation['teacher_top1'] >= 0.5 and
                 after_validation['teacher_top1'] >=
                 before_validation['teacher_top1'] + 0.2)
    audit = {
        'method': 'heuristic_pseudo_label_actor_warmstart',
        'not_ppo_update': True, 'not_gazebo_success_evidence': True,
        'parent_checkpoint': str(args.parent_checkpoint.resolve()),
        'parent_checkpoint_sha256': parent_hash,
        'parent_metadata': parent_metadata,
        'source_hashes': source_hashes,
        'training_episodes': [name for name in examples if name != heldout_name],
        'heldout_episode': heldout_name, 'seed': args.seed,
        'learning_rate': args.learning_rate, 'epochs': args.epochs,
        'selected_epoch': best_epoch,
        'before_train': before_train, 'before_heldout': before_validation,
        'after_train': after_train, 'after_heldout': after_validation,
        'history': history, 'offline_gate_passed': qualified,
    }
    args.output_root.mkdir(parents=True, exist_ok=True)
    audit_path = args.output_root / 'warmstart_audit.json'
    audit_path.write_text(json.dumps(audit, ensure_ascii=False, indent=2,
                                     sort_keys=True, allow_nan=False) + '\n')
    if qualified:
        trainer.update_count = 0
        trainer.rollout_update_count = 0
        checkpoint = args.output_root / 'checkpoints' / 'latest.pt'
        trainer.save(str(checkpoint), {
            'consumed_episodes': [], 'trained_transitions': 0,
            'trained_decisions': 0, 'rollout_updates': 0,
            'warmstart_audit': str(audit_path.resolve()),
            'parent_checkpoint_sha256': parent_hash})
        print('离线门禁通过；新 checkpoint:', checkpoint, flush=True)
    else:
        print('离线门禁未通过；未生成新 checkpoint', flush=True)
    return 0 if qualified else 2


if __name__ == '__main__':
    raise SystemExit(main())
