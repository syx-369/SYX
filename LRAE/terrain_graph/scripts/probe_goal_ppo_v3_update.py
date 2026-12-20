#!/usr/bin/env python3
"""在已冻结的 on-policy rollout 上比较 PPO-v3 更新强度；不运行仿真。"""

import argparse
from dataclasses import replace
import hashlib
import json
import math
from pathlib import Path

import numpy as np

from terrain_graph.goal_ppo_training_v3 import make_goal_ppo_v3_trainer
from terrain_graph.ppo_buffer import RolloutBuffer, RolloutTransition


def sha256(path):
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(block)
    return digest.hexdigest()


def read_rollouts(paths):
    transitions = []
    for path in paths:
        for line in path.read_text(encoding='utf-8').splitlines():
            if line.strip():
                transitions.append(RolloutTransition.from_dict(json.loads(line)))
    return transitions


def probabilities(trainer, observations):
    return [np.asarray(trainer.select_action(obs, deterministic=True).probabilities,
                       dtype=np.float64) for obs in observations]


def compare(before, after):
    rows = []
    for p, q in zip(before, after):
        k = len(p)
        if k < 2:
            continue
        p = np.maximum(p, 1e-12)
        q = np.maximum(q, 1e-12)
        p /= p.sum()
        q /= q.sum()
        rows.append({
            'k': k,
            'before_entropy_norm': float(-(p * np.log(p)).sum() / math.log(k)),
            'after_entropy_norm': float(-(q * np.log(q)).sum() / math.log(k)),
            'before_max_probability': float(p.max()),
            'after_max_probability': float(q.max()),
            'kl_before_to_after': float((p * (np.log(p) - np.log(q))).sum()),
            'total_variation': float(0.5 * np.abs(p - q).sum()),
            'argmax_changed': bool(p.argmax() != q.argmax()),
        })
    return {
        'multi_candidate_states': len(rows),
        'before_entropy_norm': float(np.mean([r['before_entropy_norm'] for r in rows])),
        'after_entropy_norm': float(np.mean([r['after_entropy_norm'] for r in rows])),
        'before_max_probability': float(np.mean([r['before_max_probability'] for r in rows])),
        'after_max_probability': float(np.mean([r['after_max_probability'] for r in rows])),
        'kl_before_to_after': float(np.mean([r['kl_before_to_after'] for r in rows])),
        'total_variation': float(np.mean([r['total_variation'] for r in rows])),
        'argmax_changed': sum(r['argmax_changed'] for r in rows),
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--initial-checkpoint', type=Path, required=True)
    parser.add_argument('--rollout', type=Path, action='append', required=True)
    parser.add_argument('--probe-rollout', type=Path, required=True)
    parser.add_argument('--output-dir', type=Path, required=True)
    args = parser.parse_args()
    if args.output_dir.exists() and any(args.output_dir.iterdir()):
        raise SystemExit('拒绝覆盖已有结果目录: ' + str(args.output_dir))
    transitions = read_rollouts(args.rollout)
    probe = read_rollouts([args.probe_rollout])
    train_observations = [t.observation for t in transitions]
    probe_observations = [t.observation for t in probe]
    reference = make_goal_ppo_v3_trainer(training=False)
    reference.load(str(args.initial_checkpoint), load_optimizer=False)
    digest = reference.audit_state()['model_parameter_sha256']
    if any(t.policy_hash != digest for t in transitions):
        raise SystemExit('rollout 与初始模型的参数哈希不一致，不允许离线更新')
    before_train = probabilities(reference, train_observations)
    before_probe = probabilities(reference, probe_observations)
    trials = (
        ('original_lr3e-4_epoch4_mb8_vc05', 3e-4, 4, 8, 0.5),
        ('lr1e-4_epoch1_mb32_vc05', 1e-4, 1, 32, 0.5),
        ('lr3e-5_epoch2_mb32_vc05', 3e-5, 2, 32, 0.5),
        ('lr3e-5_epoch1_mb35_vc05', 3e-5, 1, 35, 0.5),
        ('lr1e-4_epoch2_mb16_vc01', 1e-4, 2, 16, 0.01),
        ('lr1e-4_epoch1_mb16_vc02', 1e-4, 1, 16, 0.02),
    )
    output = {
        'purpose': 'PPO-v3 on-policy 离线更新强度诊断；非导航成功率评估',
        'initial_checkpoint': str(args.initial_checkpoint.resolve()),
        'initial_checkpoint_sha256': sha256(args.initial_checkpoint),
        'initial_parameter_sha256': digest,
        'rollouts': [str(path.resolve()) for path in args.rollout],
        'probe_rollout': str(args.probe_rollout.resolve()),
        'transitions': len(transitions),
        'decision_transitions': sum(len(t.observation.candidates) >= 2 for t in transitions),
        'trials': {},
    }
    args.output_dir.mkdir(parents=True, exist_ok=True)
    for name, learning_rate, epochs, minibatch_size, value_coef in trials:
        trainer = make_goal_ppo_v3_trainer(training=True)
        trainer.load(str(args.initial_checkpoint), load_optimizer=False)
        trainer.config = replace(trainer.config, learning_rate=learning_rate,
                                 ppo_epochs=epochs, minibatch_size=minibatch_size,
                                 value_coef=value_coef)
        for group in trainer.optimizer.param_groups:
            group['lr'] = learning_rate
        buffer = RolloutBuffer()
        for transition in transitions:
            buffer.add(transition)
        update = trainer.update_rollout(buffer)
        result = {
            'config': dict(learning_rate=learning_rate, ppo_epochs=epochs,
                           minibatch_size=minibatch_size,
                           value_coef=value_coef),
            'update': update,
            'train_states': compare(before_train, probabilities(trainer, train_observations)),
            'heldout_trajectory_states': compare(
                before_probe, probabilities(trainer, probe_observations)),
        }
        checkpoint = args.output_dir / (name + '.pt')
        trainer.save(str(checkpoint), metadata={
            'status': 'offline_diagnostic_only',
            'source_initial_checkpoint_sha256': output['initial_checkpoint_sha256'],
            'trial': name})
        result['checkpoint'] = str(checkpoint)
        result['checkpoint_sha256'] = sha256(checkpoint)
        output['trials'][name] = result
        print(name, 'update_kl', round(update['approx_kl'], 5),
              'clip', round(update['clip_fraction'], 5),
              'probe_entropy', round(result['heldout_trajectory_states'][
                  'after_entropy_norm'], 5), flush=True)
    (args.output_dir / 'summary.json').write_text(
        json.dumps(output, ensure_ascii=False, indent=2, allow_nan=False) + '\n',
        encoding='utf-8')


if __name__ == '__main__':
    main()
