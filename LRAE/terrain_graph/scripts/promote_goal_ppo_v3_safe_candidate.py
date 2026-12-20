#!/usr/bin/env python3
"""把已验证的保守 on-policy 更新转入独立可续训分支。"""

import argparse
from dataclasses import replace
import hashlib
import json
from pathlib import Path

from terrain_graph.goal_ppo_training_v3 import make_goal_ppo_v3_trainer
from terrain_graph.ppo_buffer import RolloutTransition


SAFE_CONFIG = dict(learning_rate=1e-4, ppo_epochs=1,
                   minibatch_size=16, value_coef=0.02)
TRIAL = 'lr1e-4_epoch1_mb16_vc02'


def sha256(path):
    value = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            value.update(block)
    return value.hexdigest()


def read_json(path):
    return json.loads(path.read_text(encoding='utf-8'))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--initial-checkpoint', type=Path, required=True)
    parser.add_argument('--candidate-checkpoint', type=Path, required=True)
    parser.add_argument('--diagnostic-summary', type=Path, required=True)
    parser.add_argument('--source-train-dir', type=Path, required=True)
    parser.add_argument('--output-root', type=Path, required=True)
    args = parser.parse_args()
    if '/ppo_v3/' not in str(args.output_root.resolve()) + '/':
        raise ValueError('续训分支必须位于 ppo_v3 下')
    if args.output_root.exists() and any(args.output_root.iterdir()):
        raise SystemExit('拒绝覆盖已有续训目录: ' + str(args.output_root))
    diagnostic = read_json(args.diagnostic_summary)
    trial = diagnostic['trials'][TRIAL]
    if (sha256(args.initial_checkpoint) != diagnostic['initial_checkpoint_sha256']
            or sha256(args.candidate_checkpoint) != trial['checkpoint_sha256']
            or trial['config'] != dict(SAFE_CONFIG)):
        raise ValueError('候选模型或保守更新参数与离线诊断不一致')
    if (trial['update']['transitions'] != 35 or
            trial['update']['decision_transitions'] != 31 or
            trial['update']['rollout_updates'] != 1 or
            trial['update']['approx_kl'] > 0.03 or
            trial['update']['clip_fraction'] > 0.2 or
            trial['train_states']['kl_before_to_after'] > 0.05):
        raise ValueError('离线更新未通过预设门禁')
    initial = make_goal_ppo_v3_trainer(training=False)
    source_metadata = initial.load(str(args.initial_checkpoint),
                                   load_optimizer=False)
    source_hash = initial.audit_state()['model_parameter_sha256']
    if source_hash != diagnostic['initial_parameter_sha256']:
        raise ValueError('初始策略参数哈希不匹配')
    consumed = []
    count = decisions = 0
    for directory in sorted(args.source_train_dir.glob('episode[0-9][0-9][0-9]')):
        meta = read_json(directory / 'run_metadata.json')
        if meta['status'] != 'VALID':
            raise ValueError('源 Gazebo 回合无效: ' + str(directory))
        rollout = directory / 'rollout.jsonl'
        if rollout.exists():
            for line in rollout.read_text(encoding='utf-8').splitlines():
                if not line.strip():
                    continue
                transition = RolloutTransition.from_dict(json.loads(line))
                if transition.policy_hash != source_hash:
                    raise ValueError('源 rollout 并非初始策略 on-policy')
                count += 1
                decisions += len(transition.observation.candidates) >= 2
        else:
            audit = read_json(directory / 'ppo_goal_audit.json')
            if (meta['episode_summary']['finish_reason'] != 'NO_CANDIDATE_TIMEOUT'
                    or meta['episode_summary']['episode_steps'] != 0
                    or audit['ppo_transitions'] != 0):
                raise ValueError('缺少未解释的源 rollout: ' + str(directory))
        consumed.append(directory.name)
    if (count, decisions, len(consumed)) != (35, 31, 5):
        raise ValueError('源数据数量与离线诊断不一致')
    trainer = make_goal_ppo_v3_trainer(training=True)
    trainer.config = replace(trainer.config, **SAFE_CONFIG)
    for group in trainer.optimizer.param_groups:
        group['lr'] = trainer.config.learning_rate
    candidate_metadata = trainer.load(str(args.candidate_checkpoint))
    if (candidate_metadata.get('trial') != TRIAL or
            trainer.rollout_update_count != 1 or
            trainer.update_count != 3 or
            any(group['lr'] != SAFE_CONFIG['learning_rate']
                for group in trainer.optimizer.param_groups)):
        raise ValueError('候选 checkpoint 不能安全续训')
    metadata = dict(source_metadata)
    metadata.update({
        'update_profile': 'conservative',
        'update_config': SAFE_CONFIG,
        'consumed_episodes': consumed,
        'trained_transitions': count,
        'trained_decisions': decisions,
        'rollout_updates': trainer.rollout_update_count,
        'source_train_dir': str(args.source_train_dir.resolve()),
        'source_initial_checkpoint_sha256': sha256(args.initial_checkpoint),
        'source_candidate_checkpoint_sha256': sha256(args.candidate_checkpoint),
        'source_diagnostic_summary': str(args.diagnostic_summary.resolve()),
        'formal_result': False,
    })
    checkpoint = args.output_root / 'checkpoints/latest.pt'
    checkpoint.parent.mkdir(parents=True, exist_ok=True)
    trainer.save(str(checkpoint), metadata)
    manifest = {
        'version': 'Terrain-Graph-Goal-PPO-v3-safe-continuation',
        'checkpoint': str(checkpoint.resolve()),
        'checkpoint_sha256': sha256(checkpoint),
        'source_initial_parameter_sha256': source_hash,
        'source_rollout_count': count,
        'source_decision_count': decisions,
        'source_episodes': consumed,
        'update_profile': 'conservative',
        'update_config': SAFE_CONFIG,
        'diagnostic_trial': TRIAL,
        'note': '仅为可续训 checkpoint；未增加任何新的 Gazebo transition',
    }
    (args.output_root / 'promotion.json').write_text(
        json.dumps(manifest, ensure_ascii=False, indent=2, sort_keys=True) + '\n',
        encoding='utf-8')
    print('已创建独立保守续训 checkpoint:', checkpoint)


if __name__ == '__main__':
    main()
