#!/usr/bin/env python3
"""目标条件 PPO-v3：独立地图融合训练与冻结 rollout 恢复。"""

import argparse
import hashlib
import datetime as dt
import json
import math
import statistics
from dataclasses import replace
from pathlib import Path
import subprocess
import sys

from terrain_graph.goal_ppo_training_v3 import make_goal_ppo_v3_trainer
from terrain_graph.ppo_buffer import RolloutBuffer, RolloutTransition


def write_json(path, payload):
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(path.suffix + '.tmp')
    temporary.write_text(json.dumps(payload, ensure_ascii=False,
                                    sort_keys=True, indent=2,
                                    allow_nan=False) + '\n',
                         encoding='utf-8')
    temporary.replace(path)


def now_utc():
    return dt.datetime.now(dt.timezone.utc).isoformat()


CONSERVATIVE_UPDATE = dict(learning_rate=1e-4, ppo_epochs=1,
                           minibatch_size=16, value_coef=0.02)


def policy_probabilities(trainer, observations):
    return [trainer.select_action(observation, deterministic=True).probabilities
            for observation in observations]


def mean_categorical_kl(before, after):
    values = []
    for p, q in zip(before, after):
        if len(p) >= 2:
            values.append(sum(a * math.log(max(a, 1e-12) / max(b, 1e-12))
                              for a, b in zip(p, q)))
    if not values:
        raise ValueError('KL 门禁缺少多候选观测')
    return float(statistics.mean(values))


def verified_zero_transition_episode(directory, run_meta):
    """只有已审计的无候选超时才允许没有 rollout。"""
    summary = run_meta.get('episode_summary') or {}
    audit_path = directory / 'ppo_goal_audit.json'
    if not audit_path.exists():
        return False
    audit = json.loads(audit_path.read_text())
    return (run_meta.get('status') == 'VALID' and
            summary.get('finish_reason') == 'NO_CANDIDATE_TIMEOUT' and
            summary.get('episode_steps') == 0 and
            audit.get('ppo_transitions') == 0)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--root', required=True)
    parser.add_argument('--seed', type=int, default=4777)
    parser.add_argument('--target-trained-transitions', type=int, default=64)
    parser.add_argument('--max-episodes', type=int, default=16)
    parser.add_argument('--max-decisions-per-episode', type=int, default=20)
    parser.add_argument('--initialize-only', action='store_true')
    parser.add_argument('--initial-checkpoint', default='')
    parser.add_argument('--map-fusion', choices=('cross', 'mean', 'none'),
                        default='cross')
    parser.add_argument('--update-profile', choices=('original', 'conservative'),
                        default='original')
    parser.add_argument('--task-config', action='append', default=[])
    parser.add_argument('--reward-travel-per-m', type=float, default=0.05)
    parser.add_argument('--experiment-tag', default='')
    args = parser.parse_args()
    if min(args.target_trained_transitions, args.max_episodes,
           args.max_decisions_per_episode) < 1:
        raise SystemExit('training targets and horizons must be positive')
    if not math.isfinite(args.reward_travel_per_m) or args.reward_travel_per_m < 0:
        raise SystemExit('invalid travel reward weight')
    root = Path(args.root).resolve()
    if not any(part in ('ppo_v3', 'ppo_v31') for part in root.parts):
        raise ValueError('v3/v3.1 training root must be under ppo_v3 or ppo_v31')
    task_configs = [Path(item).resolve() for item in args.task_config]
    if not task_configs:
        task_configs = [Path(__file__).resolve().parents[1] /
                        'config/known_goal_scene1_v0.yaml']
    if any(not path.is_file() for path in task_configs):
        raise SystemExit('training task config missing')
    root.mkdir(parents=True, exist_ok=True)
    variant = bool(args.task_config or args.experiment_tag or args.reward_travel_per_m != 0.05)
    checkpoint = root / 'checkpoints/latest.pt'
    checkpoint.parent.mkdir(exist_ok=True)
    progress_path = root / 'progress.json'
    protocol = {
        'version': 'Terrain-Graph-Goal-PPO-v3',
        'seed': args.seed,
        'target_trained_transitions': args.target_trained_transitions,
        'max_episodes': args.max_episodes,
        'max_decisions_per_episode': args.max_decisions_per_episode,
        'checkpoint_version': 'Terrain-Graph-Goal-PPO-v3',
        'task_config': 'known_goal_scene1_v0.yaml',
        'network_node_features': 7,
        'reward': 'progress+arrival-travel-actual_risk-unknown-risk-failure',
        'rollout_gate': '>=32 transitions and >=16 K>=2 decisions',
        'map_fusion': args.map_fusion,
        'map_patch': '3x32x32 live /plane_OccMap crop',
    }
    if variant:
        protocol['experiment_tag'] = args.experiment_tag
        protocol['task_configs'] = [
            {'path': str(path),
             'sha256': hashlib.sha256(path.read_bytes()).hexdigest()}
            for path in task_configs]
        protocol['reward_travel_per_m'] = args.reward_travel_per_m
        protocol['episode_task_rule'] = 'round_robin_by_episode_index'
        protocol['gazebo_seed_rule'] = 'base_seed_plus_episode_index'
    if args.update_profile == 'conservative':
        protocol['update_profile'] = 'conservative'
        protocol['update_config'] = CONSERVATIVE_UPDATE
        protocol['update_gate'] = {'max_mean_categorical_kl': 0.05,
                                   'max_approx_kl': 0.03, 'max_clip_fraction': 0.2}
    protocol_path = root / 'protocol.json'
    if protocol_path.exists():
        if json.loads(protocol_path.read_text()) != protocol:
            raise RuntimeError('existing goal PPO training protocol differs')
    else:
        write_json(protocol_path, protocol)
    trainer = make_goal_ppo_v3_trainer(
        args.seed, training=True, map_fusion=args.map_fusion)
    if args.update_profile == 'conservative':
        trainer.config = replace(trainer.config, **CONSERVATIVE_UPDATE)
        for group in trainer.optimizer.param_groups:
            group['lr'] = trainer.config.learning_rate
    if checkpoint.exists():
        metadata = trainer.load(str(checkpoint))
    else:
        if not args.initial_checkpoint:
            raise RuntimeError('new v3 training requires --initial-checkpoint')
        metadata = trainer.load(
            args.initial_checkpoint, load_optimizer=False)
        metadata = dict(metadata)
        metadata['initial_v3_checkpoint'] = str(
            Path(args.initial_checkpoint).resolve())
        if variant:
            metadata.update({
                'experiment_tag': args.experiment_tag,
                'reward_travel_per_m': args.reward_travel_per_m,
                'task_sha256s': [entry['sha256'] for entry in protocol['task_configs']],
                'consumed_episodes': [], 'trained_transitions': 0,
                'trained_decisions': 0, 'rollout_updates': 0,
            })
        if args.update_profile == 'conservative':
            metadata['update_profile'] = 'conservative'
            metadata['update_config'] = CONSERVATIVE_UPDATE
        trainer.save(str(checkpoint), metadata)
    if metadata.get('update_profile', 'original') != args.update_profile:
        raise RuntimeError('checkpoint 与 update-profile 不匹配')
    if variant and (metadata.get('experiment_tag') != args.experiment_tag or
                    metadata.get('reward_travel_per_m') != args.reward_travel_per_m):
        raise RuntimeError('v3.1 checkpoint 与奖励实验协议不匹配')
    if args.update_profile == 'conservative' and any(
            not math.isclose(group['lr'], trainer.config.learning_rate)
            for group in trainer.optimizer.param_groups):
        raise RuntimeError('保守档位 optimizer 学习率与协议不匹配')
    if args.initialize_only:
        print('initialized goal PPO checkpoint:', checkpoint, flush=True)
        return 0
    consumed = set(metadata['consumed_episodes'])
    trained = int(metadata['trained_transitions'])
    decisions = int(metadata['trained_decisions'])
    buffer = RolloutBuffer()
    pending_episodes = []
    zero_transition_episodes = []
    for directory in sorted((root / 'train').glob('episode[0-9][0-9][0-9]')):
        if directory.name in consumed:
            continue
        meta_path = directory / 'run_metadata.json'
        rollout_path = directory / 'rollout.jsonl'
        if not meta_path.exists():
            raise RuntimeError('unconsumed episode requires audit: ' +
                               str(directory))
        run_meta = json.loads(meta_path.read_text())
        if run_meta.get('status') != 'VALID':
            raise RuntimeError('unconsumed episode requires audit: ' +
                               str(directory))
        if not rollout_path.exists():
            if verified_zero_transition_episode(directory, run_meta):
                zero_transition_episodes.append(directory.name)
                continue
            raise RuntimeError('missing PPO rollout: ' + directory.name)
        for line in rollout_path.read_text().splitlines():
            if line.strip():
                transition = RolloutTransition.from_dict(json.loads(line))
                if transition.policy_hash != trainer.audit_state()[
                        'model_parameter_sha256']:
                    raise RuntimeError('stale unconsumed PPO rollout: ' +
                                       str(directory))
                buffer.add(transition)
        pending_episodes.append(directory.name)
    progress = {
        'status': 'RUNNING', 'started_utc': now_utc(),
        'checkpoint': str(checkpoint),
        'completed_episodes': (len(consumed) + len(pending_episodes) +
                               len(zero_transition_episodes)),
        'zero_transition_episodes': list(zero_transition_episodes),
        'trained_transitions': trained,
        'trained_decisions': decisions,
        'rollout_updates': trainer.rollout_update_count,
        'current_episode': None,
        'last_episode': None,
        'recovered_pending_episodes': list(pending_episodes),
        'episode_seed_rule': 'base seed + episode index',
        'buffer_transitions': len(buffer.transitions),
        'buffer_decisions': buffer.decision_count,
    }
    write_json(progress_path, progress)
    try:
        for episode_index in range(1, args.max_episodes + 1):
            name = 'episode{:03d}'.format(episode_index)
            if (name in consumed or name in pending_episodes or
                    name in zero_transition_episodes):
                continue
            directory = root / 'train' / name
            if directory.exists():
                raise RuntimeError('unconsumed existing episode; audit before resume: '
                                   + str(directory))
            progress['current_episode'] = name
            write_json(progress_path, progress)
            command = [
                '/usr/bin/python3',
                str(Path(__file__).resolve().with_name(
                    'run_known_goal_episode.py')),
                '--policy', 'goal_ppo_v3', '--training',
                '--map-fusion', args.map_fusion,
                '--seed', str(args.seed + episode_index),
                '--checkpoint', str(checkpoint),
                '--run-dir', str(directory),
                '--train-max-decisions', str(args.max_decisions_per_episode),
                '--max-wall-time', '1500',
            ]
            if variant:
                task_config = task_configs[(episode_index - 1) % len(task_configs)]
                command += ['--task-config', str(task_config),
                            '--reward-travel-per-m', str(args.reward_travel_per_m),
                            '--gazebo-seed', str(args.seed + episode_index)]
                progress['current_task_config'] = str(task_config)
            print('starting', name, 'trained_transitions', trained,
                  flush=True)
            subprocess.run(command, check=True)
            run_meta = json.loads((directory / 'run_metadata.json').read_text())
            start = json.loads((directory / 'policy_start.json').read_text())
            if variant:
                expected_task_hash = hashlib.sha256(task_config.read_bytes()).hexdigest()
                if (run_meta.get('task_sha256') != expected_task_hash or
                        not math.isclose(start.get('reward_config', {}).get(
                            'travel_per_m', float('nan')),
                            args.reward_travel_per_m)):
                    raise RuntimeError('v3.1 任务或奖励参数与冻结协议不符')
            if (run_meta['status'] != 'VALID' or
                    start['version'] != 'Terrain-Graph-Goal-PPO-v3' or
                    start['policy_hash'] != trainer.audit_state()[
                        'model_parameter_sha256']):
                raise RuntimeError('invalid or stale goal PPO episode: ' + name)
            rollout = directory / 'rollout.jsonl'
            if not rollout.exists():
                if not verified_zero_transition_episode(directory, run_meta):
                    raise RuntimeError('missing PPO rollout: ' + name)
                zero_transition_episodes.append(name)
                progress['completed_episodes'] += 1
                progress['current_episode'] = None
                progress['zero_transition_episodes'] = list(
                    zero_transition_episodes)
                progress['last_episode'] = {
                    'name': name, 'transitions': 0, 'success': False,
                    'finish_reason': 'NO_CANDIDATE_TIMEOUT',
                    'path_length_m': run_meta['episode_summary']['path_length_m']}
                write_json(progress_path, progress)
                continue
            transitions = [RolloutTransition.from_dict(json.loads(line))
                           for line in rollout.read_text().splitlines()
                           if line.strip()]
            if not transitions:
                raise RuntimeError('empty rollout file: ' + name)
            if variant:
                decision_path = directory / 'goal_decisions.jsonl'
                if not decision_path.exists():
                    raise RuntimeError('missing PPO decision log: ' + name)
                decision_count = sum(bool(line.strip()) for line in
                                     decision_path.read_text().splitlines())
                if decision_count != len(transitions):
                    raise RuntimeError(
                        'PPO decision/transition count mismatch: '
                        f'{name}: {decision_count} != {len(transitions)}')
            for transition in transitions:
                buffer.add(transition)
            pending_episodes.append(name)
            progress['completed_episodes'] += 1
            progress['current_episode'] = None
            progress['last_episode'] = {
                'name': name, 'transitions': len(transitions),
                'success': run_meta['episode_summary']['success'],
                'finish_reason': run_meta['episode_summary']['finish_reason'],
                'path_length_m': run_meta['episode_summary']['path_length_m'],
            }
            progress['buffer_transitions'] = len(buffer.transitions)
            progress['buffer_decisions'] = buffer.decision_count
            write_json(progress_path, progress)
            if buffer.ready(trainer.config.rollout_size,
                            trainer.config.minimum_decisions):
                count = len(buffer.transitions)
                decision_count = buffer.decision_count
                if args.update_profile == 'conservative':
                    observations = [t.observation for t in buffer.transitions]
                    before = policy_probabilities(trainer, observations)
                update = trainer.update_rollout(buffer)
                if args.update_profile == 'conservative':
                    after = policy_probabilities(trainer, observations)
                    update['final_categorical_kl'] = mean_categorical_kl(before, after)
                    if (update['approx_kl'] > 0.03 or
                            update['clip_fraction'] > 0.2 or
                            update['final_categorical_kl'] > 0.05):
                        progress['rejected_update'] = update
                        write_json(progress_path, progress)
                        raise RuntimeError('保守 PPO 更新超过 KL/clip 门禁；旧 checkpoint 未覆盖')
                trained += count
                decisions += decision_count
                consumed.update(pending_episodes)
                pending_episodes.clear()
                state = dict(metadata)
                state.update({
                    'consumed_episodes': sorted(consumed),
                    'trained_transitions': trained,
                    'trained_decisions': decisions,
                    'rollout_updates': trainer.rollout_update_count,
                    'zero_transition_episodes': list(zero_transition_episodes),
                })
                trainer.save(str(checkpoint), state)
                metadata = state
                progress.update(
                    trained_transitions=trained,
                    trained_decisions=decisions,
                    rollout_updates=trainer.rollout_update_count,
                    last_update=update,
                    buffer_transitions=0, buffer_decisions=0)
                write_json(progress_path, progress)
                print('PPO update', trainer.rollout_update_count,
                      'trained_transitions', trained, flush=True)
            if trained >= args.target_trained_transitions:
                break
        progress['status'] = (
            'TARGET_REACHED' if trained >= args.target_trained_transitions
            else 'LIMIT_REACHED')
    except Exception as error:
        progress['status'] = 'FAILED'
        progress['error'] = repr(error)
        raise
    finally:
        progress['finished_utc'] = now_utc()
        write_json(progress_path, progress)
    return 0 if progress['status'] == 'TARGET_REACHED' else 2


if __name__ == '__main__':
    sys.exit(main())
