#!/usr/bin/env python3
"""目标条件 PPO：Gazebo 采样、回合间 on-policy 更新与独立 checkpoint。"""

import argparse
import datetime as dt
import json
from pathlib import Path
import subprocess
import sys

from terrain_graph.goal_ppo_training import make_goal_ppo_trainer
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


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--root', required=True)
    parser.add_argument('--seed', type=int, default=4777)
    parser.add_argument('--target-trained-transitions', type=int, default=64)
    parser.add_argument('--max-episodes', type=int, default=16)
    parser.add_argument('--max-decisions-per-episode', type=int, default=20)
    parser.add_argument('--initialize-only', action='store_true')
    args = parser.parse_args()
    if min(args.target_trained_transitions, args.max_episodes,
           args.max_decisions_per_episode) < 1:
        raise SystemExit('training targets and horizons must be positive')
    root = Path(args.root).resolve()
    root.mkdir(parents=True, exist_ok=True)
    checkpoint = root / 'checkpoints/latest.pt'
    checkpoint.parent.mkdir(exist_ok=True)
    progress_path = root / 'progress.json'
    protocol = {
        'version': 'Terrain-Graph-Goal-PPO-v1',
        'seed': args.seed,
        'target_trained_transitions': args.target_trained_transitions,
        'max_episodes': args.max_episodes,
        'max_decisions_per_episode': args.max_decisions_per_episode,
        'checkpoint_version': 'Terrain-Graph-Goal-PPO-v1',
        'task_config': 'known_goal_scene1_v0.yaml',
        'network_node_features': 7,
        'reward': 'progress+arrival-travel-actual_risk-unknown-risk-failure',
        'rollout_gate': '>=32 transitions and >=16 K>=2 decisions',
    }
    protocol_path = root / 'protocol.json'
    if protocol_path.exists():
        if json.loads(protocol_path.read_text()) != protocol:
            raise RuntimeError('existing goal PPO training protocol differs')
    else:
        write_json(protocol_path, protocol)
    trainer = make_goal_ppo_trainer(args.seed, training=True)
    if checkpoint.exists():
        metadata = trainer.load(str(checkpoint))
    else:
        metadata = {'consumed_episodes': [],
                    'trained_transitions': 0,
                    'trained_decisions': 0,
                    'rollout_updates': 0}
        trainer.save(str(checkpoint), metadata)
    if args.initialize_only:
        print('initialized goal PPO checkpoint:', checkpoint, flush=True)
        return 0
    consumed = set(metadata['consumed_episodes'])
    trained = int(metadata['trained_transitions'])
    decisions = int(metadata['trained_decisions'])
    buffer = RolloutBuffer()
    pending_episodes = []
    for directory in sorted((root / 'train').glob('episode[0-9][0-9][0-9]')):
        if directory.name in consumed:
            continue
        meta_path = directory / 'run_metadata.json'
        rollout_path = directory / 'rollout.jsonl'
        if (not meta_path.exists() or
                json.loads(meta_path.read_text()).get('status') != 'VALID' or
                not rollout_path.exists()):
            raise RuntimeError('unconsumed episode requires audit: ' +
                               str(directory))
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
        'completed_episodes': len(consumed),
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
            if name in consumed or name in pending_episodes:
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
                '--policy', 'goal_ppo', '--training',
                '--seed', str(args.seed + episode_index),
                '--checkpoint', str(checkpoint),
                '--run-dir', str(directory),
                '--train-max-decisions', str(args.max_decisions_per_episode),
                '--max-wall-time', '1500',
            ]
            print('starting', name, 'trained_transitions', trained,
                  flush=True)
            subprocess.run(command, check=True)
            run_meta = json.loads((directory / 'run_metadata.json').read_text())
            start = json.loads((directory / 'policy_start.json').read_text())
            if (run_meta['status'] != 'VALID' or
                    start['version'] != 'Terrain-Graph-Goal-PPO-v1' or
                    start['policy_hash'] != trainer.audit_state()[
                        'model_parameter_sha256']):
                raise RuntimeError('invalid or stale goal PPO episode: ' + name)
            rollout = directory / 'rollout.jsonl'
            if not rollout.exists():
                raise RuntimeError('missing PPO rollout: ' + name)
            transitions = [RolloutTransition.from_dict(json.loads(line))
                           for line in rollout.read_text().splitlines()
                           if line.strip()]
            if not transitions:
                raise RuntimeError('zero-transition goal PPO episode: ' + name)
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
                update = trainer.update_rollout(buffer)
                trained += count
                decisions += decision_count
                consumed.update(pending_episodes)
                pending_episodes.clear()
                state = {
                    'consumed_episodes': sorted(consumed),
                    'trained_transitions': trained,
                    'trained_decisions': decisions,
                    'rollout_updates': trainer.rollout_update_count,
                }
                trainer.save(str(checkpoint), state)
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
