#!/usr/bin/env python3
"""PPO-v2 Scene 1 短资格训练：真实回合、回合间更新、可恢复进度。"""

import argparse
import csv
import datetime as dt
import hashlib
import json
import pathlib
import subprocess
import time

import torch
import yaml

from terrain_graph.drl_model_v2 import PathAwareGraphPointerActorCritic
from terrain_graph.drl_model_v22 import PathCostAwareGraphPointerActorCritic
from terrain_graph.ppo_buffer import RolloutBuffer, RolloutTransition
from terrain_graph.ppo_training_v2 import PPOV2Config, PPOV2Trainer
from terrain_graph.ppo_training_v21 import PPOV21Trainer
from terrain_graph.ppo_training_v22 import PPOV22Trainer


PACKAGE = pathlib.Path(__file__).resolve().parents[1]


def utc_now():
    return dt.datetime.now(dt.timezone.utc).isoformat()


def write(path, value):
    path = pathlib.Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(path.suffix + '.tmp')
    temporary.write_text(json.dumps(
        value, indent=2, ensure_ascii=False, sort_keys=True,
        allow_nan=False) + '\n')
    temporary.replace(path)


def read(path):
    return json.loads(pathlib.Path(path).read_text())


def sha256(path):
    return hashlib.sha256(pathlib.Path(path).read_bytes()).hexdigest()


def make_trainer(variant='v2', training=True):
    base = yaml.safe_load(
        (PACKAGE / 'config/terrain_graph_drl_v0.yaml').read_text())
    config_name = {
        'v2': 'terrain_graph_ppo_v2.yaml',
        'v21': 'terrain_graph_ppo_v21.yaml',
        'v22': 'terrain_graph_ppo_v22.yaml'}[variant]
    config = yaml.safe_load((PACKAGE / 'config' / config_name).read_text())
    torch.set_num_threads(1)
    torch.manual_seed(config['ppo']['seed'])
    network = config['network']
    if variant == 'v22':
        model = PathCostAwareGraphPointerActorCritic(
            5, **base['network'],
            path_hidden_dim=network['path_hidden_dim'],
            path_cost_strength=network['path_cost_strength'],
            path_cost_weights=network['path_cost_weights'])
    else:
        model = PathAwareGraphPointerActorCritic(
            5, **base['network'],
            path_hidden_dim=network['path_hidden_dim'])
    trainer_class = {
        'v2': PPOV2Trainer,
        'v21': PPOV21Trainer,
        'v22': PPOV22Trainer}[variant]
    return trainer_class(
        model, PPOV2Config(**config['ppo']), training=training)


def collect(directory):
    path = pathlib.Path(directory) / 'rollout.jsonl'
    return [RolloutTransition.from_dict(json.loads(line))
            for line in path.read_text().splitlines() if line.strip()]


def run_episode(root, index, checkpoint, variant='v2',
                episode_profile='standard'):
    base = root / 'train' / 'train{:03d}'.format(index)
    for attempt in range(11):
        directory = (base if attempt == 0 else
                     base.with_name(base.name + '_retry{}'.format(attempt)))
        metadata_path = directory / 'run_metadata.json'
        if not directory.exists():
            break
        if not metadata_path.exists():
            raise RuntimeError('已有未登记回合目录，拒绝覆盖: ' + str(directory))
        status = read(metadata_path).get('status')
        if status == 'VALID':
            return directory
        if status != 'INVALID':
            raise RuntimeError('回合状态未决，先完成审计: ' + str(directory))
    else:
        raise RuntimeError('同一回合重试次数超过10次: ' + str(base))
    command = [
        '/usr/bin/python3', str(PACKAGE / 'scripts' /
                                ({'v2': 'run_ppo_v2_episode.py',
                                  'v21': 'run_ppo_v21_episode.py',
                                  'v22': 'run_ppo_v22_episode.py'}[variant])),
        '--scene', '1', '--run-dir', str(directory), '--seed', '4777',
        '--episode-index', str(index), '--checkpoint', str(checkpoint),
        '--training', '--max-wall-time', '1200']
    if episode_profile == 'long_horizon_repair':
        if variant != 'v22':
            raise ValueError('长时修复协议目前只允许 PPO-v2.2')
        command += [
            '--closed-launch', 'ppo_closed_loop_v22_long_horizon.launch',
            '--max-steps', '100', '--max-sim-time', '850',
            '--max-wall-time', '1500',
            '--initial-observation-settle-sim', '2.0',
            '--candidate-wait-timeout-sim', '20.0']
    subprocess.run(command, check=True)
    time.sleep(2)
    metadata = read(metadata_path)
    if metadata.get('status') != 'VALID':
        raise RuntimeError('新回合无效: ' + str(directory))
    return directory


def episode_summary(directory):
    summary = read(pathlib.Path(directory) / 'episode_summary.json')
    audit = read(pathlib.Path(directory) / 'ppo_episode_audit.json')
    return {
        'episode': pathlib.Path(directory).name,
        'reward': summary['episode_reward'],
        'known_area_gain_m2': summary['known_area_gain_m2'],
        'path_length_m': summary['path_length_m'],
        'area_per_path': (summary['known_area_gain_m2'] /
                          max(summary['path_length_m'], 1e-9)),
        'terrain_cost_risk_m': summary['terrain_cost_risk_m'],
        'terrain_cost_per_path': (summary['terrain_cost_risk_m'] /
                                  max(summary['path_length_m'], 1e-9)),
        'success': summary['success'],
        'failures': summary['failure_count'],
        'action_mask_violations': summary['action_mask_violations'],
        'transitions': audit['transitions'],
        'decision_transitions': audit['decision_transition_count'],
        'candidate_distribution': audit['candidate_distribution']}


def metadata(parent, consumed, trained, decisions):
    return {
        'initial_checkpoint': str(parent),
        'initial_checkpoint_sha256': sha256(parent),
        'consumed_training_episodes': sorted(consumed),
        'trained_transitions': trained,
        'trained_decision_transitions': decisions}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--root', required=True)
    parser.add_argument('--initial-checkpoint', required=True)
    parser.add_argument('--target-transitions', type=int, default=400)
    parser.add_argument('--max-episodes', type=int, default=50)
    parser.add_argument(
        '--variant', choices=('v2', 'v21', 'v22'), default='v2')
    parser.add_argument(
        '--episode-profile',
        choices=('standard', 'long_horizon_repair'), default='standard',
        help='standard 保持历史16步/300秒协议；long_horizon_repair 使用修复后的'
             '全局记忆、轨迹visited、watchdog与失败入口边mask')
    args = parser.parse_args()
    if not 300 <= args.target_transitions <= 500:
        raise ValueError('资格训练 target 必须在 300～500 transitions')
    root = pathlib.Path(args.root).resolve()
    root.mkdir(parents=True, exist_ok=True)
    initial = pathlib.Path(args.initial_checkpoint).resolve()
    latest = root / 'checkpoints/latest.pt'
    trainer = make_trainer(args.variant)
    if latest.exists():
        state_metadata = trainer.load(str(latest))
    else:
        state_metadata = trainer.load(str(initial))
        trainer.save(str(latest), state_metadata)

    consumed = set(state_metadata.get('consumed_training_episodes', []))
    trained = int(state_metadata.get('trained_transitions', 0))
    trained_decisions = int(
        state_metadata.get('trained_decision_transitions', 0))
    buffer = RolloutBuffer()
    pending_directories = []
    protocol = {
        'version': 'Terrain-Graph-PPO-{}-short-qualification-v1'.format(
            args.variant),
        'scene': 1, 'spawn': [-14, -14, .3], 'seed': 4777,
        'path_planner': 'terrain_astar',
        'target_trained_transitions': args.target_transitions,
        'maximum_episodes': args.max_episodes,
        'episode_profile': args.episode_profile,
        'episode_limits': ({
            'max_steps': 100,
            'max_sim_time_s': 850.0,
            'initial_observation_settle_sim_s': 2.0,
            'candidate_wait_timeout_sim_s': 20.0,
            'use_global_frontier_memory': True,
            'revisit_exclusion_radius_m': 1.5,
            'trajectory_sample_spacing_m': 0.5,
            'coverage_map_topic': '/terrain_graph/global_known_map',
            'progress_timeout_s': 30.0,
            'progress_min_distance_m': 0.75,
            'progress_grace_time_s': 10.0,
            'mask_failed_entry_edges': True,
        } if args.episode_profile == 'long_horizon_repair' else {
            'max_steps': 16,
            'max_sim_time_s': 300.0,
        }),
        'update_rule': '>=64 transitions 且 >=32 个 K>=2；只在回合之间更新',
        'checkpoint_version': {
            'v2': 'Terrain-Graph-PPO-v2',
            'v21': 'Terrain-Graph-PPO-v2.1',
            'v22': 'Terrain-Graph-PPO-v2.2'}[args.variant],
        'started_utc': utc_now()}
    protocol_path = root / 'protocol.json'
    if protocol_path.exists():
        previous = read(protocol_path)
        for key in ('version', 'scene', 'spawn', 'seed', 'path_planner',
                    'target_trained_transitions', 'maximum_episodes',
                    'episode_profile', 'episode_limits', 'update_rule',
                    'checkpoint_version'):
            if previous.get(key) != protocol[key]:
                raise RuntimeError(
                    '续训协议不一致：{}: 原值={!r} 当前={!r}'.format(
                        key, previous.get(key), protocol[key]))
    else:
        write(protocol_path, protocol)

    if trained >= args.target_transitions:
        progress_path = root / 'progress.json'
        progress = read(progress_path) if progress_path.exists() else {}
        progress.update(status='TRAINING_COMPLETE',
                        trained_transitions=trained,
                        trained_decision_transitions=trained_decisions,
                        completed_utc=progress.get('completed_utc', utc_now()))
        write(progress_path, progress)
        return 0

    try:
        for index in range(1, args.max_episodes + 1):
            directory = run_episode(
                root, index, latest, args.variant, args.episode_profile)
            key = str(directory)
            rows = collect(directory)
            if key not in consumed and key not in pending_directories:
                for row in rows:
                    buffer.add(row)
                pending_directories.append(key)
            update = None
            if buffer.ready(
                    trainer.config.rollout_size,
                    trainer.config.minimum_decisions):
                batch_transitions = len(buffer.transitions)
                batch_decisions = buffer.decision_count
                update = trainer.update_rollout(buffer)
                trained += batch_transitions
                trained_decisions += batch_decisions
                consumed.update(pending_directories)
                pending_directories = []
                trainer.save(str(latest), metadata(
                    initial, consumed, trained, trained_decisions))
                snapshot = root / 'checkpoints' / 'update_{:03d}.pt'.format(
                    trainer.rollout_update_count)
                trainer.save(str(snapshot), metadata(
                    initial, consumed, trained, trained_decisions))
                write(root / 'updates' / 'update_{:03d}.json'.format(
                    trainer.rollout_update_count), {
                        'created_utc': utc_now(), 'metrics': update,
                        'checkpoint': str(snapshot),
                        'checkpoint_sha256': sha256(snapshot),
                        'consumed_episodes': sorted(consumed)})
            summaries = [episode_summary(path) for path in sorted(
                (root / 'train').glob('train*'))
                if (path / 'episode_summary.json').exists()]
            progress = {
                'status': 'RUNNING', 'updated_utc': utc_now(),
                'episodes': len(summaries),
                'collected_transitions': sum(
                    row['transitions'] for row in summaries),
                'collected_decision_transitions': sum(
                    row['decision_transitions'] for row in summaries),
                'trained_transitions': trained,
                'trained_decision_transitions': trained_decisions,
                'pending_transitions': len(buffer.transitions),
                'pending_decisions': buffer.decision_count,
                'rollout_updates': trainer.rollout_update_count,
                'optimizer_updates': trainer.update_count,
                'latest_update': update,
                'action_mask_violations': sum(
                    row['action_mask_violations'] for row in summaries),
                'latest_checkpoint': str(latest),
                'latest_checkpoint_sha256': sha256(latest)}
            write(root / 'progress.json', progress)
            write(root / 'training_episode_summaries.json', summaries)
            print('PROGRESS ' + json.dumps(
                progress, ensure_ascii=False, sort_keys=True), flush=True)
            if trained >= args.target_transitions:
                progress['status'] = 'TRAINING_COMPLETE'
                progress['completed_utc'] = utc_now()
                write(root / 'progress.json', progress)
                return 0
        progress['status'] = 'MAX_EPISODES_WITHOUT_TARGET'
        write(root / 'progress.json', progress)
        return 2
    except Exception as error:
        write(root / 'failure.json', {
            'failed_utc': utc_now(), 'error': repr(error)})
        raise


if __name__ == '__main__':
    raise SystemExit(main())
