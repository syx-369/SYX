#!/usr/bin/env python3
"""Terrain-Graph-PPO-v1 长训练与稀疏冻结评估编排。

只扩展真实采样量；网络、观测、reward、PPO 数学和超参数均复用 v1。
"""

import argparse
import collections
import csv
import datetime as dt
import hashlib
import json
import math
import os
import pathlib
import statistics
import subprocess
import sys
import time

import torch
import yaml

from terrain_graph.drl_model import GraphPointerActorCritic
from terrain_graph.ppo_buffer import RolloutBuffer, RolloutTransition
from terrain_graph.ppo_training import PPOConfig, PPOTrainer


PACKAGE = pathlib.Path(__file__).resolve().parents[1]
DEFAULT_PARENT = (PACKAGE / 'artifacts/ppo_v1_qualification/scene1_seed4777/'
                  'checkpoints/ppo.pt')
CSV_FIELDS = {
    'training_episodes.csv': [
        'episode', 'valid', 'reward', 'known_area_gain', 'path_length',
        'terrain_cost', 'success_proxy', 'transitions', 'decision_transitions',
        'K=0', 'K=1', 'K=2', 'K=3~5', 'K>5', 'finish_reason'],
    'training_metrics.csv': [
        'rollout_updates', 'optimizer_updates', 'total_training_transitions',
        'total_decision_transitions', 'batch_transitions', 'batch_decisions',
        'policy_loss', 'value_loss', 'entropy', 'approx_kl', 'clip_fraction',
        'explained_variance', 'grad_norm', 'rollout_return_mean',
        'advantage_mean', 'advantage_std', 'mean_policy_bias',
        'max_policy_bias', 'checkpoint_path'],
    'milestone_eval.csv': [
        'update', 'train_transitions', 'eval_episodes', 'mean_reward',
        'mean_known_area_gain', 'mean_path_length', 'mean_terrain_cost',
        'mean_success_proxy', 'transitions', 'decision_transitions',
        'K=0', 'K=1', 'K=2', 'K=3~5', 'K>5', 'mean_entropy',
        'mean_policy_bias', 'max_policy_bias', 'checkpoint_path'],
    'final_eval.csv': [
        'run_id', 'valid', 'reward', 'known_area_gain', 'path_length',
        'terrain_cost', 'success_proxy', 'transitions', 'decision_transitions',
        'K=0', 'K=1', 'K=2', 'K=3~5', 'K>5', 'mean_entropy',
        'mean_policy_bias', 'max_policy_bias', 'finish_reason'],
    'final_random.csv': [
        'run_id', 'valid', 'reward', 'known_area_gain', 'path_length',
        'terrain_cost', 'success_proxy', 'transitions', 'decision_transitions',
        'K=0', 'K=1', 'K=2', 'K=3~5', 'K>5', 'mean_entropy',
        'mean_policy_bias', 'max_policy_bias', 'finish_reason'],
}


def utc_now():
    return dt.datetime.now(dt.timezone.utc).isoformat()


def atomic_json(path, value):
    path = pathlib.Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(path.suffix + '.tmp')
    temporary.write_text(json.dumps(
        value, indent=2, sort_keys=True, ensure_ascii=False,
        allow_nan=False) + '\n')
    os.replace(temporary, path)


def read_json(path):
    return json.loads(pathlib.Path(path).read_text())


def file_sha256(path):
    return hashlib.sha256(pathlib.Path(path).read_bytes()).hexdigest()


def write_csv(path, rows, fields):
    path = pathlib.Path(path)
    temporary = path.with_suffix(path.suffix + '.tmp')
    with temporary.open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=fields, extrasaction='ignore')
        writer.writeheader()
        writer.writerows(rows)
    os.replace(temporary, path)


def make_trainer():
    ppo = yaml.safe_load(
        (PACKAGE / 'config/terrain_graph_ppo_v1.yaml').read_text())['ppo']
    original = yaml.safe_load(
        (PACKAGE / 'config/terrain_graph_drl_v0.yaml').read_text())
    torch.set_num_threads(1)
    torch.manual_seed(ppo['seed'])
    model = GraphPointerActorCritic(5, **original['network'])
    return PPOTrainer(model, PPOConfig(**ppo), training=True)


def collect_rollout(directory):
    path = pathlib.Path(directory) / 'rollout.jsonl'
    return [RolloutTransition.from_dict(json.loads(line))
            for line in path.read_text().splitlines() if line.strip()]


def episode_artifacts(directory):
    directory = pathlib.Path(directory)
    metadata = read_json(directory / 'run_metadata.json')
    if metadata.get('status') != 'VALID':
        raise RuntimeError('无效 episode，禁止自动覆盖: {}'.format(directory))
    summary = read_json(directory / 'episode_summary.json')
    audit = read_json(directory / 'ppo_episode_audit.json')
    return metadata, summary, audit


def run_episode(directory, checkpoint, episode_index, mode):
    directory = pathlib.Path(directory)
    if (directory / 'run_metadata.json').exists():
        episode_artifacts(directory)
        return directory
    command = [
        '/usr/bin/python3', str(PACKAGE / 'scripts/run_ppo_episode.py'),
        '--scene', '1', '--run-dir', str(directory), '--seed', '4777',
        '--episode-index', str(episode_index), '--checkpoint', str(checkpoint),
        '--max-wall-time', '1200']
    if mode == 'train':
        command.append('--training')
    elif mode == 'deterministic':
        command.append('--deterministic')
    elif mode == 'random':
        command += ['--policy-mode', 'random']
    else:
        raise ValueError('unknown mode: {}'.format(mode))
    subprocess.run(command, check=True)
    time.sleep(2)
    episode_artifacts(directory)
    return directory


def action_statistics(directory):
    biases = []
    entropies = []
    path = pathlib.Path(directory) / 'audit_events.jsonl'
    for line in path.read_text().splitlines():
        event = json.loads(line)
        if event.get('kind') != 'action':
            continue
        probabilities = event.get('probabilities', [])
        candidate_ids = event.get('candidate_ids', [])
        if probabilities:
            entropies.append(float(event['entropy']))
        if len(candidate_ids) >= 2:
            position = candidate_ids.index(event['node_id'])
            biases.append(float(probabilities[position]) - 1.0 / len(candidate_ids))
    return {
        'mean_entropy': statistics.mean(entropies) if entropies else None,
        'mean_policy_bias': statistics.mean(biases) if biases else None,
        'max_policy_bias': max(biases) if biases else None,
    }


def episode_row(directory, run_id=None):
    metadata, summary, audit = episode_artifacts(directory)
    distribution = audit['candidate_distribution']
    row = {
        'run_id': run_id or pathlib.Path(directory).name,
        'valid': metadata['status'] == 'VALID' and summary['error'] is None,
        'reward': summary['episode_reward'],
        'known_area_gain': summary['known_area_gain_m2'],
        'path_length': summary['path_length_m'],
        'terrain_cost': summary['terrain_cost_risk_m'],
        'success_proxy': summary['success'],
        'transitions': audit['transitions'],
        'decision_transitions': audit['decision_transition_count'],
        'finish_reason': summary['finish_reason'],
        **{key: distribution.get(key, 0)
           for key in ('K=0', 'K=1', 'K=2', 'K=3~5', 'K>5')},
        **action_statistics(directory),
    }
    return row


def aggregate_eval(rows):
    distribution = {key: sum(int(row[key]) for row in rows)
                    for key in ('K=0', 'K=1', 'K=2', 'K=3~5', 'K>5')}
    biases = [row['mean_policy_bias'] for row in rows
              if row['mean_policy_bias'] is not None]
    max_biases = [row['max_policy_bias'] for row in rows
                  if row['max_policy_bias'] is not None]
    entropies = [row['mean_entropy'] for row in rows
                 if row['mean_entropy'] is not None]
    return {
        'episodes': len(rows),
        'mean_reward': statistics.mean(row['reward'] for row in rows),
        'mean_known_area_gain': statistics.mean(
            row['known_area_gain'] for row in rows),
        'mean_path_length': statistics.mean(row['path_length'] for row in rows),
        'mean_terrain_cost': statistics.mean(row['terrain_cost'] for row in rows),
        'mean_success_proxy': statistics.mean(
            float(row['success_proxy']) for row in rows),
        'transitions': sum(int(row['transitions']) for row in rows),
        'decision_transitions': sum(
            int(row['decision_transitions']) for row in rows),
        'mean_entropy': statistics.mean(entropies) if entropies else None,
        'mean_policy_bias': statistics.mean(biases) if biases else None,
        'max_policy_bias': max(max_biases) if max_biases else None,
        'candidate_distribution': distribution,
    }


def frozen_state(trainer, checkpoint):
    return {'checkpoint_sha256': file_sha256(checkpoint),
            **trainer.audit_state()}


def verify_eval_frozen(trainer, checkpoint, before, directories):
    after = frozen_state(trainer, checkpoint)
    if before != after:
        raise RuntimeError('evaluation 修改了主 checkpoint 或 trainer 状态')
    for directory in directories:
        audit = read_json(pathlib.Path(directory) / 'ppo_episode_audit.json')
        if audit['audit_start'] != audit['audit_end']:
            raise RuntimeError('evaluation 进程内部状态发生变化: {}'.format(directory))
        if (audit['audit_start']['model_parameter_sha256'] !=
                before['model_parameter_sha256']):
            raise RuntimeError('evaluation 未加载指定 milestone model: {}'.format(directory))
        if (audit['audit_start']['checkpoint_update_count'] !=
                before['checkpoint_update_count']):
            raise RuntimeError('evaluation update count 与 milestone 不一致')
    return after


def trainer_metadata(parent, consumed, total_transitions, total_decisions):
    return {
        'parent_checkpoint': str(parent),
        'parent_checkpoint_sha256': file_sha256(parent),
        'consumed_training_episodes': sorted(consumed),
        'longtrain_transitions': int(total_transitions),
        'longtrain_decision_transitions': int(total_decisions),
    }


def save_latest(trainer, checkpoint, parent, consumed, total, decisions):
    trainer.save(str(checkpoint), trainer_metadata(
        parent, consumed, total, decisions))


def update_files(root):
    rows = []
    for path in sorted((root / 'updates').glob('update_*.json')):
        rows.append(read_json(path)['csv_row'])
    write_csv(root / 'training_metrics.csv', rows,
              CSV_FIELDS['training_metrics.csv'])
    return rows


def training_episode_files(root):
    rows = []
    for directory in sorted((root / 'train').glob('train*')):
        if not (directory / 'episode_summary.json').exists():
            continue
        row = episode_row(directory)
        row['episode'] = int(directory.name.replace('train', ''))
        rows.append(row)
    write_csv(root / 'training_episodes.csv', rows,
              CSV_FIELDS['training_episodes.csv'])
    return rows


def milestone_files(root):
    rows = []
    for path in sorted((root / 'milestone_eval').glob('update_*/summary.json')):
        rows.append(read_json(path)['csv_row'])
    write_csv(root / 'milestone_eval.csv', rows,
              CSV_FIELDS['milestone_eval.csv'])
    return rows


def run_milestone(root, trainer, latest, parent, consumed, total, decisions):
    update = trainer.rollout_update_count
    milestone_root = root / 'milestone_eval' / 'update_{:03d}'.format(update)
    marker = milestone_root / 'summary.json'
    if marker.exists():
        return
    milestone_checkpoint = root / 'checkpoints' / 'update_{:03d}.pt'.format(update)
    trainer.save(str(milestone_checkpoint), trainer_metadata(
        parent, consumed, total, decisions))
    before = frozen_state(trainer, milestone_checkpoint)
    atomic_json(milestone_root / 'checkpoint_before_eval.json', before)
    directories = [run_episode(
        milestone_root / 'eval{:02d}'.format(index), milestone_checkpoint,
        index, 'deterministic') for index in range(1, 3)]
    after = verify_eval_frozen(
        trainer, milestone_checkpoint, before, directories)
    atomic_json(milestone_root / 'checkpoint_after_eval.json', after)
    rows = [episode_row(directory) for directory in directories]
    aggregate = aggregate_eval(rows)
    csv_row = {
        'update': update,
        'train_transitions': total,
        'eval_episodes': len(rows),
        **{key: aggregate[key] for key in (
            'mean_reward', 'mean_known_area_gain', 'mean_path_length',
            'mean_terrain_cost', 'mean_success_proxy', 'transitions',
            'decision_transitions', 'mean_entropy', 'mean_policy_bias',
            'max_policy_bias')},
        **aggregate['candidate_distribution'],
        'checkpoint_path': str(milestone_checkpoint),
    }
    atomic_json(marker, {'frozen': before == after, 'episodes': rows,
                         'aggregate': aggregate, 'csv_row': csv_row})
    milestone_files(root)
    # milestone checkpoint 是只读快照；训练仍从同一内存状态继续并写 latest。
    save_latest(trainer, latest, parent, consumed, total, decisions)


def write_progress(root, trainer, episode_count, total, decisions, buffer,
                   status='RUNNING'):
    progress = {
        'status': status,
        'episodes': episode_count,
        'transitions': total,
        'decision_transitions': decisions,
        'rollout_updates': trainer.rollout_update_count,
        'optimizer_updates': trainer.update_count,
        'pending_transitions': len(buffer.transitions),
        'pending_decisions': buffer.decision_count,
        'updated_utc': utc_now(),
    }
    atomic_json(root / 'progress.json', progress)
    print('PROGRESS ' + json.dumps(progress, sort_keys=True), flush=True)


def run_final_evaluation(root, trainer, final_checkpoint):
    before = frozen_state(trainer, final_checkpoint)
    atomic_json(root / 'checkpoint_before_final_eval.json', before)
    eval_directories = [run_episode(
        root / 'final_eval' / 'eval{:02d}'.format(index), final_checkpoint,
        index, 'deterministic') for index in range(1, 6)]
    random_directories = [run_episode(
        root / 'final_random' / 'random{:02d}'.format(index), final_checkpoint,
        index, 'random') for index in range(1, 6)]
    after = verify_eval_frozen(
        trainer, final_checkpoint, before, eval_directories)
    atomic_json(root / 'checkpoint_after_final_eval.json', after)
    eval_rows = [episode_row(directory) for directory in eval_directories]
    random_rows = [episode_row(directory) for directory in random_directories]
    write_csv(root / 'final_eval.csv', eval_rows, CSV_FIELDS['final_eval.csv'])
    write_csv(root / 'final_random.csv', random_rows,
              CSV_FIELDS['final_random.csv'])
    return aggregate_eval(eval_rows), aggregate_eval(random_rows)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--root', required=True)
    parser.add_argument('--parent-checkpoint', default=str(DEFAULT_PARENT))
    parser.add_argument('--target-transitions', type=int, default=2000)
    parser.add_argument('--minimum-transitions', type=int, default=1500)
    parser.add_argument('--minimum-decisions', type=int, default=1000)
    parser.add_argument('--minimum-updates', type=int, default=20)
    parser.add_argument('--max-episodes', type=int, default=200)
    parser.add_argument('--milestone-interval', type=int, default=5)
    args = parser.parse_args()

    root = pathlib.Path(args.root).resolve()
    parent = pathlib.Path(args.parent_checkpoint).resolve()
    root.mkdir(parents=True, exist_ok=True)
    (root / 'checkpoints').mkdir(exist_ok=True)
    (root / 'updates').mkdir(exist_ok=True)
    atomic_json(root / 'runner.json', {
        'pid': os.getpid(), 'started_utc': utc_now(), 'status': 'STARTING'})
    if not parent.exists():
        raise FileNotFoundError('parent checkpoint 不存在: {}'.format(parent))

    config = yaml.safe_load(
        (PACKAGE / 'config/terrain_graph_ppo_v1.yaml').read_text())
    protocol = {
        'experiment': 'Terrain-Graph-PPO-v1 Long Training + Sparse Evaluation',
        'scene': 1, 'spawn': [-14, -14, 0.3], 'seed': 4777,
        'parent_checkpoint': str(parent),
        'parent_checkpoint_sha256': file_sha256(parent),
        'targets': {
            'minimum_transitions': args.minimum_transitions,
            'preferred_transitions': args.target_transitions,
            'minimum_decision_transitions': args.minimum_decisions,
            'minimum_rollout_updates': args.minimum_updates,
            'episode_upper_bound': args.max_episodes,
        },
        'milestone_evaluation': {
            'interval_rollout_updates': args.milestone_interval,
            'deterministic_episodes': 2, 'legal_random_episodes': 0},
        'final_evaluation': {
            'deterministic_episodes': 5, 'legal_random_episodes': 5},
        'configuration': config,
        'invariants': [
            '不修改网络、观测、Terrain Graph、reward、PPO 或超参数',
            '保留真实 K=0/K=1，不生成 synthetic transition',
            'eval 不更新且不进入训练 rollout'],
    }
    atomic_json(root / 'protocol.json', protocol)

    trainer = make_trainer()
    latest = root / 'checkpoints/latest.pt'
    if latest.exists():
        metadata = trainer.load(str(latest), load_optimizer=True)
        if metadata.get('parent_checkpoint_sha256') != file_sha256(parent):
            raise RuntimeError('longtrain checkpoint 的 parent 不一致')
        consumed = set(metadata.get('consumed_training_episodes', []))
        initialization = 'resume_longtrain_latest'
    else:
        trainer.load(str(parent), load_optimizer=True)
        consumed = set()
        initialization = 'resume_qualification_model_optimizer_rng_counts'
        save_latest(trainer, latest, parent, consumed, 0, 0)
    atomic_json(root / 'initialization.json', {
        'mode': initialization, 'parent_checkpoint': str(parent),
        'parent_checkpoint_sha256': file_sha256(parent),
        'restored_state': trainer.audit_state(),
        'restored_rollout_update_count': trainer.rollout_update_count,
        'optimizer_state_entries': len(trainer.optimizer.state),
    })

    episode_rows = training_episode_files(root)
    total = sum(int(row['transitions']) for row in episode_rows)
    decisions = sum(int(row['decision_transitions']) for row in episode_rows)
    buffer = RolloutBuffer()
    for directory in sorted((root / 'train').glob('train*')):
        if str(directory) in consumed:
            continue
        for transition in collect_rollout(directory):
            buffer.add(transition)

    episode_index = len(episode_rows)
    status = 'RUNNING'
    atomic_json(root / 'runner.json', {
        'pid': os.getpid(), 'started_utc': utc_now(), 'status': status})
    write_progress(root, trainer, episode_index, total, decisions, buffer)

    try:
        while episode_index < args.max_episodes:
            ideal_reached = (
                total >= args.target_transitions and
                decisions >= args.minimum_decisions and
                trainer.rollout_update_count >= args.minimum_updates)
            if ideal_reached:
                break
            episode_index += 1
            directory = run_episode(
                root / 'train' / 'train{:03d}'.format(episode_index), latest,
                episode_index, 'train')
            transitions = collect_rollout(directory)
            total += len(transitions)
            decisions += sum(
                len(t.observation.candidates) >= 2 for t in transitions)
            for transition in transitions:
                buffer.add(transition)
            episode_rows = training_episode_files(root)

            if buffer.ready(trainer.config.rollout_size,
                            trainer.config.minimum_decisions):
                batch = list(buffer.transitions)
                batch_episode_ids = sorted({t.episode_id for t in batch})
                batch_biases = [
                    math.exp(t.old_log_probability) -
                    1.0 / len(t.observation.candidates)
                    for t in batch if len(t.observation.candidates) >= 2]
                metrics = trainer.update_rollout(buffer)
                consumed.update(batch_episode_ids)
                checkpoint_path = str(latest)
                csv_row = {
                    **metrics,
                    'total_training_transitions': total,
                    'total_decision_transitions': decisions,
                    'batch_transitions': metrics['transitions'],
                    'batch_decisions': metrics['decision_transitions'],
                    'mean_policy_bias': (
                        statistics.mean(batch_biases) if batch_biases else None),
                    'max_policy_bias': max(batch_biases) if batch_biases else None,
                    'checkpoint_path': checkpoint_path,
                }
                update_path = root / 'updates' / 'update_{:03d}.json'.format(
                    trainer.rollout_update_count)
                atomic_json(update_path, {
                    'metrics': metrics, 'csv_row': csv_row,
                    'training_episode_ids': batch_episode_ids,
                    'created_utc': utc_now()})
                save_latest(
                    trainer, latest, parent, consumed, total, decisions)
                update_files(root)
                print('PPO UPDATE ' + json.dumps(csv_row, sort_keys=True),
                      flush=True)
                if (trainer.rollout_update_count % args.milestone_interval == 0):
                    run_milestone(
                        root, trainer, latest, parent, consumed, total, decisions)
            write_progress(
                root, trainer, episode_index, total, decisions, buffer)

        atomic_json(root / 'untrained_tail.json', [
            transition.to_dict() for transition in buffer.transitions])
        final_checkpoint = root / 'checkpoints/final.pt'
        trainer.save(str(final_checkpoint), trainer_metadata(
            parent, consumed, total, decisions))
        evaluation, random = run_final_evaluation(
            root, trainer, final_checkpoint)
        minimum_reached = (
            total >= args.minimum_transitions and
            decisions >= args.minimum_decisions and
            trainer.rollout_update_count >= args.minimum_updates)
        preferred_reached = total >= args.target_transitions
        status = 'COMPLETED' if minimum_reached else 'COMPLETED_BELOW_MINIMUM'
        summary = {
            'status': status,
            'learning_interpretation_deferred': True,
            'training': {
                'episodes': episode_index, 'transitions': total,
                'decision_transitions': decisions,
                'rollout_updates': trainer.rollout_update_count,
                'optimizer_updates': trainer.update_count,
                'minimum_reached': minimum_reached,
                'preferred_transition_target_reached': preferred_reached,
                'untrained_tail_transitions': len(buffer.transitions)},
            'final_deterministic': evaluation,
            'final_legal_random': random,
            'final_checkpoint': str(final_checkpoint),
            'finished_utc': utc_now(),
        }
        atomic_json(root / 'overall_longtrain_summary.json', summary)
        subprocess.run([
            '/usr/bin/python3', str(PACKAGE / 'scripts/audit_ppo_longtrain.py'),
            '--root', str(root)], check=True)
        atomic_json(root / 'runner.json', {
            'pid': os.getpid(), 'started_utc': read_json(
                root / 'runner.json')['started_utc'],
            'finished_utc': utc_now(), 'status': status})
        print('LONGTRAIN COMPLETE ' + json.dumps(summary, sort_keys=True),
              flush=True)
        return 0 if minimum_reached else 3
    except BaseException as error:
        try:
            save_latest(trainer, latest, parent, consumed, total, decisions)
            atomic_json(root / 'untrained_tail.json', [
                transition.to_dict() for transition in buffer.transitions])
            atomic_json(root / 'failure.json', {
                'failed_utc': utc_now(), 'error': repr(error),
                'episodes': episode_index, 'transitions': total,
                'decision_transitions': decisions,
                'rollout_updates': trainer.rollout_update_count,
                'optimizer_updates': trainer.update_count,
                'latest_checkpoint': str(latest)})
            atomic_json(root / 'runner.json', {
                'pid': os.getpid(), 'finished_utc': utc_now(),
                'status': 'INTERRUPTED' if isinstance(error, KeyboardInterrupt)
                else 'FAILED', 'error': repr(error)})
        finally:
            raise


if __name__ == '__main__':
    sys.exit(main())
