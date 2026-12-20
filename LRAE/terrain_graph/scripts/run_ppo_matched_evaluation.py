#!/usr/bin/env python3
"""Scene 1 PPO/Legal-Random 公平分层评估编排器。

本脚本不训练、不修改 checkpoint。每个 block 使用相同声明出生点、episode
index 和 seed，且 PPO/Random 的先后顺序交替，以降低时间漂移影响。Gazebo 每次
独立重启，因此这里是 block-matched evaluation，不宣称两个 run 具有逐状态相同
的初始地图快照。
"""

import argparse
import csv
import datetime as dt
import hashlib
import json
import os
import pathlib
import statistics
import subprocess
import sys
import time


PACKAGE = pathlib.Path(__file__).resolve().parents[1]
DEFAULT_CHECKPOINT = (
    PACKAGE / 'artifacts/ppo_v1_longtrain/scene1_seed4777_long/checkpoints/final.pt')
BUCKETS = ('K=0', 'K=1', 'K=2', 'K=3~5', 'K>5')
METRICS = ('reward', 'known_area_gain_m2', 'path_length_m',
           'terrain_cost_risk_m', 'success')


def utc_now():
    return dt.datetime.now(dt.timezone.utc).isoformat()


def read_json(path):
    return json.loads(pathlib.Path(path).read_text())


def atomic_json(path, value):
    path = pathlib.Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(path.suffix + '.tmp')
    temporary.write_text(json.dumps(
        value, indent=2, sort_keys=True, ensure_ascii=False,
        allow_nan=False) + '\n')
    os.replace(temporary, path)


def file_sha256(path):
    digest = hashlib.sha256()
    with pathlib.Path(path).open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(block)
    return digest.hexdigest()


def write_csv(path, rows):
    if not rows:
        return
    path = pathlib.Path(path)
    temporary = path.with_suffix(path.suffix + '.tmp')
    with temporary.open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    os.replace(temporary, path)


def action_statistics(directory):
    biases = []
    entropies = []
    action_path = pathlib.Path(directory) / 'audit_events.jsonl'
    if not action_path.exists():
        return {'mean_entropy': None, 'mean_policy_bias': None,
                'max_policy_bias': None}
    for line in action_path.read_text().splitlines():
        event = json.loads(line)
        if event.get('kind') != 'action':
            continue
        probabilities = event.get('probabilities') or []
        candidates = event.get('candidate_ids') or []
        if probabilities:
            entropies.append(float(event['entropy']))
        if len(candidates) >= 2:
            position = candidates.index(event['node_id'])
            biases.append(float(probabilities[position]) - 1.0 / len(candidates))
    return {
        'mean_entropy': statistics.mean(entropies) if entropies else None,
        'mean_policy_bias': statistics.mean(biases) if biases else None,
        'max_policy_bias': max(biases) if biases else None,
    }


def episode_row(directory, block, policy, order, seed):
    directory = pathlib.Path(directory)
    metadata = read_json(directory / 'run_metadata.json')
    summary = read_json(directory / 'episode_summary.json')
    audit = read_json(directory / 'ppo_episode_audit.json')
    distribution = audit['candidate_distribution']
    transitions = int(audit['transitions'])
    decisions = int(audit['decision_transition_count'])
    prepolicy_k0 = transitions == 0 and int(distribution.get('K=0', 0)) > 0
    entered_k_ge_2 = decisions > 0
    return {
        'block': block,
        'policy': policy,
        'order_in_block': order,
        'seed': seed,
        'valid': metadata.get('status') == 'VALID' and summary.get('error') is None,
        'prepolicy_k0': prepolicy_k0,
        'entered_k_ge_2': entered_k_ge_2,
        'only_forced_or_none': not entered_k_ge_2,
        'reward': float(summary['episode_reward']),
        'known_area_gain_m2': float(summary['known_area_gain_m2']),
        'path_length_m': float(summary['path_length_m']),
        'terrain_cost_risk_m': float(summary['terrain_cost_risk_m']),
        'success': bool(summary['success']),
        'transitions': transitions,
        'decision_transitions': decisions,
        **{key: int(distribution.get(key, 0)) for key in BUCKETS},
        **action_statistics(directory),
        'finish_reason': summary['finish_reason'],
        'run_dir': str(directory),
    }


def metric_summary(rows):
    result = {'episodes': len(rows)}
    if not rows:
        for metric in METRICS:
            result['mean_' + metric] = None
            result['std_' + metric] = None
        return result
    for metric in METRICS:
        values = [float(row[metric]) for row in rows]
        result['mean_' + metric] = statistics.mean(values)
        result['std_' + metric] = statistics.stdev(values) if len(values) > 1 else 0.0
    return result


def aggregate(rows):
    result = {}
    for policy in ('ppo', 'random'):
        selected = [row for row in rows if row['policy'] == policy]
        ready = [row for row in selected if row['entered_k_ge_2']]
        result[policy] = {
            'unconditional': metric_summary(selected),
            'conditional_entered_k_ge_2': metric_summary(ready),
            'prepolicy_k0_count': sum(row['prepolicy_k0'] for row in selected),
            'prepolicy_k0_rate': (
                sum(row['prepolicy_k0'] for row in selected) / len(selected)
                if selected else None),
            'entered_k_ge_2_count': len(ready),
            'entered_k_ge_2_rate': len(ready) / len(selected) if selected else None,
            'candidate_distribution': {
                key: sum(int(row[key]) for row in selected) for key in BUCKETS},
            'transitions': sum(row['transitions'] for row in selected),
            'decision_transitions': sum(
                row['decision_transitions'] for row in selected),
        }
    complete_blocks = []
    for block in sorted({row['block'] for row in rows}):
        block_rows = [row for row in rows if row['block'] == block]
        by_policy = {row['policy']: row for row in block_rows}
        if (set(by_policy) == {'ppo', 'random'} and
                all(row['entered_k_ge_2'] for row in block_rows)):
            complete_blocks.append({
                'block': block,
                **{'delta_' + metric:
                   float(by_policy['ppo'][metric]) - float(by_policy['random'][metric])
                   for metric in METRICS},
            })
    result['both_policies_entered_k_ge_2_blocks'] = {
        'count': len(complete_blocks),
        'descriptive_only': True,
        'reason': ('独立 Gazebo 重启不保证逐状态相同；这里只用于检查同一时间块内'
                   '两种策略都获得决策机会的描述性差值。'),
        'mean_deltas_ppo_minus_random': {
            metric: (statistics.mean(row['delta_' + metric]
                                     for row in complete_blocks)
                     if complete_blocks else None)
            for metric in METRICS},
    }
    return result


def validate_existing(directory):
    directory = pathlib.Path(directory)
    metadata_path = directory / 'run_metadata.json'
    if not metadata_path.exists():
        return False
    metadata = read_json(metadata_path)
    required = ('episode_summary.json', 'ppo_episode_audit.json', 'rollout.jsonl')
    if metadata.get('status') != 'VALID' or not all(
            (directory / name).exists() for name in required):
        raise RuntimeError('已有 episode 不完整或无效，停止且不覆盖: {}'.format(directory))
    return True


def run_episode(directory, checkpoint, block, policy, seed,
                startup_timeout, max_wall_time):
    directory = pathlib.Path(directory)
    if validate_existing(directory):
        return
    command = [
        '/usr/bin/python3', str(PACKAGE / 'scripts/run_ppo_episode.py'),
        '--scene', '1', '--run-dir', str(directory),
        '--episode-index', str(block), '--seed', str(seed),
        '--checkpoint', str(checkpoint), '--max-steps', '16',
        '--max-sim-time', '300', '--success-known-area-gain', '150',
        '--startup-timeout-wall', str(startup_timeout),
        '--max-wall-time', str(max_wall_time),
    ]
    if policy == 'ppo':
        command.append('--deterministic')
    elif policy == 'random':
        command += ['--policy-mode', 'random']
    else:
        raise ValueError('unknown policy: {}'.format(policy))
    subprocess.run(command, check=True)
    if not validate_existing(directory):
        raise RuntimeError('episode 未生成完整证据: {}'.format(directory))


def verify_frozen(checkpoint, checkpoint_sha, rows):
    if file_sha256(checkpoint) != checkpoint_sha:
        raise RuntimeError('评估期间 checkpoint 文件发生变化')
    ppo_audits = [read_json(pathlib.Path(row['run_dir']) /
                            'ppo_episode_audit.json')
                  for row in rows if row['policy'] == 'ppo']
    if not ppo_audits:
        return {'passed': True, 'model_parameter_sha256': None,
                'checkpoint_update_count': None}
    starts = [audit['audit_start'] for audit in ppo_audits]
    if any(start is None for start in starts):
        raise RuntimeError('PPO episode 缺少 checkpoint audit')
    model_hashes = {start['model_parameter_sha256'] for start in starts}
    update_counts = {start['checkpoint_update_count'] for start in starts}
    if len(model_hashes) != 1 or len(update_counts) != 1:
        raise RuntimeError('不同 PPO episode 加载的模型状态不一致')
    if any(audit['audit_start'] != audit['audit_end'] for audit in ppo_audits):
        raise RuntimeError('PPO evaluation 进程内部模型状态发生变化')
    return {
        'passed': True,
        'checkpoint_sha256': checkpoint_sha,
        'model_parameter_sha256': next(iter(model_hashes)),
        'checkpoint_update_count': next(iter(update_counts)),
    }


def expected_protocol(checkpoint, checkpoint_sha, episodes, seed):
    return {
        'experiment': 'Terrain-Graph-PPO-v1 Scene1 Block-Matched Evaluation',
        'scene': 1,
        'declared_spawn_xyz': [-14.0, -14.0, 0.3],
        'checkpoint': str(checkpoint),
        'checkpoint_sha256': checkpoint_sha,
        'episodes_per_policy': episodes,
        'base_seed': seed,
        'policies': ['ppo_deterministic', 'legal_random'],
        'block_order': 'odd: PPO->Random; even: Random->PPO',
        'episode_horizon': {'max_steps': 16, 'max_sim_time_s': 300.0,
                            'success_known_area_gain_m2': 150.0},
        'strata': {
            'unconditional': '保留全部启动，包括动作前 K=0',
            'prepolicy_k0': 'transition=0 且以 K=0 终止',
            'conditional_entered_k_ge_2': '至少发生一次 K>=2 的真实策略决策',
        },
        'limitations': [
            '每个 run 独立重启 Gazebo，不是同一仿真状态的快照复放',
            'block 配对只平衡运行顺序和时间漂移，不保证初始图逐节点相同',
            'conditional 结果用于策略诊断，不能替代 unconditional 系统结果',
        ],
        'training_updates_during_evaluation': 0,
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--root', required=True)
    parser.add_argument('--checkpoint', default=str(DEFAULT_CHECKPOINT))
    parser.add_argument('--episodes-per-policy', type=int, default=10)
    parser.add_argument('--base-seed', type=int, default=4777)
    parser.add_argument('--startup-timeout-wall', type=float, default=240.0)
    parser.add_argument('--max-wall-time', type=float, default=1200.0)
    parser.add_argument('--settle-seconds', type=float, default=10.0)
    args = parser.parse_args()
    if args.episodes_per_policy < 1:
        parser.error('--episodes-per-policy must be >= 1')

    root = pathlib.Path(args.root).resolve()
    checkpoint = pathlib.Path(args.checkpoint).resolve()
    if not checkpoint.exists():
        raise FileNotFoundError('checkpoint 不存在: {}'.format(checkpoint))
    checkpoint_sha = file_sha256(checkpoint)
    root.mkdir(parents=True, exist_ok=True)
    protocol = expected_protocol(
        checkpoint, checkpoint_sha, args.episodes_per_policy, args.base_seed)
    protocol_path = root / 'protocol.json'
    if protocol_path.exists() and read_json(protocol_path) != protocol:
        raise RuntimeError('已有 protocol 与本次参数不一致，拒绝混写: {}'.format(root))
    atomic_json(protocol_path, protocol)
    atomic_json(root / 'runner.json', {
        'pid': os.getpid(), 'status': 'RUNNING', 'started_utc': utc_now()})

    rows = []
    try:
        for block in range(1, args.episodes_per_policy + 1):
            order = ('ppo', 'random') if block % 2 else ('random', 'ppo')
            seed = args.base_seed + block - 1
            for position, policy in enumerate(order, 1):
                directory = root / 'episodes' / 'block{:03d}_{}'.format(
                    block, policy)
                run_episode(directory, checkpoint, block, policy, seed,
                            args.startup_timeout_wall, args.max_wall_time)
                row = episode_row(directory, block, policy, position, seed)
                rows = [item for item in rows
                        if not (item['block'] == block and
                                item['policy'] == policy)]
                rows.append(row)
                rows.sort(key=lambda item: (item['block'], item['order_in_block']))
                write_csv(root / 'episodes.csv', rows)
                frozen = verify_frozen(checkpoint, checkpoint_sha, rows)
                atomic_json(root / 'progress.json', {
                    'status': 'RUNNING', 'completed_runs': len(rows),
                    'target_runs': args.episodes_per_policy * 2,
                    'completed_blocks': sum(
                        len([r for r in rows if r['block'] == value]) == 2
                        for value in range(1, args.episodes_per_policy + 1)),
                    'latest': row, 'aggregate': aggregate(rows),
                    'checkpoint_frozen': frozen, 'updated_utc': utc_now(),
                })
                print('[{}] block={} policy={} K>=2={} reward={:.3f} area={:.2f}'.format(
                    utc_now(), block, policy, row['entered_k_ge_2'],
                    row['reward'], row['known_area_gain_m2']), flush=True)
                if args.settle_seconds > 0:
                    time.sleep(args.settle_seconds)
        frozen = verify_frozen(checkpoint, checkpoint_sha, rows)
        summary = {
            'status': 'COMPLETED', 'completed_utc': utc_now(),
            'valid_runs': sum(row['valid'] for row in rows),
            'expected_runs': args.episodes_per_policy * 2,
            'checkpoint_frozen': frozen,
            'aggregate': aggregate(rows),
            'interpretation_guardrail': (
                '只有在两组获得足够 K>=2 回合后才比较策略质量；K=0 率作为独立系统指标。'),
        }
        atomic_json(root / 'summary.json', summary)
        atomic_json(root / 'runner.json', {
            'pid': os.getpid(), 'status': 'COMPLETED',
            'finished_utc': utc_now()})
        print(json.dumps(summary, indent=2, ensure_ascii=False), flush=True)
        return 0
    except Exception as error:
        atomic_json(root / 'runner.json', {
            'pid': os.getpid(), 'status': 'FAILED',
            'error': repr(error), 'finished_utc': utc_now()})
        raise


if __name__ == '__main__':
    sys.exit(main())
