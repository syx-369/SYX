#!/usr/bin/env python3
"""PPO-v2 系列、PPO-v1、Legal Random 的 Scene 1 三方冻结匹配评估。"""

import argparse
import csv
import datetime as dt
import hashlib
import json
import os
from pathlib import Path
import shutil
import statistics
import subprocess
import time


PACKAGE = Path(__file__).resolve().parents[1]
POLICIES = ('ppo_v2', 'ppo_v1', 'legal_random')
BUCKETS = ('K=0', 'K=1', 'K=2', 'K=3~5', 'K>5')


def utc_now():
    return dt.datetime.now(dt.timezone.utc).isoformat()


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def read(path):
    return json.loads(Path(path).read_text())


def write(path, value):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(path.suffix + '.tmp')
    temporary.write_text(json.dumps(
        value, indent=2, ensure_ascii=False, sort_keys=True,
        allow_nan=False) + '\n')
    temporary.replace(path)


def validate(directory):
    directory = Path(directory)
    metadata = directory / 'run_metadata.json'
    if not metadata.exists():
        return False
    required = ('episode_summary.json', 'ppo_episode_audit.json',
                'rollout.jsonl', 'transitions.csv')
    if read(metadata).get('status') != 'VALID' or not all(
            (directory / name).exists() for name in required):
        raise RuntimeError('已有评估回合无效，拒绝覆盖: ' + str(directory))
    return True


def maximum_graph_nodes(directory):
    """Return the largest Terrain Graph node count recorded by one run."""
    path = Path(directory) / 'terrain_graph_runtime.csv'
    if not path.exists():
        return 0
    maximum = 0
    with path.open() as stream:
        for row in csv.DictReader(stream):
            try:
                maximum = max(maximum, int(float(row.get('nodes', 0))))
            except (TypeError, ValueError):
                continue
    return maximum


def predecision_startup_failure(directory):
    """Classify infrastructure K=0 before a policy had a usable graph.

    A K=0 after the graph has expanded, or after any decision/transition, is a
    genuine evaluation outcome and must not be retried.
    """
    directory = Path(directory)
    summary_path = directory / 'episode_summary.json'
    audit_path = directory / 'ppo_episode_audit.json'
    if not summary_path.exists() or not audit_path.exists():
        return False
    summary = read(summary_path)
    audit = read(audit_path)
    distribution = audit.get('candidate_distribution', {})
    return bool(
        summary.get('finish_reason') == 'NO_CANDIDATE_TIMEOUT' and
        int(summary.get('episode_steps', 0)) == 0 and
        int(audit.get('transitions', 0)) == 0 and
        int(audit.get('decision_transition_count', 0)) == 0 and
        int(distribution.get('K=0', 0)) >= 1 and
        maximum_graph_nodes(directory) < 3)


def attempt_directory(directory, attempt):
    directory = Path(directory)
    if attempt == 0:
        return directory
    return directory.with_name(
        directory.name + '_startup_retry{:02d}'.format(attempt))


def run_episode(directory, policy, block, seed, primary_checkpoint,
                v1_checkpoint, variant='v2', initial_settle_sim=0.0,
                max_startup_retries=3):
    attempts = []
    for attempt in range(max_startup_retries + 1):
        current = attempt_directory(directory, attempt)
        if not validate(current):
            common = [
                '--scene', '1', '--run-dir', str(current),
                '--episode-index', str(block), '--seed', str(seed),
                '--max-steps', '16', '--max-sim-time', '300',
                '--success-known-area-gain', '150', '--max-wall-time', '1200',
                '--initial-observation-settle-sim', str(initial_settle_sim)]
            primary_policy = 'ppo_' + variant
            primary_runner = {
                'v2': 'run_ppo_v2_episode.py',
                'v22': 'run_ppo_v22_episode.py',
            }[variant]
            if policy == primary_policy:
                command = ['/usr/bin/python3',
                           str(PACKAGE / ('scripts/' + primary_runner)),
                           '--checkpoint', str(primary_checkpoint),
                           '--deterministic'] + common
            elif policy == 'ppo_v1':
                command = ['/usr/bin/python3',
                           str(PACKAGE / 'scripts/run_ppo_episode.py'),
                           '--closed-launch',
                           'ppo_closed_loop_v1_astar.launch',
                           '--checkpoint', str(v1_checkpoint),
                           '--deterministic'] + common
            elif policy == 'legal_random':
                command = ['/usr/bin/python3',
                           str(PACKAGE / ('scripts/' + primary_runner)),
                           '--checkpoint', str(primary_checkpoint),
                           '--policy-mode', 'random'] + common
            else:
                raise ValueError('unknown policy: ' + policy)
            subprocess.run(command, check=True)
            if not validate(current):
                raise RuntimeError(
                    '评估回合未生成完整证据: ' + str(current))
            time.sleep(2)
        startup_failure = predecision_startup_failure(current)
        attempts.append({
            'attempt': attempt + 1,
            'run_dir': str(current),
            'classification': (
                'INVALID_STARTUP_PREDECISION_K0'
                if startup_failure else 'VALID_EVALUATION'),
            'maximum_graph_nodes': maximum_graph_nodes(current),
        })
        if not startup_failure:
            return current, attempts
        print(
            'EVAL block={} policy={} startup invalid; retry {}/{}'.format(
                block, policy, attempt + 1, max_startup_retries),
            flush=True)
    raise RuntimeError(
        '启动无效重试次数耗尽: block={} policy={}'.format(block, policy))


def episode_row(directory, policy, block, order):
    directory = Path(directory)
    summary = read(directory / 'episode_summary.json')
    audit = read(directory / 'ppo_episode_audit.json')
    distribution = audit['candidate_distribution']
    outcomes = {}
    for row in csv.DictReader((directory / 'transitions.csv').open()):
        outcomes[row['outcome']] = outcomes.get(row['outcome'], 0) + 1
    path = float(summary['path_length_m'])
    area = float(summary['known_area_gain_m2'])
    terrain = float(summary['terrain_cost_risk_m'])
    return {
        'block': block, 'order': order, 'policy': policy,
        'reward': float(summary['episode_reward']),
        'known_area_gain_m2': area, 'path_length_m': path,
        'area_per_path': area / max(path, 1e-9),
        'terrain_cost_risk_m': terrain,
        'terrain_cost_per_path': terrain / max(path, 1e-9),
        'success': bool(summary['success']),
        'failures': int(summary['failure_count']),
        'transitions': int(audit['transitions']),
        'decision_transitions': int(audit['decision_transition_count']),
        'action_mask_violations': int(summary['action_mask_violations']),
        'outcomes': outcomes,
        'candidate_distribution': {
            key: int(distribution.get(key, 0)) for key in BUCKETS},
        'run_dir': str(directory)}


def aggregate(rows, policies=POLICIES):
    metrics = ('reward', 'known_area_gain_m2', 'path_length_m',
               'area_per_path', 'terrain_cost_risk_m',
               'terrain_cost_per_path', 'failures')
    result = {}
    for policy in policies:
        selected = [row for row in rows if row['policy'] == policy]
        result[policy] = {
            'episodes': len(selected),
            **{'mean_' + key: (statistics.mean(
                float(row[key]) for row in selected) if selected else None)
               for key in metrics},
            'success_rate': (statistics.mean(
                float(row['success']) for row in selected)
                if selected else None),
            'transitions': sum(row['transitions'] for row in selected),
            'decision_transitions': sum(
                row['decision_transitions'] for row in selected),
            'action_mask_violations': sum(
                row['action_mask_violations'] for row in selected),
            'candidate_distribution': {
                key: sum(row['candidate_distribution'][key]
                         for row in selected) for key in BUCKETS},
            'outcomes': {outcome: sum(
                row['outcomes'].get(outcome, 0) for row in selected)
                for outcome in sorted({name for row in selected
                                       for name in row['outcomes']})}}
    return result


def verify_frozen(primary, v1, hashes, primary_policy='ppo_v2'):
    current = {primary_policy: sha256(primary), 'ppo_v1': sha256(v1)}
    if current != hashes:
        raise RuntimeError('冻结评估期间 checkpoint 发生变化')
    return current


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--root', required=True)
    parser.add_argument('--variant', choices=('v2', 'v22'), default='v2')
    parser.add_argument('--v2-checkpoint', '--primary-checkpoint',
                        dest='primary_checkpoint', required=True)
    parser.add_argument('--v1-checkpoint', required=True)
    parser.add_argument('--episodes-per-policy', type=int, default=5)
    parser.add_argument('--initial-settle-sim', type=float, default=0.0)
    parser.add_argument('--max-startup-retries', type=int, default=3)
    parser.add_argument('--reuse-valid-from-root', default='', help=(
        '复用另一轮中符合协议且非启动无效的回合；仅补跑启动无效回合'))
    args = parser.parse_args()
    root = Path(args.root).resolve()
    root.mkdir(parents=True, exist_ok=True)
    source_primary = Path(args.primary_checkpoint).resolve()
    source_v1 = Path(args.v1_checkpoint).resolve()
    primary_policy = 'ppo_' + args.variant
    policies = (primary_policy, 'ppo_v1', 'legal_random')
    frozen_dir = root / 'frozen_checkpoints'
    frozen_dir.mkdir(exist_ok=True)
    primary = frozen_dir / (primary_policy + '.pt')
    v1 = frozen_dir / 'ppo_v1.pt'
    for source, target in ((source_primary, primary), (source_v1, v1)):
        if target.exists() and sha256(target) != sha256(source):
            raise RuntimeError('已有冻结 checkpoint 与输入不一致: ' + str(target))
        if not target.exists():
            shutil.copy2(source, target)
    hashes = {primary_policy: sha256(primary), 'ppo_v1': sha256(v1)}
    reusable_rows = {}
    reuse_root = None
    if args.reuse_valid_from_root:
        reuse_root = Path(args.reuse_valid_from_root).resolve()
        source_protocol = read(reuse_root / 'protocol.json')
        source_summary = read(reuse_root / 'summary.json')
        if source_protocol.get('scene') != 1:
            raise RuntimeError('复用来源不是 Scene 1')
        if source_protocol.get('policies') != list(policies):
            raise RuntimeError('复用来源策略集合不一致')
        if source_protocol.get('checkpoint_sha256') != hashes:
            raise RuntimeError('复用来源 checkpoint 哈希不一致')
        reusable_rows = {
            (int(row['block']), row['policy']): row
            for row in source_summary.get('episodes', [])}
    protocol = {
        'version': 'Terrain-Graph-PPO-{}-three-way-matched-eval-v2'.format(
            args.variant),
        'scene': 1, 'spawn': [-14., -14., .3],
        'episodes_per_policy': args.episodes_per_policy,
        'policies': list(policies), 'checkpoint_sha256': hashes,
        'common_path_planner': 'terrain_astar',
        'common_horizon': {'max_steps': 16, 'max_sim_time_s': 300.,
                           'success_known_area_gain_m2': 150.},
        'common_execution': 'Execution Manager + LRAE Local Planner',
        'order': '三种循环顺序，减少时间漂移；每个 run 独立重启 Gazebo',
        'startup_validity_rule': (
            '首次决策前NO_CANDIDATE_TIMEOUT、0 transition且图节点数<3，'
            '记为基础设施启动无效并重试；首次有效决策后的K=0仍计策略失败'),
        'max_startup_retries': args.max_startup_retries,
        'started_utc': utc_now()}
    if reuse_root is not None:
        protocol['reused_valid_source_root'] = str(reuse_root)
    if args.variant != 'v2' or args.initial_settle_sim != 0.0:
        protocol['initial_observation_settle_sim_s'] = (
            args.initial_settle_sim)
    protocol_path = root / 'protocol.json'
    if protocol_path.exists():
        existing_protocol = read(protocol_path)
        protocol['started_utc'] = existing_protocol.get(
            'started_utc', protocol['started_utc'])
        if existing_protocol != protocol:
            raise RuntimeError('已有 protocol 不一致，拒绝混写')
    write(protocol_path, protocol)
    write(root / 'runner.json', {
        'pid': os.getpid(), 'status': 'RUNNING', 'started_utc': utc_now()})
    rows = []
    try:
        for block in range(1, args.episodes_per_policy + 1):
            rotation = block % 3
            order = policies[rotation:] + policies[:rotation]
            seed = 4777 + block - 1
            for position, policy in enumerate(order, 1):
                reusable = reusable_rows.get((block, policy))
                if (reusable is not None and
                        not predecision_startup_failure(reusable['run_dir'])):
                    row = dict(reusable)
                    row['order'] = position
                    row['evidence_origin'] = 'REUSED_VALID_RUN'
                    row['reused_from'] = reusable['run_dir']
                    row['startup_attempts'] = []
                else:
                    directory = root / 'episodes' / 'block{:02d}_{}'.format(
                        block, policy)
                    selected, attempts = run_episode(
                        directory, policy, block, seed, primary, v1,
                        variant=args.variant,
                        initial_settle_sim=args.initial_settle_sim,
                        max_startup_retries=args.max_startup_retries)
                    row = episode_row(selected, policy, block, position)
                    row['evidence_origin'] = 'NEW_RUN'
                    row['startup_attempts'] = attempts
                rows = [old for old in rows if not (
                    old['block'] == block and old['policy'] == policy)]
                rows.append(row)
                rows.sort(key=lambda item: (item['block'], item['order']))
                verify_frozen(primary, v1, hashes, primary_policy)
                write(root / 'progress.json', {
                    'status': 'RUNNING', 'completed_runs': len(rows),
                    'target_runs': args.episodes_per_policy * 3,
                    'latest': row, 'aggregate': aggregate(rows, policies),
                    'checkpoint_frozen': True, 'updated_utc': utc_now()})
                write(root / 'episodes.json', rows)
                print('EVAL block={} policy={} reward={:.3f} terrain/path={:.4f}'.format(
                    block, policy, row['reward'],
                    row['terrain_cost_per_path']), flush=True)
        result = {
            'status': 'COMPLETED', 'completed_utc': utc_now(),
            'episodes': rows, 'aggregate': aggregate(rows, policies),
            'checkpoint_frozen': verify_frozen(
                primary, v1, hashes, primary_policy),
            'interpretation_guardrail': (
                '5 回合是资格比较而非最终统计显著性结论。')}
        write(root / 'summary.json', result)
        write(root / 'progress.json', {
            'status': 'COMPLETED', 'completed_runs': len(rows),
            'target_runs': args.episodes_per_policy * 3,
            'aggregate': aggregate(rows, policies),
            'checkpoint_frozen': True,
            'completed_utc': result['completed_utc']})
        write(root / 'runner.json', {
            'pid': os.getpid(), 'status': 'COMPLETED',
            'finished_utc': utc_now()})
        print(json.dumps(result['aggregate'], ensure_ascii=False), flush=True)
        return 0
    except Exception as error:
        write(root / 'runner.json', {
            'pid': os.getpid(), 'status': 'FAILED',
            'error': repr(error), 'finished_utc': utc_now()})
        raise


if __name__ == '__main__':
    raise SystemExit(main())
