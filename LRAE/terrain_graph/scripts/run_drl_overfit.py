#!/usr/bin/env python3
"""Scene 1 单场景 random/train/eval 过拟合实验编排器。"""

import argparse
import csv
import json
import pathlib
import subprocess
import sys
import time

from run_cross_scene_benchmark import cleanup_environment


def cleanup_drl_environment():
    """在通用 ROS/Gazebo 清理之外处理可能被 conda 遗留的策略进程。"""
    subprocess.run(
        ['pkill', '-TERM', '-f', 'drl_policy_node.py'],
        capture_output=True, text=True)
    time.sleep(1.0)
    subprocess.run(
        ['pkill', '-KILL', '-f', 'drl_policy_node.py'],
        capture_output=True, text=True)
    return cleanup_environment()


SUMMARY_FIELDS = (
    'phase', 'run_id', 'episode_index', 'policy_mode', 'training', 'seed',
    'success', 'episode_reward', 'exploration_ratio', 'known_area_gain_m2',
    'episode_steps', 'path_length_m', 'terrain_cost_risk_m', 'failure_count',
    'finish_reason', 'checkpoint_updates', 'action_mask_checks',
    'action_mask_violations',
)


def mean(rows, key):
    values = [float(row.get(key, 0.0)) for row in rows]
    return sum(values) / len(values) if values else 0.0


def aggregate(output_root, records):
    with open(output_root / 'episode_summary.csv', 'w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=SUMMARY_FIELDS)
        writer.writeheader()
        writer.writerows({key: row.get(key) for key in SUMMARY_FIELDS}
                         for row in records)
    phases = {}
    for phase in ('random', 'train', 'eval'):
        rows = [row for row in records if row['phase'] == phase]
        phases[phase] = {
            'episodes': len(rows),
            'success_rate': mean(rows, 'success'),
            'mean_reward': mean(rows, 'episode_reward'),
            'mean_exploration_ratio': mean(rows, 'exploration_ratio'),
            'mean_known_area_gain_m2': mean(rows, 'known_area_gain_m2'),
            'mean_path_length_m': mean(rows, 'path_length_m'),
            'mean_terrain_cost_risk_m': mean(rows, 'terrain_cost_risk_m'),
            'mean_failure_count': mean(rows, 'failure_count'),
        }
    train = [row for row in records if row['phase'] == 'train']
    midpoint = max(1, len(train) // 2)
    first = train[:midpoint]
    last = train[midpoint:]
    evidence = {
        'eval_reward_minus_random': (
            phases['eval']['mean_reward'] - phases['random']['mean_reward']),
        'eval_exploration_minus_random': (
            phases['eval']['mean_exploration_ratio'] -
            phases['random']['mean_exploration_ratio']),
        'train_last_reward_minus_first': mean(last, 'episode_reward') -
        mean(first, 'episode_reward') if last else 0.0,
        'action_mask_checks': sum(
            int(row.get('action_mask_checks', 0)) for row in records),
        'action_mask_violations': sum(
            int(row.get('action_mask_violations', 0)) for row in records),
    }
    evidence['overfit_gate_passed'] = bool(
        phases['eval']['episodes'] and phases['random']['episodes'] and
        evidence['eval_reward_minus_random'] > 0.0 and
        evidence['eval_exploration_minus_random'] >= 0.0)
    payload = {'phases': phases, 'learning_evidence': evidence,
               'episodes': records}
    with open(output_root / 'overfit_summary.json', 'w') as stream:
        json.dump(payload, stream, indent=2, sort_keys=True, ensure_ascii=False)
        stream.write('\n')
    return payload


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output-root', required=True)
    parser.add_argument('--random-episodes', type=int, default=3)
    parser.add_argument('--train-episodes', type=int, default=12)
    parser.add_argument('--eval-episodes', type=int, default=3)
    parser.add_argument('--scene', type=int, default=1)
    parser.add_argument('--seed', type=int, default=4777)
    parser.add_argument('--max-steps', type=int, default=8)
    parser.add_argument('--max-sim-time', type=float, default=180.0)
    parser.add_argument('--success-known-area-gain', type=float, default=150.0)
    parser.add_argument('--startup-timeout-wall', type=float, default=240.0)
    parser.add_argument('--max-wall-time', type=float, default=900.0)
    parser.add_argument('--settle-seconds', type=float, default=5.0)
    args = parser.parse_args()

    output_root = pathlib.Path(args.output_root).resolve()
    if output_root.exists() and any(output_root.iterdir()):
        raise SystemExit('拒绝覆盖已有过拟合目录: {}'.format(output_root))
    output_root.mkdir(parents=True, exist_ok=True)
    checkpoint = output_root / 'checkpoints' / 'terrain_graph_drl_v0.pt'
    checkpoint.parent.mkdir()
    script = pathlib.Path(__file__).resolve().parent / 'run_drl_episode.py'
    records = []
    episode_index = 0
    phases = (
        ('random', args.random_episodes),
        ('train', args.train_episodes),
        ('eval', args.eval_episodes),
    )
    for phase, count in phases:
        for index in range(1, count + 1):
            episode_index += 1
            run_id = '{}{:02d}'.format(phase, index)
            run_dir = output_root / phase / run_id
            cleanup = cleanup_drl_environment()
            if not cleanup['clean']:
                raise RuntimeError('episode 前清理失败: {}'.format(cleanup['after']))
            command = [
                sys.executable, str(script), '--scene', str(args.scene),
                '--run-dir', str(run_dir), '--seed', str(args.seed),
                '--episode-index', str(episode_index),
                '--max-steps', str(args.max_steps),
                '--max-sim-time', str(args.max_sim_time),
                '--success-known-area-gain', str(args.success_known_area_gain),
                '--startup-timeout-wall', str(args.startup_timeout_wall),
                '--max-wall-time', str(args.max_wall_time),
            ]
            if phase == 'random':
                command += ['--policy-mode', 'random']
            else:
                command += ['--policy-mode', 'terrain_graph_drl',
                            '--checkpoint', str(checkpoint)]
                if phase == 'train':
                    command += ['--training']
                else:
                    command += ['--deterministic']
            print('[DRL-v0] 启动 {} {} seed={}'.format(
                phase, run_id, args.seed), flush=True)
            result = subprocess.run(command, text=True)
            cleanup_drl_environment()
            if result.returncode != 0:
                raise RuntimeError('{} 返回 {}'.format(run_id, result.returncode))
            with open(run_dir / 'episode_summary.json') as stream:
                summary = json.load(stream)
            summary.update({'phase': phase, 'run_id': run_id})
            records.append(summary)
            payload = aggregate(output_root, records)
            print('[DRL-v0] {} reward={:.3f} ratio={:.3f} success={}'.format(
                run_id, summary['episode_reward'], summary['exploration_ratio'],
                summary['success']), flush=True)
            if args.settle_seconds > 0:
                time.sleep(args.settle_seconds)
    payload = aggregate(output_root, records)
    print(json.dumps(payload['learning_evidence'], indent=2,
                     sort_keys=True, ensure_ascii=False), flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
