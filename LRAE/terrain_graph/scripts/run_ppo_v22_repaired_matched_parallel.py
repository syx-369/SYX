#!/usr/bin/env python3
"""两个隔离 ROS/Gazebo 实例的 Scene 1 冻结匹配资格评估。"""

import argparse
import concurrent.futures
import csv
import datetime as dt
import hashlib
import json
import os
from pathlib import Path
import shutil
import socket
import statistics
import subprocess
import threading

from run_ppo_v2_matched_evaluation import predecision_startup_failure


PACKAGE = Path(__file__).resolve().parents[1]
SEEDS = (6777, 6778, 6779, 6780, 6781)
POLICIES = ('ppo_v22', 'ppo_v1', 'legal_random')
WORKERS = ((11321, 11351), (11322, 11352))
HORIZON = dict(max_steps=100, max_sim_time_s=850.0, max_wall_time_s=1500.0,
               initial_settle_sim_s=2.0, candidate_wait_timeout_sim_s=20.0)


def utc_now():
    return dt.datetime.now(dt.timezone.utc).isoformat()


def read(path):
    return json.loads(Path(path).read_text())


def write(path, value):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(path.suffix + '.tmp')
    temporary.write_text(json.dumps(value, ensure_ascii=False, indent=2,
                                    sort_keys=True, allow_nan=False) + '\n')
    temporary.replace(path)


def sha(path):
    digest = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for part in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(part)
    return digest.hexdigest()


def freeze(source, target):
    source = Path(source).resolve()
    target = Path(target)
    if not source.is_file():
        raise RuntimeError('缺少 checkpoint: ' + str(source))
    target.parent.mkdir(parents=True, exist_ok=True)
    if target.exists() and sha(target) != sha(source):
        raise RuntimeError('已有冻结 checkpoint 哈希不匹配: ' + str(target))
    if not target.exists():
        shutil.copy2(source, target)
    return sha(target)


def tasks():
    result = []
    for position, seed in enumerate(SEEDS):
        order = POLICIES[position % 3:] + POLICIES[:position % 3]
        for rank, policy in enumerate(order):
            result.append(dict(seed=seed, policy=policy, order=rank + 1))
    return result


def row_for(directory, task, worker_index, attempts):
    summary = read(directory / 'episode_summary.json')
    audit = read(directory / 'ppo_episode_audit.json')
    with (directory / 'transitions.csv').open() as stream:
        transitions = list(csv.DictReader(stream))
    distance = float(summary['path_length_m'])
    area = float(summary['known_area_gain_m2'])
    risk = float(summary['terrain_cost_risk_m'])
    return dict(**task, worker=worker_index, run_dir=str(directory),
                startup_attempts=attempts,
                finish_reason=summary['finish_reason'],
                known_area_gain_m2=area, path_length_m=distance,
                terrain_cost_risk_m=risk,
                area_per_path=area / max(distance, 1e-9),
                terrain_cost_per_path=risk / max(distance, 1e-9),
                failures=int(summary['failure_count']),
                transitions=int(audit['transitions']),
                decision_transitions=int(audit['decision_transition_count']),
                mask_violations=int(summary['action_mask_violations']),
                reached=sum(t['outcome'] == 'REACHED' for t in transitions),
                success_is_known_area_proxy=summary.get(
                    'success_is_known_area_proxy'),
                candidate_distribution=audit['candidate_distribution'])


def run_episode(root, task, worker_index, frozen):
    seed, policy = task['seed'], task['policy']
    base = root / 'episodes' / 'seed{}_{}'.format(seed, policy)
    ros_port, gazebo_port = WORKERS[worker_index]
    environment = os.environ.copy()
    environment.update(ROS_MASTER_URI='http://localhost:{}'.format(ros_port),
                       GAZEBO_MASTER_URI='http://localhost:{}'.format(
                           gazebo_port), ROS_HOSTNAME='localhost',
                       ROS_DISTRO='noetic')
    if policy == 'ppo_v1':
        entry = 'run_ppo_episode.py'
        launch = 'ppo_closed_loop_v1_repaired_long_horizon.launch'
        checkpoint = frozen['ppo_v1']
    else:
        entry = 'run_ppo_v22_episode.py'
        launch = 'ppo_closed_loop_v22_long_horizon.launch'
        checkpoint = frozen['ppo_v22']
    attempts = []
    for attempt in range(3):
        directory = base if attempt == 0 else base.with_name(
            base.name + '_startup_retry{:02d}'.format(attempt))
        metadata_path = directory / 'run_metadata.json'
        if metadata_path.exists():
            if read(metadata_path).get('status') != 'VALID':
                raise RuntimeError('已有回合状态无效，拒绝覆盖: ' + str(directory))
        elif directory.exists():
            raise RuntimeError('已有未登记目录，拒绝覆盖: ' + str(directory))
        else:
            command = ['/usr/bin/python3', str(PACKAGE / 'scripts' / entry),
                       '--scene', '1', '--run-dir', str(directory),
                       '--seed', str(seed), '--episode-index', str(seed - 6776),
                       '--checkpoint', str(checkpoint),
                       '--closed-launch', launch,
                       '--max-steps', str(HORIZON['max_steps']),
                       '--max-sim-time', str(HORIZON['max_sim_time_s']),
                       '--max-wall-time', str(HORIZON['max_wall_time_s']),
                       '--initial-observation-settle-sim', str(
                           HORIZON['initial_settle_sim_s']),
                       '--candidate-wait-timeout-sim', str(
                           HORIZON['candidate_wait_timeout_sim_s'])]
            if policy == 'legal_random':
                command.extend(('--policy-mode', 'random'))
            else:
                command.append('--deterministic')
            result = subprocess.run(command, env=environment, check=False)
            if result.returncode != 0:
                raise RuntimeError('回合启动/运行错误: ' + str(directory))
        required = ('episode_summary.json', 'ppo_episode_audit.json',
                    'rollout.jsonl', 'transitions.csv')
        if not all((directory / name).exists() for name in required):
            raise RuntimeError('回合证据缺失: ' + str(directory))
        startup_failure = predecision_startup_failure(directory)
        attempts.append(dict(run_dir=str(directory),
                             predecision_startup_failure=startup_failure))
        if not startup_failure:
            metadata = read(metadata_path)
            if metadata.get('training') or metadata.get('seed') != seed:
                raise RuntimeError('回合训练/种子配置错误: ' + str(directory))
            expected_deterministic = policy != 'legal_random'
            if metadata.get('deterministic') != expected_deterministic:
                raise RuntimeError('策略采样模式错误: ' + str(directory))
            return row_for(directory, task, worker_index, attempts)
    raise RuntimeError('冷启动无效重试耗尽: {} {}'.format(seed, policy))


def summarize(rows):
    fields = ('known_area_gain_m2', 'path_length_m', 'area_per_path',
              'terrain_cost_risk_m', 'terrain_cost_per_path', 'failures')
    return {policy: {name: statistics.mean(
        row[name] for row in rows if row['policy'] == policy)
        for name in fields} for policy in POLICIES}


def check_ports():
    for ports in WORKERS:
        for port in ports:
            with socket.socket() as sock:
                if sock.connect_ex(('127.0.0.1', port)) == 0:
                    raise RuntimeError('并行端口已占用: {}'.format(port))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--root', required=True)
    parser.add_argument('--v22-checkpoint', required=True)
    parser.add_argument('--v1-checkpoint', required=True)
    parser.add_argument('--dry-run', action='store_true')
    args = parser.parse_args()
    plan = tasks()
    if args.dry_run:
        print(json.dumps(dict(seeds=SEEDS, tasks=plan, workers=WORKERS,
                              horizon=HORIZON), ensure_ascii=False, indent=2))
        return 0
    check_ports()
    root = Path(args.root).resolve()
    root.mkdir(parents=True, exist_ok=True)
    frozen = {'ppo_v22': root / 'frozen_checkpoints' / 'ppo_v22.pt',
              'ppo_v1': root / 'frozen_checkpoints' / 'ppo_v1.pt'}
    hashes = {'ppo_v22': freeze(args.v22_checkpoint, frozen['ppo_v22']),
              'ppo_v1': freeze(args.v1_checkpoint, frozen['ppo_v1'])}
    protocol = dict(version='repaired-long-horizon-matched-parallel-v1',
                    scene=1, spawn=[-14.0, -14.0, 0.3], seeds=SEEDS,
                    tasks=plan, workers=WORKERS, horizon=HORIZON,
                    checkpoint_sha256=hashes, training=False,
                    model_selection='update_003 chosen from separate 2-seed pilot',
                    evidence_scope='新种子资格评估；非最终统计显著性结论',
                    reward_comparison='v1 与 v2.2 reward 语义不同；只主比较共同物理指标',
                    v1_launch='ppo_closed_loop_v1_repaired_long_horizon.launch',
                    v22_launch='ppo_closed_loop_v22_long_horizon.launch')
    protocol_path = root / 'protocol.json'
    if protocol_path.exists() and read(protocol_path) != json.loads(
            json.dumps(protocol)):
        raise RuntimeError('已有协议不一致，拒绝混写')
    if not protocol_path.exists():
        write(protocol_path, protocol)
    rows = []
    lock = threading.Lock()
    stop = threading.Event()

    def worker(index):
        for task in plan[index::len(WORKERS)]:
            if stop.is_set():
                return
            try:
                row = run_episode(root, task, index, frozen)
                if any(sha(frozen[name]) != digest
                       for name, digest in hashes.items()):
                    raise RuntimeError('冻结 checkpoint 被修改')
                with lock:
                    rows.append(row)
                    rows.sort(key=lambda item: (
                        item['seed'], item['order']))
                    write(root / 'progress.json', dict(
                        status='RUNNING', completed_runs=len(rows),
                        target_runs=len(plan), rows=rows,
                        checkpoint_frozen=True, updated_utc=utc_now()))
                print('EVAL seed={} policy={} area/path={:.4f} risk/path={:.4f}'.format(
                    task['seed'], task['policy'], row['area_per_path'],
                    row['terrain_cost_per_path']), flush=True)
            except Exception:
                stop.set()
                raise

    try:
        with concurrent.futures.ThreadPoolExecutor(
                max_workers=len(WORKERS)) as executor:
            futures = [executor.submit(worker, index)
                       for index in range(len(WORKERS))]
            for future in concurrent.futures.as_completed(futures):
                future.result()
        if len(rows) != len(plan):
            raise RuntimeError('回合数不足: {}/{}'.format(len(rows), len(plan)))
        result = dict(status='COMPLETED', completed_utc=utc_now(),
                      rows=rows, means=summarize(rows), protocol=protocol,
                      checkpoint_frozen=True)
        write(root / 'summary.json', result)
        write(root / 'progress.json', dict(
            status='COMPLETED', completed_runs=len(rows),
            target_runs=len(plan), means=result['means'],
            checkpoint_frozen=True, completed_utc=result['completed_utc']))
        return 0
    except Exception as error:
        write(root / 'failure.json', dict(error=repr(error),
              failed_utc=utc_now(), completed_runs=len(rows), rows=rows))
        raise


if __name__ == '__main__':
    raise SystemExit(main())
