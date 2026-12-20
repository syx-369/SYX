#!/usr/bin/env python3
"""v3.1 短训后冻结配对资格评估；不是论文正式多场景结果。"""

import datetime as dt
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys


ROOT = Path(__file__).resolve().parents[1]
ARTIFACT = ROOT / 'artifacts/known_goal_v31_qualification_20261011'
TASK = ROOT / 'config/known_goal_scene1_v1.yaml'
TRAINED = (ROOT / 'artifacts/ppo_v31/travel020_multigoal_seed7000_20261011'
           / 'checkpoints/latest.pt')
PRE = (ROOT / 'artifacts/known_goal_v3_frozen_pair_20261011/frozen'
       / 'v3_pre_update.pt')
SEEDS = (6501, 6502)
METHODS = ('baseline', 'pre_update', 'v31_short')


def sha256(path):
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(block)
    return digest.hexdigest()


def write_json(path, payload):
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(path.suffix + '.tmp')
    temporary.write_text(json.dumps(payload, ensure_ascii=False, indent=2,
                                    allow_nan=False) + '\n', encoding='utf-8')
    temporary.replace(path)


def read_result(directory, method, seed, code):
    meta_file = directory / 'run_metadata.json'
    meta = json.loads(meta_file.read_text()) if meta_file.exists() else {}
    summary = meta.get('episode_summary') or {}
    monitor = meta.get('goal_monitor') or {}
    risk_file = directory / 'trajectory_risk_eval.json'
    risk = json.loads(risk_file.read_text()) if risk_file.exists() else {}
    start = monitor.get('first_pose_sim_time_s')
    end = monitor.get('last_pose_sim_time_s')
    return {
        'seed': seed, 'method': method, 'run_dir': str(directory),
        'return_code': code, 'status': meta.get('status', 'MISSING_METADATA'),
        'success': monitor.get('status') == 'REACHED',
        'finish_reason': summary.get('finish_reason'),
        'decisions': summary.get('episode_steps'),
        'goal_error_m': monitor.get('last_goal_error_m'),
        'path_length_m': monitor.get('last_path_length_m'),
        'sim_duration_s': end - start if start is not None and end is not None else None,
        'risk_integral_m': risk.get('risk_integral_m'),
        'risk_known_m': risk.get('known_distance_m'),
        'unknown_distance_m': risk.get('unknown_distance_m'),
        'formal_eligible': meta.get('formal_eligible', False),
    }


def main():

    if not TRAINED.is_file() or not PRE.is_file() or not TASK.is_file():
        raise SystemExit('任务或 checkpoint 尚未准备好')
    frozen = ARTIFACT / 'frozen/v31_short.pt'
    training_progress = json.loads((TRAINED.parents[1] / 'progress.json').read_text())
    if (training_progress.get('trained_transitions', 0) < 32 or
            training_progress.get('rollout_updates', 0) < 1):
        raise SystemExit('v3.1 尚未达到至少一次 PPO 更新的短训门禁')
    if training_progress.get('status') not in ('TARGET_REACHED', 'LIMIT_REACHED'):
        raise SystemExit('v3.1 训练还在运行或异常中止')
    frozen.parent.mkdir(parents=True, exist_ok=True)
    if not frozen.exists():
        shutil.copy2(TRAINED, frozen)
    hashes = {
        'task': sha256(TASK), 'pre_update': sha256(PRE),
        'v31_short': sha256(frozen),
    }
    protocol = {
        'version': 'known_goal_v31_short_qualification_v1',
        'qualification_only': True,
        'task': str(TASK), 'seeds': list(SEEDS), 'methods': list(METHODS),
        'hashes': hashes,
        'max_subgoal_decisions': 100,
        'failure_policy': '失败按原值入表；不覆盖或重试',
    }
    protocol_file = ARTIFACT / 'protocol.json'
    if protocol_file.exists():
        if json.loads(protocol_file.read_text()) != protocol:
            raise SystemExit('已有资格评估协议不同，拒绝续跑')
    else:
        write_json(protocol_file, protocol)
    progress_file = ARTIFACT / 'progress.json'
    rows = json.loads(progress_file.read_text())['runs'] if progress_file.exists() else []
    completed = {(row['seed'], row['method']) for row in rows}
    for seed in SEEDS:
        for method in METHODS:
            if (seed, method) in completed:
                continue
            directory = ARTIFACT / 'scene1_seed{}_{}'.format(seed, method)
            if directory.exists():
                raise SystemExit('存在未登记回合目录，拒绝覆盖: {}'.format(directory))
            command = [
                sys.executable, str(ROOT / 'scripts/run_known_goal_episode.py'),
                '--task-config', str(TASK), '--run-dir', str(directory),
                '--seed', str(seed), '--gazebo-seed', str(seed),
                '--smoke-max-decisions', '100', '--max-wall-time', '1200',
                '--policy', 'baseline' if method == 'baseline' else 'goal_ppo_v3',
            ]
            if method != 'baseline':
                command += ['--checkpoint', str(PRE if method == 'pre_update' else frozen),
                            '--map-fusion', 'cross']
            if method == 'v31_short':
                command += ['--reward-travel-per-m', '0.20']
            print('开始 v3.1 资格评估 seed={} method={}'.format(seed, method), flush=True)
            result = subprocess.run(command, check=False)
            rows.append(read_result(directory, method, seed, result.returncode))
            write_json(progress_file, {
                'protocol': protocol['version'], 'runs': rows,
                'updated_utc': dt.datetime.now(dt.timezone.utc).isoformat(),
            })
            print('结束 seed={} method={} success={} status={}'.format(
                seed, method, rows[-1]['success'], rows[-1]['status']), flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
