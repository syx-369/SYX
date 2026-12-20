#!/usr/bin/env python3
"""按相同任务和种子串行比较 PPO-v3 更新前后冻结 checkpoint。"""

import argparse
import datetime as dt
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys


def digest(path):
    value = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            value.update(block)
    return value.hexdigest()


def write_json(path, value):
    temporary = path.with_suffix(path.suffix + '.tmp')
    temporary.write_text(json.dumps(value, ensure_ascii=False, indent=2,
                                    sort_keys=True, allow_nan=False) + '\n',
                         encoding='utf-8')
    temporary.replace(path)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--root', type=Path, required=True)
    parser.add_argument('--initial-checkpoint', type=Path, required=True)
    parser.add_argument('--updated-checkpoint', type=Path, required=True)
    parser.add_argument('--seeds', type=int, nargs='+', default=[6102, 6103])
    args = parser.parse_args()
    if len(set(args.seeds)) != len(args.seeds):
        raise SystemExit('种子重复')
    if args.root.exists() and any(args.root.iterdir()):
        raise SystemExit('拒绝覆盖已有评估目录: ' + str(args.root))
    args.root.mkdir(parents=True, exist_ok=True)
    frozen = {}
    for name, source in (('initial', args.initial_checkpoint),
                         ('updated', args.updated_checkpoint)):
        if not source.is_file():
            raise SystemExit('缺少 checkpoint: ' + str(source))
        target = args.root / (name + '.pt')
        shutil.copy2(source, target)
        if digest(target) != digest(source):
            raise RuntimeError('checkpoint 冻结拷贝校验失败')
        frozen[name] = target
    package = Path(__file__).resolve().parents[1]
    task = package / 'config/known_goal_scene1_v0.yaml'
    tasks = []
    for index, seed in enumerate(args.seeds):
        order = ('initial', 'updated') if index % 2 == 0 else ('updated', 'initial')
        tasks.extend({'seed': seed, 'policy': name} for name in order)
    protocol = {
        'version': 'goal-ppo-v3-prepost-matched-diagnostic-v1',
        'task': str(task), 'task_sha256': digest(task),
        'checkpoint_sha256': {name: digest(path) for name, path in frozen.items()},
        'seeds': args.seeds, 'tasks': tasks, 'training': False,
        'gui': False, 'rviz': False, 'max_wall_time_s': 1600,
        'formal_eligible': False,
        'note': '目标几何状态仍为 PROVISIONAL；仅诊断更新前后模型，不作论文正式结果',
    }
    write_json(args.root / 'protocol.json', protocol)
    rows = []
    for task_spec in tasks:
        name = 'seed{}_{}'.format(task_spec['seed'], task_spec['policy'])
        run_dir = args.root / name
        command = [
            '/usr/bin/python3', str(package / 'scripts/run_known_goal_episode.py'),
            '--policy', 'goal_ppo_v3', '--map-fusion', 'cross',
            '--checkpoint', str(frozen[task_spec['policy']]),
            '--seed', str(task_spec['seed']), '--run-dir', str(run_dir),
            '--max-wall-time', '1600',
        ]
        print('开始', name, flush=True)
        result = subprocess.run(command, check=False)
        metadata_path = run_dir / 'run_metadata.json'
        metadata = json.loads(metadata_path.read_text()) if metadata_path.exists() else {}
        if result.returncode != 0 or metadata.get('status') != 'VALID':
            write_json(args.root / 'progress.json', {
                'status': 'INVALID', 'completed': len(rows), 'target': len(tasks),
                'failed_run': name, 'rows': rows})
            return 2
        if metadata.get('training') or metadata.get('seed') != task_spec['seed']:
            raise RuntimeError('冻结评估元数据不匹配: ' + name)
        if metadata.get('task_sha256') != protocol['task_sha256']:
            raise RuntimeError('任务配置哈希变化: ' + name)
        if any(digest(path) != protocol['checkpoint_sha256'][key]
               for key, path in frozen.items()):
            raise RuntimeError('冻结 checkpoint 被修改')
        summary = json.loads((run_dir / 'episode_summary.json').read_text())
        monitor = json.loads((run_dir / 'known_goal_result.json').read_text())
        rows.append({
            **task_spec, 'run_dir': str(run_dir),
            'success': bool(summary['success']),
            'finish_reason': summary['finish_reason'],
            'decisions': int(summary['episode_steps']),
            'path_length_m': float(summary['path_length_m']),
            'final_goal_error_m': float(monitor['last_goal_error_m']),
        })
        write_json(args.root / 'progress.json', {
            'status': 'RUNNING' if len(rows) < len(tasks) else 'COMPLETE',
            'completed': len(rows), 'target': len(tasks), 'rows': rows,
            'updated_utc': dt.datetime.now(dt.timezone.utc).isoformat()})
        print('完成', name, 'success=', summary['success'],
              'error_m=', monitor['last_goal_error_m'], flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
