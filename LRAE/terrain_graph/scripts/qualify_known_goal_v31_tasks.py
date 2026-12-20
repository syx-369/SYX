#!/usr/bin/env python3
"""新训练起终点资格测试：只用非学习基线，不重试或覆盖失败。"""

import datetime as dt
import hashlib
import json
from pathlib import Path
import subprocess
import sys


ROOT = Path(__file__).resolve().parents[1]
ARTIFACT = ROOT / 'artifacts/ppo_v31/task_qualification_20261011'
TASKS = (
    ('goal8_6', ROOT / 'config/known_goal_scene1_train_goal8_6_v1.yaml', 6601),
    ('spawn12', ROOT / 'config/known_goal_scene1_train_spawn12_v1.yaml', 6602),
)


def write_json(path, payload):
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(path.suffix + '.tmp')
    temporary.write_text(json.dumps(payload, ensure_ascii=False, indent=2,
                                    allow_nan=False) + '\n', encoding='utf-8')
    temporary.replace(path)


def main():
    task_hashes = {}
    for name, config, _ in TASKS:
        if not config.is_file():
            raise SystemExit('缺少任务配置: {}'.format(config))
        task_hashes[name] = hashlib.sha256(config.read_bytes()).hexdigest()
    protocol = {
        'version': 'v31_training_task_qualification_v1',
        'tasks': [{'name': name, 'config': str(config), 'seed': seed,
                   'sha256': task_hashes[name]} for name, config, seed in TASKS],
        'policy': 'baseline', 'qualification_only': True,
        'failure_policy': '未到达记失败，不自动重试或调任务点',
    }
    protocol_file = ARTIFACT / 'protocol.json'
    if protocol_file.exists():
        if json.loads(protocol_file.read_text()) != protocol:
            raise SystemExit('任务资格协议变化，拒绝混合运行')
    else:
        write_json(protocol_file, protocol)
    progress_file = ARTIFACT / 'progress.json'
    rows = json.loads(progress_file.read_text())['runs'] if progress_file.exists() else []
    completed = {row['name'] for row in rows}
    for name, config, seed in TASKS:
        if name in completed:
            continue
        directory = ARTIFACT / '{}_seed{}'.format(name, seed)
        if directory.exists():
            raise SystemExit('存在未登记回合，拒绝覆盖: {}'.format(directory))
        command = [
            sys.executable, str(ROOT / 'scripts/run_known_goal_episode.py'),
            '--task-config', str(config), '--run-dir', str(directory),
            '--policy', 'baseline', '--seed', str(seed),
            '--gazebo-seed', str(seed), '--smoke-max-decisions', '100',
            '--max-wall-time', '1200',
        ]
        print('训练任务资格检查: {}'.format(name), flush=True)
        completed_run = subprocess.run(command, check=False)
        meta_file = directory / 'run_metadata.json'
        meta = json.loads(meta_file.read_text()) if meta_file.exists() else {}
        summary = meta.get('episode_summary') or {}
        monitor = meta.get('goal_monitor') or {}
        rows.append({
            'name': name, 'seed': seed, 'task_sha256': task_hashes[name],
            'run_dir': str(directory), 'return_code': completed_run.returncode,
            'status': meta.get('status', 'MISSING_METADATA'),
            'success': monitor.get('status') == 'REACHED',
            'finish_reason': summary.get('finish_reason'),
            'path_length_m': monitor.get('last_path_length_m'),
            'final_goal_error_m': monitor.get('last_goal_error_m'),
        })
        write_json(progress_file, {
            'protocol': protocol['version'], 'runs': rows,
            'updated_utc': dt.datetime.now(dt.timezone.utc).isoformat(),
        })
    return 0 if (len(rows) == len(TASKS) and
                 all(row['status'] == 'VALID' and row['success'] for row in rows)) else 2


if __name__ == '__main__':
    sys.exit(main())
