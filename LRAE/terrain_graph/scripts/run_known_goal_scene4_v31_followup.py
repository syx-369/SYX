#!/usr/bin/env python3
"""新 v3.1 在 Scene 4 的冻结补测；按相同任务/种子对照既有三方法。"""

import datetime as dt
import json
from pathlib import Path
import shutil
import subprocess
import sys

from run_known_goal_scene4_transfer_pair import extract, sha256, write_json


ROOT = Path(__file__).resolve().parents[1]
ARTIFACT = ROOT / 'artifacts/known_goal_scene4_v31_followup_20261011'
TASK = ROOT / 'config/known_goal_scene4_v1.yaml'
TRAIN_ROOT = ROOT / 'artifacts/ppo_v31/travel020_multigoal_seed7000_20261011'
TRAINED = TRAIN_ROOT / 'checkpoints/latest.pt'
SEEDS = (6401, 6402)


def main():
    if not TRAINED.is_file():
        raise SystemExit('v3.1 训练 checkpoint 尚不存在')
    train_progress = json.loads((TRAIN_ROOT / 'progress.json').read_text())
    if (train_progress.get('status') not in ('TARGET_REACHED', 'LIMIT_REACHED') or
            train_progress.get('trained_transitions', 0) < 32 or
            train_progress.get('rollout_updates', 0) < 1):
        raise SystemExit('v3.1 短训尚未通过最小更新门禁')
    frozen = ARTIFACT / 'frozen/v31_short.pt'
    frozen.parent.mkdir(parents=True, exist_ok=True)
    if not frozen.exists():
        shutil.copy2(TRAINED, frozen)
    protocol = {
        'version': 'scene4_v31_followup_v1',
        'qualification_only': True,
        'task': str(TASK), 'task_sha256': sha256(TASK),
        'seeds': list(SEEDS), 'checkpoint_sha256': sha256(frozen),
        'paired_reference': str(ROOT / 'artifacts/known_goal_scene4_transfer_20261011/progress.json'),
        'reference_methods': ['baseline', 'pre_update', 'post_update'],
        'note': '同任务同 Gazebo seed 的后续批次；非严格同步仿真重放，不是盲测场景',
    }
    protocol_file = ARTIFACT / 'protocol.json'
    if protocol_file.exists():
        if json.loads(protocol_file.read_text()) != protocol:
            raise SystemExit('Scene 4 v3.1 补测协议变化，拒绝续跑')
    else:
        write_json(protocol_file, protocol)
    progress_file = ARTIFACT / 'progress.json'
    rows = json.loads(progress_file.read_text())['runs'] if progress_file.exists() else []
    completed = {row['seed'] for row in rows}
    for seed in SEEDS:
        if seed in completed:
            continue
        directory = ARTIFACT / 'scene4_seed{}_v31_short'.format(seed)
        if directory.exists():
            raise SystemExit('存在未登记回合，拒绝覆盖: {}'.format(directory))
        command = [
            sys.executable, str(ROOT / 'scripts/run_known_goal_episode.py'),
            '--task-config', str(TASK), '--run-dir', str(directory),
            '--policy', 'goal_ppo_v3', '--checkpoint', str(frozen),
            '--map-fusion', 'cross', '--reward-travel-per-m', '0.20',
            '--seed', str(seed), '--gazebo-seed', str(seed),
            '--smoke-max-decisions', '80', '--max-wall-time', '1200',
        ]
        print('开始 Scene4 v3.1 seed={}'.format(seed), flush=True)
        completed_run = subprocess.run(command, check=False)
        rows.append(extract(directory, seed, 'v31_short', completed_run.returncode))
        write_json(progress_file, {
            'protocol': protocol['version'], 'runs': rows,
            'updated_utc': dt.datetime.now(dt.timezone.utc).isoformat(),
        })
        print('结束 Scene4 v3.1 seed={} success={} status={}'.format(
            seed, rows[-1]['success'], rows[-1]['status']), flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
