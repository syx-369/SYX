#!/usr/bin/env python3
"""独立 v3.1 短训：同一 v3 网络，只改变每米行走奖励并修复终局标记。"""

import hashlib
import json
from pathlib import Path
import sys

from train_known_goal_ppo_v3 import main as train_v3


ROOT = Path(__file__).resolve().parents[1]


def main():
    frozen = ROOT / 'artifacts/known_goal_v3_frozen_pair_20261011/frozen/v3_pre_update.pt'
    tasks = [
        ROOT / 'config/known_goal_scene1_v1.yaml',
        ROOT / 'config/known_goal_scene1_train_goal8_6_v1.yaml',
        ROOT / 'config/known_goal_scene1_train_spawn12_v1.yaml',
    ]
    qualification = ROOT / 'artifacts/ppo_v31/task_qualification_20261011/progress.json'
    if not qualification.is_file():
        raise SystemExit('新训练任务尚未完成独立资格回合')
    rows = json.loads(qualification.read_text())['runs']
    qualified = {row['name']: row for row in rows}
    for name, path in zip(('goal8_6', 'spawn12'), tasks[1:]):
        row = qualified.get(name, {})
        if (row.get('status') != 'VALID' or not row.get('success') or
                row.get('task_sha256') != hashlib.sha256(path.read_bytes()).hexdigest()):
            raise SystemExit('训练任务未通过资格门禁: {}'.format(name))
    arguments = [
        '--root', str(ROOT / 'artifacts/ppo_v31/travel020_multigoal_seed7000_20261011'),
        '--seed', '7000', '--target-trained-transitions', '64',
        '--max-episodes', '12', '--max-decisions-per-episode', '20',
        '--initial-checkpoint', str(frozen), '--map-fusion', 'cross',
        '--update-profile', 'conservative',
        '--reward-travel-per-m', '0.20',
        '--experiment-tag', 'Goal-PPO-v3.1-travel020-multigoal',
    ]
    for path in tasks:
        arguments.extend(('--task-config', str(path)))
    sys.argv = [sys.argv[0]] + arguments + sys.argv[1:]
    return train_v3()


if __name__ == '__main__':
    sys.exit(main())
