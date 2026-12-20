#!/usr/bin/env python3
"""新种子 Scene 4 冻结配对资格评估；全部回合原样记录。"""

import datetime as dt
import json
from pathlib import Path
import shutil
import subprocess
import sys

from run_known_goal_scene4_transfer_pair import extract, sha256, write_json


ROOT = Path(__file__).resolve().parents[1]
ARTIFACT = ROOT / 'artifacts/known_goal_v31_heldout_scene4_20261011'
TASK = ROOT / 'config/known_goal_scene4_v1.yaml'
TRAIN_ROOT = ROOT / 'artifacts/ppo_v31/travel020_multigoal_seed7000_20261011'
TRAINED = TRAIN_ROOT / 'checkpoints/latest.pt'
PRE = (ROOT / 'artifacts/known_goal_v3_frozen_pair_20261011/frozen'
       / 'v3_pre_update.pt')
SEEDS = (6411, 6412)
METHODS = ('baseline', 'pre_update', 'v31_short')


def main():
    if not TRAINED.is_file() or not PRE.is_file() or not TASK.is_file():
        raise SystemExit('任务或 checkpoint 尚未准备好')
    progress_file = TRAIN_ROOT / 'progress.json'
    if not progress_file.is_file():
        raise SystemExit('缺少短训进度')
    train_progress = json.loads(progress_file.read_text())
    if (train_progress.get('status') not in ('TARGET_REACHED', 'LIMIT_REACHED') or
            train_progress.get('trained_transitions', 0) < 32 or
            train_progress.get('rollout_updates', 0) < 1):
        raise SystemExit('v3.1 尚未完成一次通过门禁的 PPO 更新')
    frozen = ARTIFACT / 'frozen/v31_short.pt'
    frozen.parent.mkdir(parents=True, exist_ok=True)
    if not frozen.exists():
        shutil.copy2(TRAINED, frozen)
    protocol = {
        'version': 'scene4_v31_heldout_pair_v1',
        'task': str(TASK), 'task_sha256': sha256(TASK),
        'seeds': list(SEEDS), 'methods': list(METHODS),
        'checkpoints_sha256': {'pre_update': sha256(PRE),
                               'v31_short': sha256(frozen)},
        'qualification_only': True,
        'failure_policy': '无候选、超时和未到达均记失败；不覆盖或重试',
        'scope_note': 'Scene 4 未用于 PPO 训练，但先前两种子已用于发现迁移失败；本批新种子未用于调参',
    }
    protocol_path = ARTIFACT / 'protocol.json'
    if protocol_path.exists():
        if json.loads(protocol_path.read_text()) != protocol:
            raise SystemExit('既有配对协议不同，拒绝混合运行')
    else:
        write_json(protocol_path, protocol)
    result_path = ARTIFACT / 'progress.json'
    rows = json.loads(result_path.read_text())['runs'] if result_path.exists() else []
    completed = {(row['seed'], row['method']) for row in rows}
    for seed in SEEDS:
        for method in METHODS:
            if (seed, method) in completed:
                continue
            directory = ARTIFACT / 'scene4_seed{}_{}'.format(seed, method)
            if directory.exists():
                raise SystemExit('存在未登记回合，拒绝覆盖: {}'.format(directory))
            command = [
                sys.executable, str(ROOT / 'scripts/run_known_goal_episode.py'),
                '--task-config', str(TASK), '--run-dir', str(directory),
                '--seed', str(seed), '--gazebo-seed', str(seed),
                '--max-wall-time', '1200', '--policy',
                'baseline' if method == 'baseline' else 'goal_ppo_v3',
            ]
            if method != 'baseline':
                command += ['--checkpoint', str(PRE if method == 'pre_update'
                                                else frozen), '--map-fusion', 'cross']
            if method == 'v31_short':
                command += ['--reward-travel-per-m', '0.20']
            print('开始 Scene4 配对 seed={} method={}'.format(seed, method),
                  flush=True)
            result = subprocess.run(command, check=False)
            rows.append(extract(directory, seed, method, result.returncode))
            write_json(result_path, {
                'protocol': protocol['version'], 'runs': rows,
                'updated_utc': dt.datetime.now(dt.timezone.utc).isoformat(),
            })
            print('结束 seed={} method={} status={} success={}'.format(
                seed, method, rows[-1]['status'], rows[-1]['success']), flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
