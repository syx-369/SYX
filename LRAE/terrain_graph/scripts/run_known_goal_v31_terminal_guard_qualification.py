#!/usr/bin/env python3
"""新种子：非学习基线、冻结 PPO、冻结 PPO＋终点优先守护的串行资格验证。"""

import datetime as dt
import json
from pathlib import Path
import shutil
import subprocess
import sys

from run_known_goal_v31_stage1_validation import (
    extract, read_json, sha256, write_json)
from run_known_goal_v31_path_guard_pair import audit_decisions


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / 'artifacts/known_goal_v31_terminal_guard_qualification_20261013'
SOURCE = (ROOT / 'artifacts/known_goal_v31_guard_hold_qualification_20261013'
          / 'frozen/after.pt')
TASKS = (
    ('scene2', ROOT / 'config/known_goal_scene2_visual.yaml', (7511, 7512)),
    ('scene4', ROOT / 'config/known_goal_scene4_v1.yaml', (7501, 7502)),
)
METHODS = ('baseline', 'after', 'terminal_guard')


def freeze_checkpoint():
    if not SOURCE.is_file():
        raise RuntimeError('缺少训练后冻结 checkpoint')
    source_hash = sha256(SOURCE)
    target = OUTPUT / 'frozen/after.pt'
    target.parent.mkdir(parents=True, exist_ok=True)
    if not target.exists():
        shutil.copy2(SOURCE, target)
    if sha256(target) != source_hash:
        raise RuntimeError('冻结 checkpoint 哈希不一致')
    return target, source_hash


def make_protocol(checkpoint_hash):
    return {
        'version': 'known_goal_v31_terminal_guard_qualification_v1',
        'qualification_only': True,
        'methods': list(METHODS),
        'tasks': [{'name': name, 'path': str(path),
                   'sha256': sha256(path), 'seeds': list(seeds)}
                  for name, path, seeds in TASKS],
        'checkpoint_sha256': checkpoint_hash,
        'terminal_guard_code_sha256': sha256(
            ROOT / 'src/terrain_graph/goal_terminal_guard.py'),
        'terminal_guard_node_sha256': sha256(
            ROOT / 'scripts/known_goal_ppo_v3_terminal_guard_node.py'),
        'episode_runner_sha256': sha256(
            ROOT / 'scripts/run_known_goal_episode.py'),
        'training': False, 'map_fusion': 'cross',
        'reward_travel_per_m': 0.20, 'goal_dwell_hold_sim_s': 0.0,
        'failure_policy': '所有无候选、超时、无效回合原样记录；不重试、不覆盖',
        'scope_note': ('新种子与开发/旧资格种子不重合；Scene 2 是专用 1.5 m 图，'
                       'Scene 4 进入过 PPO 训练；本批不是严格跨场景盲测。'
                       '相同 Gazebo 种子不保证首次观测完全相同。'),
    }


def main():
    frozen, checkpoint_hash = freeze_checkpoint()
    protocol = make_protocol(checkpoint_hash)
    protocol_path = OUTPUT / 'protocol.json'
    if protocol_path.exists() and read_json(protocol_path) != protocol:
        raise RuntimeError('既有资格协议不同，拒绝混合结果')
    if not protocol_path.exists():
        write_json(protocol_path, protocol)
    progress_path = OUTPUT / 'progress.json'
    progress = read_json(progress_path) or {
        'protocol': protocol['version'], 'runs': []}
    rows = progress['runs']
    completed = {(row['scene_id'], row['seed'], row['method']) for row in rows}
    for name, task, seeds in TASKS:
        scene_id = 2 if name == 'scene2' else 4
        for seed in seeds:
            for method in METHODS:
                key = (scene_id, seed, method)
                if key in completed:
                    continue
                run_dir = OUTPUT / ('%s_seed%d_%s' % (name, seed, method))
                if run_dir.exists():
                    raise RuntimeError('存在未登记回合，拒绝覆盖: {}'.format(run_dir))
                if sha256(frozen) != checkpoint_hash:
                    raise RuntimeError('冻结 checkpoint 运行期间改变')
                if make_protocol(checkpoint_hash) != protocol:
                    raise RuntimeError('任务或代码运行期间改变')
                policy = {'baseline': 'baseline', 'after': 'goal_ppo_v3',
                          'terminal_guard': 'goal_ppo_v3_terminal_guard'}[method]
                command = [
                    '/usr/bin/python3', str(ROOT / 'scripts/run_known_goal_episode.py'),
                    '--task-config', str(task), '--run-dir', str(run_dir),
                    '--seed', str(seed), '--gazebo-seed', str(seed),
                    '--max-wall-time', '1200', '--policy', policy,
                    '--reward-travel-per-m', '0.20',
                ]
                if method != 'baseline':
                    command.extend(('--checkpoint', str(frozen),
                                    '--map-fusion', 'cross'))
                print('开始 {} seed={} method={}'.format(name, seed, method),
                      flush=True)
                result = subprocess.run(command, check=False)
                row = extract(run_dir, scene_id, seed, method, result.returncode)
                if method != 'baseline':
                    row.update(audit_decisions(run_dir))
                guard = read_json(run_dir / 'goal_guard_audit.json')
                if guard:
                    row['guard_decisions'] = guard['guard_decisions']
                    row['guard_overrides'] = guard['guard_overrides']
                row['dwell_hold_events'] = sum(
                    bool(line.strip()) for line in
                    (run_dir / 'goal_dwell_hold.jsonl').read_text().splitlines()
                ) if (run_dir / 'goal_dwell_hold.jsonl').exists() else 0
                rows.append(row)
                completed.add(key)
                progress['updated_utc'] = dt.datetime.now(
                    dt.timezone.utc).isoformat()
                write_json(progress_path, progress)
                print('结束 {} seed={} method={} status={} success={} overrides={}'.format(
                    name, seed, method, row['status'], row['success'],
                    row.get('guard_overrides')), flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
