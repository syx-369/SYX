#!/usr/bin/env python3
"""新种子 Scene 2/4：基线、训练前后 PPO、守护加到达停留的冻结资格比较。"""

import argparse
import datetime as dt
import json
from pathlib import Path
import shutil
import subprocess
import sys

from run_known_goal_v31_stage1_validation import extract, read_json, sha256, write_json
from run_known_goal_v31_path_guard_pair import audit_decisions


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / 'artifacts/known_goal_v31_guard_hold_qualification_20261013'
SOURCE = ROOT / 'artifacts/known_goal_v31_stage1_validation_20261013/frozen'
CHECKPOINTS = {'before': SOURCE / 'before.pt', 'after': SOURCE / 'after.pt'}
TASKS = (
    ('scene2', ROOT / 'config/known_goal_scene2_visual.yaml', (7411, 7412, 7413)),
    ('scene4', ROOT / 'config/known_goal_scene4_v1.yaml', (7401, 7402, 7403)),
)
METHODS = ('baseline', 'before', 'after', 'after_guard_hold')
HOLD_SIM_S = 2.5


def freeze_checkpoints():
    result = {}
    hashes = {}
    for name, source in CHECKPOINTS.items():
        if not source.is_file():
            raise RuntimeError('缺少冻结 checkpoint: {}'.format(source))
        original = sha256(source)
        destination = OUTPUT / 'frozen' / (name + '.pt')
        destination.parent.mkdir(parents=True, exist_ok=True)
        if not destination.exists():
            shutil.copy2(source, destination)
        if sha256(destination) != original:
            raise RuntimeError('新目录 checkpoint 哈希不一致: {}'.format(name))
        result[name], hashes[name] = destination, original
    return result, hashes


def protocol_for(hashes):
    return {
        'version': 'known_goal_v31_guard_hold_qualification_v1',
        'qualification_only': True,
        'methods': list(METHODS),
        'tasks': [
            {'name': name, 'path': str(path), 'sha256': sha256(path),
             'seeds': list(seeds)} for name, path, seeds in TASKS],
        'checkpoint_sha256': hashes,
        'guard_code_sha256': sha256(ROOT / 'src/terrain_graph/goal_path_guard.py'),
        'guard_node_sha256': sha256(ROOT / 'scripts/known_goal_ppo_v3_path_guard_node.py'),
        'dwell_node_sha256': sha256(ROOT / 'scripts/known_goal_policy_node.py'),
        'guard_hold_sim_s': HOLD_SIM_S,
        'training': False,
        'map_fusion': 'cross',
        'reward_travel_per_m': 0.20,
        'initial_settle_sim_s': None,
        'failure_policy': '无候选、超时和无效回合均保留；不自动重试或覆盖',
        'scope_note': ('开发种子 7301/7311 不在本批。Scene 2 为专用 1.5 m 图和既有'
                       '可视化目标资格任务；Scene 4 已用于 PPO 训练与守护开发。'
                       '同 Gazebo 种子不保证首帧观测一致，本批不是盲测。'),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--initialize-only', action='store_true')
    args = parser.parse_args()
    frozen, hashes = freeze_checkpoints()
    protocol = protocol_for(hashes)
    protocol_path = OUTPUT / 'protocol.json'
    if protocol_path.exists() and read_json(protocol_path) != protocol:
        raise RuntimeError('既有资格协议不同，拒绝混合结果')
    if not protocol_path.exists():
        write_json(protocol_path, protocol)
    if args.initialize_only:
        print('已冻结新种子守护资格协议:', OUTPUT, flush=True)
        return 0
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
                    raise RuntimeError('已有未登记回合，拒绝覆盖: {}'.format(run_dir))
                if any(sha256(frozen[label]) != hashes[label] for label in frozen):
                    raise RuntimeError('运行期间冻结 checkpoint 发生改变')
                if protocol_for(hashes) != protocol:
                    raise RuntimeError('运行期间任务或守护代码发生改变')
                policy = ('baseline' if method == 'baseline' else
                          'goal_ppo_v3_guard' if method == 'after_guard_hold'
                          else 'goal_ppo_v3')
                command = [
                    '/usr/bin/python3', str(ROOT / 'scripts/run_known_goal_episode.py'),
                    '--task-config', str(task), '--run-dir', str(run_dir),
                    '--seed', str(seed), '--gazebo-seed', str(seed),
                    '--max-wall-time', '1200', '--policy', policy,
                    '--reward-travel-per-m', '0.20',
                ]
                if method != 'baseline':
                    checkpoint = frozen['after' if method == 'after_guard_hold'
                                        else method]
                    command.extend(('--checkpoint', str(checkpoint),
                                    '--map-fusion', 'cross'))
                if method == 'after_guard_hold':
                    command.extend(('--goal-dwell-hold-sim-s', str(HOLD_SIM_S)))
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
                    1 for line in (run_dir / 'goal_dwell_hold.jsonl').read_text().splitlines()
                    if line.strip()) if (run_dir / 'goal_dwell_hold.jsonl').exists() else 0
                rows.append(row)
                completed.add(key)
                progress['updated_utc'] = dt.datetime.now(dt.timezone.utc).isoformat()
                write_json(progress_path, progress)
                print('结束 {} seed={} method={} status={} success={} overrides={}'.format(
                    name, seed, method, row['status'], row['success'],
                    row.get('guard_overrides')), flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
