#!/usr/bin/env python3
"""冻结 v3.1 与路径约束的 Scene 4 新种子配对资格评估。"""

import datetime as dt
import json
from pathlib import Path
import subprocess
import sys

from run_known_goal_scene4_transfer_pair import extract, sha256, write_json


ROOT = Path(__file__).resolve().parents[1]
TASK = ROOT / 'config/known_goal_scene4_v1.yaml'
CHECKPOINT = (ROOT / 'artifacts/known_goal_v31_heldout_scene4_20261011'
              / 'frozen/v31_short.pt')
ARTIFACT = ROOT / 'artifacts/known_goal_v31_path_guard_pair_20261012'
SEEDS = (6421, 6422)


def audit_decisions(directory):
    decision_path = directory / 'goal_decisions.jsonl'
    rollout_path = directory / 'rollout.jsonl'
    decisions = ([json.loads(line) for line in decision_path.read_text().splitlines()]
                 if decision_path.exists() else [])
    transitions = ([json.loads(line) for line in rollout_path.read_text().splitlines()]
                   if rollout_path.exists() else [])
    invalid_actions = 0
    for transition in transitions:
        legal_ids = {item['node_id'] for item in
                     transition['observation']['candidates']}
        invalid_actions += transition['node_id'] not in legal_ids
    return {
        'logged_decisions': len(decisions),
        'rollout_transitions': len(transitions),
        'decision_transition_count_match': len(decisions) == len(transitions),
        'decision_transition_id_match': (
            len(decisions) == len(transitions) and all(
                decision['node_id'] == transition['node_id']
                for decision, transition in zip(decisions, transitions))),
        'illegal_action_count': invalid_actions,
    }
METHODS = ('v31', 'v31_path_guard')


def main():
    if not TASK.is_file() or not CHECKPOINT.is_file():
        raise SystemExit('任务配置或冻结 checkpoint 缺失')
    protocol = {
        'version': 'scene4_v31_path_guard_pair_v2',
        'task': str(TASK),
        'task_sha256': sha256(TASK),
        'checkpoint': str(CHECKPOINT),
        'checkpoint_sha256': sha256(CHECKPOINT),
        'guard_code_sha256': sha256(
            ROOT / 'src/terrain_graph/goal_path_guard.py'),
        'guard_node_sha256': sha256(
            ROOT / 'scripts/known_goal_ppo_v3_path_guard_node.py'),
        'seeds': list(SEEDS),
        'methods': list(METHODS),
        'reward_travel_per_m': 0.20,
        'training': False,
        'map_fusion': 'cross',
        'failure_policy': '冷启动无候选、无法到达和无效回合均保留；不自动重试或覆盖',
        'qualification_only': True,
        'scope_note': ('Scene 4 未参与 PPO 训练，但守护规则根据同场景旧种子 '
                       '6412 的失败和冒烟反例设计；这两个新种子不是独立场景盲测。'),
    }
    protocol_path = ARTIFACT / 'protocol.json'
    if protocol_path.exists():
        if json.loads(protocol_path.read_text()) != protocol:
            raise SystemExit('现有协议与代码、任务或 checkpoint 不一致')
    else:
        write_json(protocol_path, protocol)
    progress_path = ARTIFACT / 'progress.json'
    rows = (json.loads(progress_path.read_text())['runs']
            if progress_path.exists() else [])
    completed = {(row['seed'], row['method']) for row in rows}
    for seed in SEEDS:
        for method in METHODS:
            if (seed, method) in completed:
                continue
            directory = ARTIFACT / 'scene4_seed{}_{}'.format(seed, method)
            if directory.exists():
                raise SystemExit('已有未登记回合，拒绝覆盖: {}'.format(directory))
            command = [
                sys.executable,
                str(ROOT / 'scripts/run_known_goal_episode.py'),
                '--task-config', str(TASK),
                '--run-dir', str(directory),
                '--policy', ('goal_ppo_v3_guard' if method == 'v31_path_guard'
                             else 'goal_ppo_v3'),
                '--checkpoint', str(CHECKPOINT),
                '--map-fusion', 'cross',
                '--reward-travel-per-m', '0.20',
                '--seed', str(seed),
                '--gazebo-seed', str(seed),
                '--max-wall-time', '1200',
            ]
            print('开始 seed={} method={}'.format(seed, method), flush=True)
            result = subprocess.run(command, check=False)
            row = extract(directory, seed, method, result.returncode)
            row.update(audit_decisions(directory))
            audit_path = directory / 'goal_guard_audit.json'
            if audit_path.exists():
                audit = json.loads(audit_path.read_text())
                row['guard_decisions'] = audit['guard_decisions']
                row['guard_overrides'] = audit['guard_overrides']
            rows.append(row)
            write_json(progress_path, {
                'protocol': protocol['version'], 'runs': rows,
                'updated_utc': dt.datetime.now(dt.timezone.utc).isoformat(),
            })
            print('结束 seed={} method={} status={} success={}'.format(
                seed, method, row['status'], row['success']), flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
