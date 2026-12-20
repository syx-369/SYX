#!/usr/bin/env python3
"""训练前/后冻结权重在 Scene 2/4 的串行资格验证；失败原样保留。"""

import argparse
import datetime as dt
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / 'artifacts/known_goal_v31_stage1_validation_20261013'
TRAIN_ROOT = ROOT / 'artifacts/ppo_v31/formal_scene1_scene4_seed7200_stage1_20261012'
CHECKPOINTS = {
    'before': ROOT / 'artifacts/ppo_v31/travel020_multigoal_seed7000_20261011/checkpoints/latest.pt',
    'after': TRAIN_ROOT / 'checkpoints/latest.pt',
}
TASKS = (
    ('scene2', ROOT / 'config/known_goal_scene2_visual.yaml', (7311, 7312)),
    ('scene4', ROOT / 'config/known_goal_scene4_v1.yaml', (7301, 7302)),
)
METHODS = ('baseline', 'before', 'after')


def sha256(path):
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(block)
    return digest.hexdigest()


def read_json(path):
    return json.loads(path.read_text(encoding='utf-8')) if path.exists() else {}


def write_json(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(path.suffix + '.tmp')
    temporary.write_text(json.dumps(value, ensure_ascii=False, indent=2,
                                    sort_keys=True, allow_nan=False) + '\n',
                         encoding='utf-8')
    temporary.replace(path)


def freeze_checkpoints():
    hashes = {}
    frozen = {}
    for name, source in CHECKPOINTS.items():
        if not source.is_file():
            raise RuntimeError('缺少 checkpoint: {}'.format(source))
        original_hash = sha256(source)
        destination = OUTPUT / 'frozen' / (name + '.pt')
        destination.parent.mkdir(parents=True, exist_ok=True)
        if not destination.exists():
            shutil.copy2(source, destination)
        if sha256(destination) != original_hash:
            raise RuntimeError('冻结权重与源权重哈希不一致: {}'.format(name))
        hashes[name] = original_hash
        frozen[name] = destination
    return hashes, frozen


def first_observation(run_dir):
    path = run_dir / 'rollout.jsonl'
    if not path.exists():
        return None, []
    with path.open(encoding='utf-8') as stream:
        line = stream.readline()
    if not line.strip():
        return None, []
    observation = json.loads(line)['observation']
    encoded = json.dumps(observation, sort_keys=True, separators=(',', ':'),
                         ensure_ascii=False, allow_nan=False).encode('utf-8')
    return hashlib.sha256(encoded).hexdigest(), [
        item['node_id'] for item in observation['candidates']]


def line_count(path):
    if not path.exists():
        return 0
    with path.open(encoding='utf-8') as stream:
        return sum(bool(line.strip()) for line in stream)


def extract(run_dir, scene_id, seed, method, return_code):
    meta = read_json(run_dir / 'run_metadata.json')
    summary = meta.get('episode_summary') or {}
    monitor = meta.get('goal_monitor') or {}
    risk = read_json(run_dir / 'trajectory_risk_eval.json')
    first_hash, candidate_ids = first_observation(run_dir)
    start = monitor.get('first_pose_sim_time_s')
    end = monitor.get('last_pose_sim_time_s')
    return {
        'scene_id': scene_id, 'seed': seed, 'method': method,
        'run_dir': str(run_dir), 'return_code': return_code,
        'status': meta.get('status', 'MISSING_METADATA'),
        'formal_eligible_by_runner': meta.get('formal_eligible', False),
        'success': monitor.get('status') == 'REACHED',
        'finish_reason': summary.get('finish_reason'),
        'decisions': summary.get('episode_steps'),
        'goal_error_m': monitor.get('last_goal_error_m'),
        'path_length_m': monitor.get('last_path_length_m'),
        'sim_duration_s': end - start if start is not None and end is not None else None,
        'risk_integral_m': risk.get('risk_integral_m'),
        'risk_known_m': risk.get('known_distance_m'),
        'unknown_distance_m': risk.get('unknown_distance_m'),
        'logged_decisions': line_count(run_dir / 'goal_decisions.jsonl'),
        'rollout_transitions': line_count(run_dir / 'rollout.jsonl'),
        'first_observation_sha256': first_hash,
        'first_candidate_ids': candidate_ids,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--initialize-only', action='store_true')
    args = parser.parse_args()
    train_progress = read_json(TRAIN_ROOT / 'progress.json')
    if (train_progress.get('status') != 'TARGET_REACHED' or
            train_progress.get('trained_transitions', 0) < 256):
        raise SystemExit('首阶段训练尚未通过完成门禁')
    hashes, frozen = freeze_checkpoints()
    protocol = {
        'version': 'known_goal_v31_stage1_validation_v1',
        'qualification_only': True,
        'methods': list(METHODS),
        'tasks': [{'name': name, 'path': str(path), 'sha256': sha256(path),
                   'seeds': list(seeds)} for name, path, seeds in TASKS],
        'checkpoint_sha256': hashes,
        'reward_travel_per_m': 0.20,
        'initial_settle_sim_s': None,
        'failure_policy': '无候选、超时、规划失败照实记录，不自动重试或覆盖',
        'scope_note': ('Scene 2 使用专用 1.5 m 图且目标仍是既有可视化资格任务；'
                       'Scene 4 已参加 PPO 训练。两者均不称严格未见场景盲测。'),
    }
    protocol_path = OUTPUT / 'protocol.json'
    if protocol_path.exists() and read_json(protocol_path) != protocol:
        raise RuntimeError('既有验证协议不一致，拒绝混合结果')
    if not protocol_path.exists():
        write_json(protocol_path, protocol)
    if args.initialize_only:
        print('已冻结验证协议与 checkpoint:', OUTPUT, flush=True)
        return 0
    progress_path = OUTPUT / 'progress.json'
    progress = read_json(progress_path) or {'protocol': protocol['version'],
                                            'runs': []}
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
                for checkpoint_name, checkpoint in frozen.items():
                    if sha256(checkpoint) != hashes[checkpoint_name]:
                        raise RuntimeError('评估中 checkpoint 发生变化')
                command = [
                    '/usr/bin/python3', str(ROOT / 'scripts/run_known_goal_episode.py'),
                    '--task-config', str(task), '--run-dir', str(run_dir),
                    '--seed', str(seed), '--gazebo-seed', str(seed),
                    '--max-wall-time', '1200', '--reward-travel-per-m', '0.20',
                    '--policy', 'baseline' if method == 'baseline' else 'goal_ppo_v3',
                ]
                if method != 'baseline':
                    command.extend(('--checkpoint', str(frozen[method]),
                                    '--map-fusion', 'cross'))
                print('开始 {} seed={} method={}'.format(name, seed, method),
                      flush=True)
                result = subprocess.run(command, check=False)
                row = extract(run_dir, scene_id, seed, method, result.returncode)
                rows.append(row)
                completed.add(key)
                progress['updated_utc'] = dt.datetime.now(dt.timezone.utc).isoformat()
                write_json(progress_path, progress)
                print('结束 {} seed={} method={} status={} success={}'.format(
                    name, seed, method, row['status'], row['success']), flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
