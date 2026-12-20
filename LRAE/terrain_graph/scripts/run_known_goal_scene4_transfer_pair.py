#!/usr/bin/env python3
"""Scene 4 冻结迁移试验：固定任务与种子，失败不重试覆盖。"""

import datetime as dt
import hashlib
import json
from pathlib import Path
import subprocess
import sys


ROOT = Path(__file__).resolve().parents[1]
ARTIFACT = ROOT / 'artifacts/known_goal_scene4_transfer_20261011'
TASK = ROOT / 'config/known_goal_scene4_v1.yaml'
FROZEN = ROOT / 'artifacts/known_goal_v3_frozen_pair_20261011/frozen'
SEEDS = (6401, 6402)
METHODS = ('baseline', 'pre_update', 'post_update')
CHECKPOINTS = {
    'pre_update': FROZEN / 'v3_pre_update.pt',
    'post_update': FROZEN / 'v3_post_update.pt',
}
EXPECTED_HASHES = {
    'pre_update': '84c02847e110c78693278c1063a7bc745c98362473396adc78f025b16434cffc',
    'post_update': 'c9b65d1fe6c1f2f88c8e0734b6aae560da03b91b787f54b3c0a11abdab802975',
}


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


def extract(run_dir, seed, method, return_code):
    meta_file = run_dir / 'run_metadata.json'
    meta = json.loads(meta_file.read_text()) if meta_file.exists() else {}
    summary = meta.get('episode_summary') or {}
    monitor = meta.get('goal_monitor') or {}
    risk_file = run_dir / 'trajectory_risk_eval.json'
    risk = json.loads(risk_file.read_text()) if risk_file.exists() else {}
    start = monitor.get('first_pose_sim_time_s')
    end = monitor.get('last_pose_sim_time_s')
    return {
        'scene_id': 4, 'seed': seed, 'method': method,
        'run_dir': str(run_dir), 'return_code': return_code,
        'status': meta.get('status', 'MISSING_METADATA'),
        'formal_eligible': meta.get('formal_eligible', False),
        'success': monitor.get('status') == 'REACHED',
        'finish_reason': summary.get('finish_reason'),
        'decisions': summary.get('episode_steps'),
        'goal_error_m': monitor.get('last_goal_error_m'),
        'path_length_m': monitor.get('last_path_length_m'),
        'sim_duration_s': end - start if start is not None and end is not None else None,
        'risk_integral_m': risk.get('risk_integral_m'),
        'risk_known_m': risk.get('known_distance_m'),
        'unknown_distance_m': risk.get('unknown_distance_m'),
    }


def main():
    if not TASK.is_file():
        raise SystemExit('缺少冻结任务配置')
    for method, checkpoint in CHECKPOINTS.items():
        if not checkpoint.is_file() or sha256(checkpoint) != EXPECTED_HASHES[method]:
            raise SystemExit('checkpoint 不存在或哈希变化: {}'.format(checkpoint))
    protocol = {
        'version': 'scene4_transfer_pair_v1',
        'task': str(TASK), 'task_sha256': sha256(TASK),
        'scene_claim': 'Scene 4 未见平地拓扑；不代表不平地形泛化',
        'seeds': list(SEEDS), 'methods': list(METHODS),
        'checkpoints_sha256': EXPECTED_HASHES,
        'failure_policy': '无候选、超时、规划失败均原样记录；不自动重试或覆盖',
    }
    protocol_file = ARTIFACT / 'protocol.json'
    if protocol_file.exists():
        if json.loads(protocol_file.read_text()) != protocol:
            raise SystemExit('既有冻结协议不同，拒绝混合试验')
    else:
        write_json(protocol_file, protocol)
    progress_file = ARTIFACT / 'progress.json'
    rows = json.loads(progress_file.read_text())['runs'] if progress_file.exists() else []
    completed = {(row['seed'], row['method']) for row in rows}
    for seed in SEEDS:
        for method in METHODS:
            if (seed, method) in completed:
                continue
            run_dir = ARTIFACT / 'scene4_seed{}_{}'.format(seed, method)
            if run_dir.exists():
                raise SystemExit('存在未登记回合目录，拒绝覆盖: {}'.format(run_dir))
            command = [
                sys.executable, str(ROOT / 'scripts/run_known_goal_episode.py'),
                '--task-config', str(TASK), '--run-dir', str(run_dir),
                '--seed', str(seed), '--gazebo-seed', str(seed),
                '--max-wall-time', '1200', '--policy',
                'baseline' if method == 'baseline' else 'goal_ppo_v3',
            ]
            if method != 'baseline':
                command += ['--checkpoint', str(CHECKPOINTS[method]),
                            '--map-fusion', 'cross']
            print('开始 Scene4 seed={} method={}'.format(seed, method), flush=True)
            result = subprocess.run(command, check=False)
            rows.append(extract(run_dir, seed, method, result.returncode))
            write_json(progress_file, {
                'protocol': protocol['version'], 'runs': rows,
                'updated_utc': dt.datetime.now(dt.timezone.utc).isoformat(),
            })
            print('结束 Scene4 seed={} method={} status={} success={}'.format(
                seed, method, rows[-1]['status'], rows[-1]['success']), flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
