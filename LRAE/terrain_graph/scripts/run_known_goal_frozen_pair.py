#!/usr/bin/env python3
"""预注册的 Scene 1 三方法配对冻结评估；绝不覆盖或重跑失败回合。"""

import datetime as dt
import hashlib
import json
from pathlib import Path
import subprocess
import sys


ROOT = Path(__file__).resolve().parents[1]
ARTIFACT = ROOT / 'artifacts/known_goal_v3_frozen_pair_20261011'
TASK = ROOT / 'config/known_goal_scene1_v1.yaml'
SEEDS = (6201, 6202, 6203, 6204, 6205)
METHODS = ('baseline', 'pre_update', 'post_update')
HASHES = {
    'task': 'a23e57c250c1db763f28c97753cc29728fa5589f1311e7a1b586e3159d83afc8',
    'pre_update': '84c02847e110c78693278c1063a7bc745c98362473396adc78f025b16434cffc',
    'post_update': 'c9b65d1fe6c1f2f88c8e0734b6aae560da03b91b787f54b3c0a11abdab802975',
}


def file_hash(path):
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(block)
    return digest.hexdigest()


def save_progress(rows):
    payload = {
        'protocol': 'known_goal_v3_frozen_pair_20261011',
        'seeds': SEEDS,
        'methods': METHODS,
        'updated_utc': dt.datetime.now(dt.timezone.utc).isoformat(),
        'runs': rows,
    }
    target = ARTIFACT / 'progress.json'
    temporary = target.with_suffix('.json.tmp')
    temporary.write_text(json.dumps(payload, indent=2, ensure_ascii=False) + '\n')
    temporary.replace(target)


def main():
    frozen = {
        'pre_update': ARTIFACT / 'frozen/v3_pre_update.pt',
        'post_update': ARTIFACT / 'frozen/v3_post_update.pt',
    }
    for name, path in (('task', TASK), *frozen.items()):
        if not path.is_file() or file_hash(path) != HASHES[name]:
            raise SystemExit('冻结文件不存在或哈希不符: {}'.format(path))
    ARTIFACT.mkdir(parents=True, exist_ok=True)
    progress_path = ARTIFACT / 'progress.json'
    if progress_path.exists():
        rows = json.loads(progress_path.read_text())['runs']
    else:
        rows = []
    known = {(row['seed'], row['method']) for row in rows}
    for seed in SEEDS:
        for method in METHODS:
            if (seed, method) in known:
                continue
            run_dir = ARTIFACT / 'formal_seed{}_{}'.format(seed, method)
            if run_dir.exists():
                # 没有进度索引的既有目录也不自动覆盖或重跑。
                raise SystemExit('存在未登记的回合目录，请人工审计: {}'.format(run_dir))
            command = [
                sys.executable, str(ROOT / 'scripts/run_known_goal_episode.py'),
                '--task-config', str(TASK), '--run-dir', str(run_dir),
                '--seed', str(seed), '--gazebo-seed', str(seed),
                '--max-wall-time', '1500',
            ]
            if method == 'baseline':
                command += ['--policy', 'baseline']
            else:
                command += ['--policy', 'goal_ppo_v3', '--map-fusion', 'cross',
                            '--checkpoint', str(frozen[method])]
            print('开始 seed={} method={}'.format(seed, method), flush=True)
            result = subprocess.run(command, check=False)
            metadata_file = run_dir / 'run_metadata.json'
            metadata = json.loads(metadata_file.read_text()) if metadata_file.exists() else {}
            summary = metadata.get('episode_summary') or {}
            monitor = metadata.get('goal_monitor') or {}
            risk_file = run_dir / 'trajectory_risk_eval.json'
            risk = json.loads(risk_file.read_text()) if risk_file.exists() else {}
            rows.append({
                'seed': seed,
                'method': method,
                'run_dir': str(run_dir),
                'return_code': result.returncode,
                'status': metadata.get('status', 'MISSING_METADATA'),
                'formal_eligible': metadata.get('formal_eligible', False),
                'success': monitor.get('status') == 'REACHED',
                'finish_reason': summary.get('finish_reason'),
                'goal_error_m': monitor.get('last_goal_error_m'),
                'path_length_m': monitor.get('last_path_length_m'),
                'sim_duration_s': (
                    monitor['last_pose_sim_time_s'] - monitor['first_pose_sim_time_s']
                    if monitor.get('last_pose_sim_time_s') is not None and
                       monitor.get('first_pose_sim_time_s') is not None else None),
                'arrival_time_s': monitor.get('first_arrival_from_first_pose_s'),
                'risk_integral_m': risk.get('risk_integral_m'),
                'risk_known_m': risk.get('known_distance_m'),
                'unknown_distance_m': risk.get('unknown_distance_m'),
                'risk_stale_map_distance_m': risk.get('stale_map_distance_m'),
                'risk_frame_mismatch_distance_m': risk.get('frame_mismatch_distance_m'),
            })
            save_progress(rows)
            print('结束 seed={} method={} status={} success={}'.format(
                seed, method, rows[-1]['status'], rows[-1]['success']), flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
