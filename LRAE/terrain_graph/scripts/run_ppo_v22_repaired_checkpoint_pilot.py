#!/usr/bin/env python3
"""修复协议下两个 PPO-v2.2 checkpoint 的冻结配对诊断。"""
import argparse
import csv
import datetime as dt
import hashlib
import json
from pathlib import Path
import shutil
import statistics
import subprocess

from run_ppo_v2_matched_evaluation import predecision_startup_failure

PACKAGE = Path(__file__).resolve().parents[1]
RUNS = ((5777, 'update_003'), (5777, 'update_006'),
        (5778, 'update_006'), (5778, 'update_003'))


def now():
    return dt.datetime.now(dt.timezone.utc).isoformat()


def read(path):
    return json.loads(Path(path).read_text())


def write(path, value):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temp = path.with_suffix(path.suffix + '.tmp')
    temp.write_text(json.dumps(value, ensure_ascii=False, indent=2,
                               sort_keys=True, allow_nan=False) + '\n')
    temp.replace(path)


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def row_for(directory, seed, label):
    summary = read(directory / 'episode_summary.json')
    audit = read(directory / 'ppo_episode_audit.json')
    with (directory / 'transitions.csv').open() as stream:
        transitions = list(csv.DictReader(stream))
    distance = summary['path_length_m']
    return dict(seed=seed, checkpoint=label, run_dir=str(directory),
                finish_reason=summary['finish_reason'],
                transitions=audit['transitions'],
                decision_transitions=audit['decision_transition_count'],
                reward=summary['episode_reward'],
                area_m2=summary['known_area_gain_m2'],
                path_m=distance,
                area_per_path=summary['known_area_gain_m2'] / max(distance, 1e-9),
                risk_per_path=summary['terrain_cost_risk_m'] / max(distance, 1e-9),
                failures=summary['failure_count'],
                mask_violations=summary['action_mask_violations'],
                reached=sum(x['outcome'] == 'REACHED' for x in transitions),
                success_is_known_area_proxy=summary.get('success_is_known_area_proxy'))


def episode(root, seed, label, checkpoint):
    base = root / 'episodes' / 'seed{}_{}'.format(seed, label)
    for attempt in range(3):
        directory = (base if attempt == 0 else base.with_name(
            base.name + '_retry{}'.format(attempt)))
        meta = directory / 'run_metadata.json'
        if meta.exists():
            status = read(meta).get('status')
            if status == 'INVALID':
                continue
            if status != 'VALID':
                raise RuntimeError('回合状态未决: ' + str(directory))
        elif directory.exists():
            raise RuntimeError('未登记目录不可覆盖: ' + str(directory))
        else:
            command = ['/usr/bin/python3',
                       str(PACKAGE / 'scripts/run_ppo_v22_episode.py'),
                       '--scene', '1', '--run-dir', str(directory),
                       '--seed', str(seed), '--episode-index', str(seed - 5776),
                       '--checkpoint', str(checkpoint), '--deterministic',
                       '--closed-launch', 'ppo_closed_loop_v22_long_horizon.launch',
                       '--max-steps', '100', '--max-sim-time', '850',
                       '--max-wall-time', '1500',
                       '--initial-observation-settle-sim', '2.0',
                       '--candidate-wait-timeout-sim', '20.0']
            code = subprocess.run(command, check=False).returncode
            if code != 0:
                if meta.exists() and read(meta).get('status') == 'INVALID':
                    continue
                raise RuntimeError('回合失败且状态未决: ' + str(directory))
        if not all((directory / name).exists() for name in (
                'episode_summary.json', 'ppo_episode_audit.json',
                'rollout.jsonl', 'transitions.csv')):
            raise RuntimeError('回合证据不完整: ' + str(directory))
        if predecision_startup_failure(directory):
            continue
        metadata = read(meta)
        if metadata['training'] or not metadata['deterministic']:
            raise RuntimeError('回合不是冻结确定性评估: ' + str(directory))
        return row_for(directory, seed, label)
    raise RuntimeError('启动重试耗尽: {} {}'.format(seed, label))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--root', required=True)
    parser.add_argument('--checkpoint-dir', required=True)
    args = parser.parse_args()
    root = Path(args.root).resolve()
    source = Path(args.checkpoint_dir).resolve()
    frozen = root / 'frozen_checkpoints'
    frozen.mkdir(parents=True, exist_ok=True)
    hashes = {}
    for label in ('update_003', 'update_006'):
        original = source / (label + '.pt')
        target = frozen / (label + '.pt')
        if not original.exists():
            raise RuntimeError('缺少checkpoint: ' + str(original))
        if target.exists() and sha(target) != sha(original):
            raise RuntimeError('冻结checkpoint与源文件不一致: ' + str(target))
        if not target.exists():
            shutil.copy2(original, target)
        hashes[label] = sha(target)
    protocol = dict(version='PPO-v2.2-repaired-checkpoint-pilot-v1',
                    scene=1, spawn=[-14.0, -14.0, 0.3],
                    seeds=[5777, 5778], run_order=RUNS,
                    checkpoint_sha256=hashes,
                    max_steps=100, max_sim_time_s=850.0,
                    closed_launch='ppo_closed_loop_v22_long_horizon.launch',
                    training=False, deterministic=True,
                    scope='checkpoint诊断，不是论文正式结果')
    path = root / 'protocol.json'
    if path.exists() and read(path) != json.loads(json.dumps(protocol)):
        raise RuntimeError('已有协议不一致')
    if not path.exists():
        write(path, protocol)
    rows = []
    try:
        for seed, label in RUNS:
            result = episode(root, seed, label, frozen / (label + '.pt'))
            rows.append(result)
            if any(sha(frozen / (name + '.pt')) != digest
                   for name, digest in hashes.items()):
                raise RuntimeError('冻结checkpoint被修改')
            write(root / 'progress.json', dict(
                status='RUNNING', completed_runs=len(rows),
                target_runs=len(RUNS), rows=rows,
                checkpoint_frozen=True, updated_utc=now()))
            print('PILOT {} {} area/path={:.4f} risk/path={:.4f}'.format(
                seed, label, result['area_per_path'],
                result['risk_per_path']), flush=True)
        fields = ('area_m2', 'path_m', 'area_per_path',
                  'risk_per_path', 'failures', 'reward')
        means = {label: {field: statistics.mean(
            row[field] for row in rows if row['checkpoint'] == label)
            for field in fields} for label in hashes}
        write(root / 'summary.json', dict(status='COMPLETED',
            completed_utc=now(), rows=rows, means=means,
            protocol=protocol, checkpoint_frozen=True,
            interpretation='仅两个seed的冻结诊断，不能作为正式论文结论'))
        write(root / 'progress.json', dict(status='COMPLETED',
            completed_runs=len(rows), target_runs=len(RUNS),
            checkpoint_frozen=True, completed_utc=now()))
        return 0
    except Exception as error:
        write(root / 'failure.json', dict(error=repr(error),
            failed_utc=now(), rows=rows))
        raise


if __name__ == '__main__':
    raise SystemExit(main())
