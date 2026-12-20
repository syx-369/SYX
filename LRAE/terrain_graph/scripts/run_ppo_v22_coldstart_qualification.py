#!/usr/bin/env python3
"""PPO-v2.2 修复后的 Scene 1 冷启动资格测试。"""

import argparse
import csv
import datetime as dt
import hashlib
import json
from pathlib import Path
import subprocess
import time


PACKAGE = Path(__file__).resolve().parents[1]


def utc_now():
    return dt.datetime.now(dt.timezone.utc).isoformat()


def read(path):
    return json.loads(Path(path).read_text())


def write(path, value):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(path.suffix + '.tmp')
    temporary.write_text(json.dumps(
        value, ensure_ascii=False, indent=2, sort_keys=True,
        allow_nan=False) + '\n')
    temporary.replace(path)


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def run_episode(directory, checkpoint, index, seed, settle_sim):
    metadata = directory / 'run_metadata.json'
    if metadata.exists():
        status = read(metadata).get('status')
        if status == 'VALID' and (directory / 'episode_summary.json').exists():
            return
        raise RuntimeError('已有冷启动回合无效，拒绝覆盖: ' + str(directory))
    command = [
        '/usr/bin/python3', str(PACKAGE / 'scripts/run_ppo_v22_episode.py'),
        '--scene', '1', '--run-dir', str(directory),
        '--episode-index', str(index), '--seed', str(seed),
        '--checkpoint', str(checkpoint), '--deterministic',
        '--max-steps', '1', '--max-sim-time', '60',
        '--success-known-area-gain', '150',
        '--candidate-wait-timeout-sim', '5',
        '--initial-observation-settle-sim', str(settle_sim),
        '--max-wall-time', '300',
    ]
    subprocess.run(command, check=True)


def summarize(directory, index, seed):
    summary = read(directory / 'episode_summary.json')
    audit = read(directory / 'ppo_episode_audit.json')
    transitions = list(csv.DictReader(
        (directory / 'transitions.csv').open()))
    cycles = list(csv.DictReader((directory / 'goal_cycles.csv').open()))
    graph_rows = list(csv.DictReader(
        (directory / 'terrain_graph_runtime.csv').open()))
    maximum_nodes = max(
        (int(row['nodes']) for row in graph_rows), default=0)
    simulation_log = directory / 'logs' / 'simulation_console.log'
    simulation_text = (
        simulation_log.read_text(errors='replace')
        if simulation_log.exists() else '')
    spawn_warning = 'Spawn service failed' in simulation_text
    first = transitions[0] if transitions else {}
    first_cycle = cycles[0] if cycles else {}
    instant_no_path = (
        first.get('outcome') == 'FAILED' and
        first.get('outcome_reason') == 'local planner has no path' and
        float(first_cycle.get('execution_duration') or 0.0) < 5.0)
    passed = (
        int(audit['transitions']) >= 1 and
        summary['finish_reason'] != 'NO_CANDIDATE_TIMEOUT' and
        first.get('outcome') != 'FAILED' and
        float(summary['path_length_m']) > 0.1 and
        maximum_nodes >= 3 and
        not instant_no_path)
    reasons = []
    if int(audit['transitions']) < 1:
        reasons.append('NO_TRANSITION')
    if summary['finish_reason'] == 'NO_CANDIDATE_TIMEOUT':
        reasons.append('NO_CANDIDATE_TIMEOUT')
    if first.get('outcome') == 'FAILED':
        reasons.append('FIRST_TARGET_FAILED')
    if float(summary['path_length_m']) <= 0.1:
        reasons.append('NO_MEANINGFUL_MOTION')
    if maximum_nodes < 3:
        reasons.append('GRAPH_DID_NOT_EXPAND')
    if instant_no_path:
        reasons.append('INSTANT_NO_PATH_FAILURE')
    return {
        'index': index, 'seed': seed, 'passed': passed,
        'failure_reasons': reasons,
        'finish_reason': summary['finish_reason'],
        'transitions': int(audit['transitions']),
        'candidate_distribution': audit['candidate_distribution'],
        'first_outcome': first.get('outcome'),
        'first_outcome_reason': first.get('outcome_reason'),
        'first_execution_duration_s': (
            float(first_cycle['execution_duration']) if first_cycle else None),
        'path_length_m': float(summary['path_length_m']),
        'known_area_gain_m2': float(summary['known_area_gain_m2']),
        'maximum_graph_nodes': maximum_nodes,
        'spawn_warning': spawn_warning,
        'action_mask_violations': int(summary['action_mask_violations']),
        'run_dir': str(directory),
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--root', required=True)
    parser.add_argument('--checkpoint', required=True)
    parser.add_argument('--episodes', type=int, default=20)
    parser.add_argument('--base-seed', type=int, default=7001)
    parser.add_argument('--initial-settle-sim', type=float, default=2.0)
    parser.add_argument('--inter-run-settle-wall', type=float, default=5.0)
    args = parser.parse_args()
    root = Path(args.root).resolve()
    checkpoint = Path(args.checkpoint).resolve()
    root.mkdir(parents=True, exist_ok=True)
    protocol = {
        'version': 'Terrain-Graph-PPO-v2.2-coldstart-qualification-v1',
        'scene': 1, 'spawn': [-14.0, -14.0, 0.3],
        'episodes': args.episodes, 'base_seed': args.base_seed,
        'initial_observation_settle_sim_s': args.initial_settle_sim,
        'max_steps': 1, 'max_sim_time_s': 60.0,
        'checkpoint': str(checkpoint),
        'checkpoint_sha256': sha256(checkpoint),
        'pass_rule': (
            '通过率>=90%，无瞬时local planner无路径失败，'
            '运行证据完整，Action Mask违规为0'),
        'started_utc': utc_now(),
    }
    protocol_path = root / 'protocol.json'
    if protocol_path.exists():
        old = read(protocol_path)
        protocol['started_utc'] = old['started_utc']
        if old != protocol:
            raise RuntimeError('已有冷启动协议不一致，拒绝混写')
    write(protocol_path, protocol)
    rows = []
    for index in range(1, args.episodes + 1):
        seed = args.base_seed + index - 1
        directory = root / 'episodes' / 'cold{:02d}'.format(index)
        run_episode(
            directory, checkpoint, index, seed,
            args.initial_settle_sim)
        row = summarize(directory, index, seed)
        rows = [old for old in rows if old['index'] != index] + [row]
        rows.sort(key=lambda item: item['index'])
        write(root / 'episodes.json', rows)
        write(root / 'progress.json', {
            'status': 'RUNNING', 'completed': len(rows),
            'target': args.episodes,
            'passed': sum(item['passed'] for item in rows),
            'instant_no_path_failures': sum(
                'INSTANT_NO_PATH_FAILURE' in item['failure_reasons']
                for item in rows),
            'spawn_warnings': sum(item['spawn_warning'] for item in rows),
            'action_mask_violations': sum(
                item['action_mask_violations'] for item in rows),
            'latest': row, 'updated_utc': utc_now(),
        })
        print('COLDSTART {:02d}/{} pass={} outcome={} nodes={} path={:.3f}'.format(
            index, args.episodes, row['passed'], row['first_outcome'],
            row['maximum_graph_nodes'], row['path_length_m']), flush=True)
        if index < args.episodes and args.inter_run_settle_wall > 0:
            time.sleep(args.inter_run_settle_wall)
    pass_count = sum(item['passed'] for item in rows)
    instant = sum(
        'INSTANT_NO_PATH_FAILURE' in item['failure_reasons'] for item in rows)
    spawn_warnings = sum(item['spawn_warning'] for item in rows)
    masks = sum(item['action_mask_violations'] for item in rows)
    passed = (
        pass_count / args.episodes >= 0.9 and
        instant == 0 and masks == 0)
    result = {
        'status': 'COMPLETED', 'passed': passed,
        'completed_utc': utc_now(), 'episodes': args.episodes,
        'pass_count': pass_count,
        'pass_rate': pass_count / args.episodes,
        'instant_no_path_failures': instant,
        'spawn_warnings': spawn_warnings,
        'action_mask_violations': masks,
        'rows': rows,
    }
    write(root / 'summary.json', result)
    write(root / 'progress.json', {
        key: value for key, value in result.items() if key != 'rows'})
    print(json.dumps({key: value for key, value in result.items()
                      if key != 'rows'}, ensure_ascii=False), flush=True)
    return 0 if passed else 2


if __name__ == '__main__':
    raise SystemExit(main())
