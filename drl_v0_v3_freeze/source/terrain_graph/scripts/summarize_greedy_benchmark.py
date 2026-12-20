#!/usr/bin/env python3
"""把单次 benchmark 原始日志转换为统一 CSV、离线反事实和 summary.json。"""

import argparse
import collections
import csv
import json
import math
import pathlib
import statistics
import subprocess
import sys

import yaml


RATE_FIELDS = (
    'velodyne_hz_sim', 'registered_hz_sim', 'plane_hz_sim',
    'informative_graph_hz_sim', 'greedy_hz_sim', 'local_planner_hz_sim',
    'gazebo_rtf', 'sensor_conversion_cpu', 'fitplane_cpu',
)
PROGRESS_FIELDS = (
    'known_cells', 'known_area_m2', 'frontier_cells', 'frontier_clusters',
    'visited_nodes', 'travelled_distance_m',
)
# 长时退化观察字段：前半窗 vs 后半窗，用于回答 sensor_conversion 是否随时间恶化。
DEGRADATION_FIELDS = (
    'registered_hz_sim', 'plane_hz_sim', 'velodyne_hz_sim',
    'local_planner_hz_sim', 'gazebo_rtf', 'sensor_conversion_cpu',
)
RESOURCE_FIELDS = (
    'gzserver_cpu_percent', 'gzserver_rss_bytes',
    'sensor_conversion_cpu_percent', 'sensor_conversion_rss_bytes',
    'fitplane_cpu_percent', 'fitplane_rss_bytes',
    'informative_graph_cpu_percent', 'greedy_selector_cpu_percent',
    'local_planner_cpu_percent', 'system_cpu_percent',
    'system_available_bytes',
)
# 失败按协议要求的固定分类输出，避免不同 run 使用不同标签。
FAILURE_CLASSES = {
    'CANCELLED': 'TARGET_DISAPPEARED',
    'FAILED': 'PLANNER_FAILURE',
    'TIMEOUT': 'TIMEOUT',
    'SAFE_STOP': 'WATCHDOG',
    'TIME_LIMIT_ACTIVE_TARGET': 'TIME_LIMIT',
}


def number(value, default=0.0):
    try:
        return float(value)
    except (TypeError, ValueError):
        return default


def integer(value, default=0):
    try:
        return int(float(value))
    except (TypeError, ValueError):
        return default


def divide(numerator, denominator):
    return numerator / denominator if denominator > 1e-12 else None


def read_csv(path):
    if not path.exists() or path.stat().st_size == 0:
        return []
    with open(path, newline='') as stream:
        return list(csv.DictReader(stream))


def write_csv(path, rows, fieldnames=None):
    if fieldnames is None:
        fieldnames = list(rows[0]) if rows else []
    with open(path, 'w', newline='') as stream:
        if not fieldnames:
            return
        writer = csv.DictWriter(stream, fieldnames=fieldnames,
                                extrasaction='ignore')
        writer.writeheader()
        writer.writerows(rows)


def stats(values):
    values = [float(value) for value in values if math.isfinite(float(value))]
    if not values:
        return {'count': 0, 'mean': None, 'std': None,
                'minimum': None, 'maximum': None}
    return {
        'count': len(values), 'mean': statistics.mean(values),
        'std': statistics.pstdev(values), 'minimum': min(values),
        'maximum': max(values),
    }


def load_rankings(path, start, end):
    records = []
    if not path.exists():
        return records
    with open(path) as stream:
        for line in stream:
            try:
                record = json.loads(line)
            except (ValueError, TypeError):
                continue
            timestamp = number(record.get('ros_timestamp'), -1.0)
            if start <= timestamp <= end:
                records.append(record)
    return records


def candidate_by_id(record, node_id):
    for candidate in record.get('candidates', []):
        if integer(candidate.get('node_id'), -2) == integer(node_id, -1):
            return candidate
    return None


def policy_candidate(record, key):
    node_id = record.get(key)
    return candidate_by_id(record, node_id) if node_id is not None else None


def decision_rows(rankings):
    rows = []
    for record in rankings:
        selected = policy_candidate(record, 'selected_target_id')
        frontier = policy_candidate(record, 'frontier_only_target_id')
        distance = policy_candidate(record, 'distance_aware_target_id')
        terrain = policy_candidate(record, 'terrain_aware_best_id')
        row = {
            'wall_timestamp': record.get('wall_timestamp'),
            'ros_timestamp': record.get('ros_timestamp'),
            'map_sequence': record.get('map_sequence'),
            'valid': record.get('valid'), 'reason': record.get('reason'),
            'current_node_id': record.get('current_node_id'),
            'actual_selected_id': record.get('selected_target_id'),
            'frontier_only_id': record.get('frontier_only_target_id'),
            'distance_aware_id': record.get('distance_aware_target_id'),
            'terrain_aware_instantaneous_id': record.get('terrain_aware_best_id'),
            'kept_by_hysteresis': record.get('kept_by_hysteresis'),
            'target_switched': record.get('target_switched'),
        }
        for prefix, candidate in (
                ('actual', selected), ('frontier', frontier),
                ('distance', distance), ('terrain_instant', terrain)):
            for key in ('frontier_utility', 'terrain_risk', 'path_distance',
                        'path_mean_risk', 'path_max_risk', 'score'):
                row['{}_{}'.format(prefix, key)] = (
                    candidate.get(key) if candidate else None)
        actual = record.get('selected_target_id')
        row['actual_differs_frontier_only'] = (
            bool(record.get('valid')) and actual != record.get('frontier_only_target_id'))
        row['actual_differs_distance_aware'] = (
            bool(record.get('valid')) and actual != record.get('distance_aware_target_id'))
        rows.append(row)
    return rows


def nearest_ranking(rankings, target_id, timestamp):
    choices = []
    for record in rankings:
        candidate = candidate_by_id(record, target_id)
        if candidate is not None:
            choices.append((abs(number(record.get('ros_timestamp')) - timestamp),
                            record, candidate))
    if not choices:
        return None, None
    _, record, candidate = min(choices, key=lambda item: item[0])
    return record, candidate


def window_rows(rows, start, end):
    return [row for row in rows
            if start <= number(row.get('ros_timestamp'), -1.0) <= end]


def resource_health(run_dir, wall_start, wall_end):
    """汇总 sidecar 采样的 gzserver/节点资源；缺文件时返回明确空结果。

    sidecar 不订阅 /clock（避免无 master 时阻塞），因此按 wall_timestamp 与
    冻结 execution manager 写出的 runtime 窗口对齐。
    """
    path = run_dir / 'resources.csv'
    rows = read_csv(path)
    if not rows:
        return {'available': False, 'sample_count': 0,
                'note': 'resources.csv 缺失或为空'}
    scoped = [row for row in rows
              if wall_start <= number(row.get('wall_timestamp'), -1.0) <= wall_end]
    used = scoped if len(scoped) >= 2 else rows
    result = {'available': True, 'sample_count': len(used),
              'window_filtered': len(scoped) >= 2}
    for field in RESOURCE_FIELDS:
        result[field] = stats([number(row.get(field)) for row in used])
    rss = [number(row.get('gzserver_rss_bytes')) for row in used]
    if len(rss) >= 4:
        half = len(rss) // 2
        first = statistics.mean(rss[:half])
        second = statistics.mean(rss[half:])
        result['gzserver_rss_first_half_bytes'] = first
        result['gzserver_rss_second_half_bytes'] = second
        result['gzserver_rss_growth_bytes'] = second - first
        result['gzserver_rss_growth_ratio'] = divide(second - first, first)
    return result


def degradation_analysis(runtime):
    """前半窗 vs 后半窗对比；只记录事实，不在本轮做优化。"""
    if len(runtime) < 6:
        return {'available': False, 'note': 'runtime 行不足，无法做半窗对比'}
    half = len(runtime) // 2
    result = {'available': True, 'first_half_rows': half,
              'second_half_rows': len(runtime) - half}
    for field in DEGRADATION_FIELDS:
        first = [number(row.get(field)) for row in runtime[:half]]
        second = [number(row.get(field)) for row in runtime[half:]]
        first_mean = statistics.mean(first) if first else None
        second_mean = statistics.mean(second) if second else None
        result[field] = {
            'first_half_mean': first_mean,
            'second_half_mean': second_mean,
            'delta': (second_mean - first_mean
                      if first_mean is not None and second_mean is not None
                      else None),
            'relative_change': divide(
                (second_mean - first_mean)
                if first_mean is not None and second_mean is not None else 0.0,
                first_mean if first_mean else 0.0),
        }
    return result


def map_resolution(runtime):
    """从 known_cells 与 known_area 反推地图分辨率，不硬编码 0.3 m。"""
    for row in runtime:
        cells = number(row.get('known_cells'))
        area = number(row.get('known_area_m2'))
        if cells > 0 and area > 0:
            return math.sqrt(area / cells)
    return None


def write_version_evidence(run_dir, metadata):
    """记录 Git commit、manifest 哈希与 scene repair commit，供复现核对。"""
    package_root = pathlib.Path(__file__).resolve().parents[1]
    repo_root = package_root.parent
    manifest_path = package_root / 'config' / 'greedy_terrain_v1_manifest.json'
    with open(manifest_path) as stream:
        manifest = json.load(stream)
    version = {
        'baseline_name': manifest.get('baseline_name'),
        'manifest_version': manifest.get('version'),
        'manifest_sha256': metadata.get('manifest_sha256'),
        'manifest_declared_git_commit': manifest.get('git_commit'),
        'benchmark_git_commit': metadata.get('git_commit'),
        'scene_repair_commit': 'e233be5',
        'frozen_file_count': len(manifest.get('baseline_files_sha256', {})),
        'frozen_parameters': manifest.get('frozen_parameters'),
        'git_worktree_status_at_start': metadata.get(
            'git_worktree_status_at_start'),
        'random_seed_supported': metadata.get('random_seed_supported', False),
    }
    try:
        head = subprocess.run(
            ['git', '-C', str(repo_root), 'rev-parse', 'HEAD'],
            capture_output=True, text=True, timeout=10)
        version['git_commit_at_summarize'] = head.stdout.strip() or None
        branch = subprocess.run(
            ['git', '-C', str(repo_root), 'rev-parse', '--abbrev-ref', 'HEAD'],
            capture_output=True, text=True, timeout=10)
        version['git_branch'] = branch.stdout.strip() or None
    except (OSError, subprocess.SubprocessError):
        version['git_commit_at_summarize'] = None
    with open(run_dir / 'version.json', 'w') as stream:
        json.dump(version, stream, indent=2, sort_keys=True, ensure_ascii=False)
        stream.write('\n')
    return version


def write_launch_args(run_dir, metadata):
    """记录 launch 参数；不写完整环境变量，避免保存凭据。"""
    payload = {
        'launch_commands': metadata.get('launch_commands'),
        'scene_id': metadata.get('scene_id'),
        'world_name': metadata.get('world_name'),
        'declared_start_pose_xyz': metadata.get('declared_start_pose_xyz'),
        'fixed_duration_requested_sim_s': metadata.get(
            'fixed_duration_requested_sim_s'),
        'mode': metadata.get('mode'),
        'enable_execution': True,
        'environment_dump_included': False,
        'environment_note': (
            '按安全要求不保存完整 env；凭据类变量在启动前已从子进程环境移除'),
    }
    with open(run_dir / 'launch_args.json', 'w') as stream:
        json.dump(payload, stream, indent=2, sort_keys=True, ensure_ascii=False)
        stream.write('\n')
    return payload


def validate_frozen_parameters(run_dir):
    package_root = pathlib.Path(__file__).resolve().parents[1]
    with open(package_root / 'config' / 'greedy_terrain_v1_manifest.json') as stream:
        manifest = json.load(stream)
    with open(run_dir / 'rosparams.yaml') as stream:
        snapshot = yaml.safe_load(stream) or {}
    namespaces = {
        'terrain_graph': '/terrain_graph',
        'informative_graph': '/informative_graph',
        'greedy_selector': '/greedy_selector',
        'execution_manager': '/greedy_execution_manager',
    }
    mismatches = []
    checked = []
    for group, namespace in namespaces.items():
        actual_group = snapshot.get(namespace, {}) or {}
        for key, expected in manifest['frozen_parameters'][group].items():
            # tie_epsilon 由已冻结源码默认值提供，未写入 ROS parameter server。
            if key not in actual_group:
                if group == 'greedy_selector' and key == 'tie_epsilon':
                    continue
                mismatches.append({
                    'namespace': namespace, 'key': key,
                    'expected': expected, 'actual': '<missing>'})
                continue
            actual = actual_group[key]
            checked.append('{}/{}'.format(namespace, key))
            if actual != expected:
                mismatches.append({
                    'namespace': namespace, 'key': key,
                    'expected': expected, 'actual': actual})
    for namespace in ('/localPlanner', '/pathFollower'):
        actual_group = snapshot.get(namespace, {}) or {}
        for key, expected in manifest['frozen_parameters']['local_planner'].items():
            actual = actual_group.get(key, '<missing>')
            checked.append('{}/{}'.format(namespace, key))
            if actual != expected:
                mismatches.append({
                    'namespace': namespace, 'key': key,
                    'expected': expected, 'actual': actual})
    execution_enabled = (snapshot.get('/greedy_execution_manager', {}) or {}).get(
        'enable_execution')
    checked.append('/greedy_execution_manager/enable_execution')
    if execution_enabled is not True:
        mismatches.append({
            'namespace': '/greedy_execution_manager', 'key': 'enable_execution',
            'expected': True, 'actual': execution_enabled})
    return {'passed': not mismatches, 'checked_parameter_count': len(checked),
            'mismatches': mismatches,
            'code_default_verified_by_manifest': ['greedy_selector/tie_epsilon']}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--run-dir', required=True)
    args = parser.parse_args()
    run_dir = pathlib.Path(args.run_dir).resolve()
    with open(run_dir / 'run_metadata.json') as stream:
        metadata = json.load(stream)
    start = number(metadata.get('benchmark_start_ros_s'), float('inf'))
    end = number(metadata.get('benchmark_end_ros_s'), -float('inf'))
    raw_runtime = read_csv(run_dir / 'runtime_raw.csv')
    runtime = [row for row in raw_runtime
               if start <= number(row.get('ros_timestamp'), -1.0) <= end]
    raw_cycles = read_csv(run_dir / 'goal_cycles_raw.csv')
    rankings = load_rankings(run_dir / 'candidate_rankings.jsonl', start, end)
    decisions = decision_rows(rankings)
    write_csv(run_dir / 'runtime.csv', runtime,
              list(raw_runtime[0]) if raw_runtime else [])
    write_csv(run_dir / 'target_decisions.csv', decisions)

    summary = {
        'baseline_name': metadata.get('baseline_name'),
        'manifest_sha256': metadata.get('manifest_sha256'),
        'git_commit': metadata.get('git_commit'),
        'scene_id': metadata.get('scene_id'), 'run_id': metadata.get('run_id'),
        'mode': metadata.get('mode'),
        'declared_start_pose_xyz': metadata.get('declared_start_pose_xyz'),
        'random_seed_supported': metadata.get('random_seed_supported', False),
        'random_seed': metadata.get('random_seed'),
        'termination_reason': metadata.get('termination_reason'),
        'run_status': 'INVALID', 'smoke_pass': False,
        'simulation_duration_s': None, 'wall_duration_s': None,
        'progress': {}, 'exploration_efficiency': {},
        'targets': {}, 'terrain_decisions': {}, 'runtime_health': {},
        'failure_reasons': {}, 'validation': {},
    }
    if len(runtime) < 2 or not math.isfinite(start) or not math.isfinite(end):
        # 失败 run 必须保留：仍然写出分类后的失败证据与版本信息，
        # 不删除、不重跑覆盖。
        summary['validation']['error'] = '没有完整 benchmark 时间窗或 runtime 行不足'
        summary['failure_classes'] = {
            'INFRASTRUCTURE_ERROR': 1
            if metadata.get('termination_reason') == 'INFRASTRUCTURE_ERROR'
            else 0}
        write_csv(run_dir / 'failure_events.csv', [{
            'ros_timestamp': None, 'source': 'runner',
            'event_type': metadata.get('termination_reason')
            or 'INFRASTRUCTURE_ERROR',
            'failure_class': 'INFRASTRUCTURE_ERROR',
            'counts_as_failure': True, 'target_id': None,
            'reason': metadata.get('error') or summary['validation']['error'],
        }], ['ros_timestamp', 'source', 'event_type', 'failure_class',
             'counts_as_failure', 'target_id', 'reason'])
        write_version_evidence(run_dir, metadata)
        write_launch_args(run_dir, metadata)
        with open(run_dir / 'summary.json', 'w') as stream:
            json.dump(summary, stream, indent=2, sort_keys=True, ensure_ascii=False)
            stream.write('\n')
        print(json.dumps(summary, indent=2, ensure_ascii=False))
        return 2

    sim_duration = number(runtime[-1]['ros_timestamp']) - number(
        runtime[0]['ros_timestamp'])
    wall_duration = number(runtime[-1]['wall_timestamp']) - number(
        runtime[0]['wall_timestamp'])
    summary['simulation_duration_s'] = sim_duration
    summary['wall_duration_s'] = wall_duration
    for field in PROGRESS_FIELDS:
        values = [number(row.get(field)) for row in runtime]
        summary['progress'][field] = {
            'start': values[0], 'end': values[-1],
            'delta': values[-1] - values[0],
            'minimum': min(values), 'maximum': max(values),
        }
    known_gain = summary['progress']['known_area_m2']['delta']
    distance = summary['progress']['travelled_distance_m']['delta']
    summary['exploration_efficiency'] = {
        'known_area_gain_m2': known_gain,
        'travelled_distance_m': distance,
        'known_area_gain_per_meter_m2_per_m': divide(known_gain, distance),
        'known_area_gain_per_sim_second_m2_per_s': divide(
            known_gain, sim_duration),
    }
    for field in RATE_FIELDS:
        summary['runtime_health'][field] = stats(
            [number(row.get(field)) for row in runtime])
    summary['runtime_health']['resources'] = resource_health(
        run_dir, number(runtime[0].get('wall_timestamp'), 0.0),
        number(runtime[-1].get('wall_timestamp'), float('inf')))
    summary['runtime_health']['degradation'] = degradation_analysis(runtime)
    resolution = map_resolution(runtime)
    summary['map_resolution_m'] = resolution
    summary['known_area_definition'] = (
        'known_cells * grid.info.resolution^2；分辨率由地图消息决定，'
        '不在分析代码中硬编码')
    # 动态地图末值可能小于峰值，因此 end 与 peak 同时保留，不用 peak 代替 end。
    known = summary['progress']['known_area_m2']
    summary['known_area'] = {
        'start_m2': known['start'], 'end_m2': known['end'],
        'peak_m2': known['maximum'], 'gain_m2': known['delta'],
        'end_below_peak': known['end'] < known['maximum'] - 1e-9,
        'peak_minus_end_m2': known['maximum'] - known['end'],
    }

    # 周期只要与正式时间窗相交就保留；结束时仍执行的目标不会伪造为失败。
    cycles = []
    accepted_risks = []
    for source in raw_cycles:
        accepted = number(source.get('accepted_time'), -float('inf'))
        finished = number(source.get('finished_time'), float('inf'))
        if finished < start or accepted > end:
            continue
        row = dict(source)
        record, candidate = nearest_ranking(
            rankings, source.get('target_id'), accepted)
        row['initial_target_terrain_risk'] = (
            candidate.get('terrain_risk') if candidate else None)
        row['initial_path_max_risk'] = (
            candidate.get('path_max_risk') if candidate else None)
        row['frontier_only_id_at_accept'] = (
            record.get('frontier_only_target_id') if record else None)
        row['distance_aware_id_at_accept'] = (
            record.get('distance_aware_target_id') if record else None)
        row['terrain_aware_instantaneous_id_at_accept'] = (
            record.get('terrain_aware_best_id') if record else None)
        cycles.append(row)
        if candidate:
            accepted_risks.append(candidate)
    end_sequence = integer(runtime[-1].get('target_sequence'))
    active_at_end = integer(runtime[-1].get('active_target_id'), -1)
    recorded_sequences = {
        integer(row.get('target_sequence'), -1) for row in cycles}
    active_unfinished = (
        active_at_end >= 0 and end_sequence not in recorded_sequences)
    # 只统计与正式时间窗相交的完成周期及时间窗结束时仍在执行的周期。
    # 不能用 sequence 差值，因为 warm-up 中已结束的周期会抬高起始 sequence。
    selected_count = len(cycles) + int(active_unfinished)
    # 每个 accepted target 都要落一行；固定时长结束时仍在执行的目标显式记为
    # ACTIVE_AT_END，按协议不计入 FAILED。
    if active_unfinished:
        _, candidate = nearest_ranking(rankings, active_at_end, end)
        if candidate:
            accepted_risks.append(candidate)
        cycles.append({
            'target_sequence': end_sequence, 'target_id': active_at_end,
            'selected_time': None, 'accepted_time': None,
            'finished_time': None,
            'initial_score': candidate.get('score') if candidate else None,
            'initial_frontier_utility': (
                candidate.get('frontier_utility') if candidate else None),
            'initial_path_distance': (
                candidate.get('path_distance') if candidate else None),
            'initial_path_risk': (
                candidate.get('path_mean_risk') if candidate else None),
            'initial_target_terrain_risk': (
                candidate.get('terrain_risk') if candidate else None),
            'initial_path_max_risk': (
                candidate.get('path_max_risk') if candidate else None),
            'result': 'ACTIVE_AT_END',
            'cancel_reason': '固定时长结束时仍在执行；按协议不计为失败',
        })
    # scene/run 列让 goal_cycles.csv 可以直接跨场景拼接。
    for row in cycles:
        row['scene'] = metadata.get('scene_id')
        row['run'] = metadata.get('run_id')
    cycle_fields = ['scene', 'run'] + [
        field for field in (list(cycles[0]) if cycles else
                            (list(raw_cycles[0]) if raw_cycles else []))
        if field not in ('scene', 'run')]
    write_csv(run_dir / 'goal_cycles.csv', cycles, cycle_fields)

    reached = sum(row.get('result') == 'REACHED' for row in cycles)
    cancelled = sum(row.get('result') == 'CANCELLED' for row in cycles)
    failed = sum(row.get('result') == 'FAILED' for row in cycles)
    timeout = sum(row.get('result') == 'TIMEOUT' for row in cycles)
    completed = reached + cancelled + failed + timeout
    # ACTIVE_AT_END 是固定时长的正常结果，按协议不计入 FAILED。
    summary['targets'] = {
        'selected_count': selected_count, 'completed_count': completed,
        'reached_count': reached, 'cancelled_count': cancelled,
        'failed_count': failed, 'timeout_count': timeout,
        'failed_or_timeout_count': failed + timeout,
        'active_at_end_count': int(active_unfinished),
        'active_target_at_time_limit': (
            active_at_end if active_at_end >= 0 else None),
        'reach_rate_per_selected': divide(reached, selected_count),
        'cancel_rate_per_selected': divide(cancelled, selected_count),
        'failure_rate_per_selected': divide(failed, selected_count),
        'timeout_rate_per_selected': divide(timeout, selected_count),
        'mean_selected_path_risk': (
            statistics.mean(number(item.get('path_mean_risk'))
                            for item in accepted_risks)
            if accepted_risks else None),
        'max_executed_path_risk': (
            max(number(item.get('path_max_risk')) for item in accepted_risks)
            if accepted_risks else None),
        'mean_selected_target_terrain_risk': (
            statistics.mean(number(item.get('terrain_risk'))
                            for item in accepted_risks)
            if accepted_risks else None),
    }

    valid_decisions = [row for row in decisions
                       if str(row.get('valid')).lower() == 'true']
    actual_changes = []
    previous = object()
    for row in valid_decisions:
        current = row.get('actual_selected_id')
        if current != previous:
            actual_changes.append(row)
            previous = current
    frontier_diff = sum(bool(row['actual_differs_frontier_only'])
                        for row in valid_decisions)
    distance_diff = sum(bool(row['actual_differs_distance_aware'])
                        for row in valid_decisions)
    summary['terrain_decisions'] = {
        'valid_graph_frames': len(valid_decisions),
        'actual_target_decision_events': len(actual_changes),
        'frames_changed_vs_frontier_only': frontier_diff,
        'frames_changed_vs_distance_aware': distance_diff,
        'frame_change_ratio_vs_frontier_only': divide(
            frontier_diff, len(valid_decisions)),
        'frame_change_ratio_vs_distance_aware': divide(
            distance_diff, len(valid_decisions)),
        'target_events_changed_vs_frontier_only': sum(
            bool(row['actual_differs_frontier_only']) for row in actual_changes),
        'target_events_changed_vs_distance_aware': sum(
            bool(row['actual_differs_distance_aware']) for row in actual_changes),
    }

    failures = []
    for row in cycles:
        # ACTIVE_AT_END 单独由下方 TIME_LIMIT_ACTIVE_TARGET 记录，不算失败。
        if row.get('result') in ('REACHED', 'ACTIVE_AT_END'):
            continue
        failures.append({
            'ros_timestamp': row.get('finished_time'), 'source': 'goal_cycle',
            'event_type': row.get('result'),
            'target_id': row.get('target_id'),
            'reason': row.get('cancel_reason'),
        })
    last_state = None
    for row in runtime:
        state = row.get('state')
        if state == 'SAFE_STOP' and last_state != 'SAFE_STOP':
            failures.append({
                'ros_timestamp': row.get('ros_timestamp'),
                'source': 'execution_state', 'event_type': 'SAFE_STOP',
                'target_id': row.get('active_target_id'),
                'reason': row.get('state_reason'),
            })
        last_state = state
    if active_at_end >= 0:
        failures.append({
            'ros_timestamp': runtime[-1].get('ros_timestamp'),
            'source': 'benchmark', 'event_type': 'TIME_LIMIT_ACTIVE_TARGET',
            'target_id': active_at_end,
            'reason': '固定时长结束；不计为取消或失败',
        })
    # 基础设施级失败（Gazebo 未起、就绪超时）由 runner 写入 metadata；
    # 这里一并落进 failure_events.csv，保证失败 run 也留下分类证据。
    if metadata.get('termination_reason') == 'INFRASTRUCTURE_ERROR':
        failures.append({
            'ros_timestamp': None, 'source': 'runner',
            'event_type': 'INFRASTRUCTURE_ERROR',
            'target_id': None, 'reason': metadata.get('error'),
        })
    for row in failures:
        row['failure_class'] = FAILURE_CLASSES.get(
            row['event_type'], row['event_type'])
        row['counts_as_failure'] = row['event_type'] not in (
            'TIME_LIMIT_ACTIVE_TARGET',)
    write_csv(run_dir / 'failure_events.csv', failures,
              ['ros_timestamp', 'source', 'event_type', 'failure_class',
               'counts_as_failure', 'target_id', 'reason'])
    reason_counter = collections.Counter(
        '{}: {}'.format(row['event_type'], row.get('reason') or '')
        for row in failures if row['event_type'] != 'TIME_LIMIT_ACTIVE_TARGET')
    summary['failure_reasons'] = dict(reason_counter)
    summary['failure_classes'] = dict(collections.Counter(
        row['failure_class'] for row in failures if row['counts_as_failure']))

    parameter_validation = validate_frozen_parameters(run_dir)
    summary['validation']['frozen_parameters'] = parameter_validation
    write_version_evidence(run_dir, metadata)
    write_launch_args(run_dir, metadata)
    topic_info = (run_dir / 'cmd_vel_topic_info.txt').read_text(
        errors='replace') if (run_dir / 'cmd_vel_topic_info.txt').exists() else ''
    health_checks = {
        'termination_is_time_limit': metadata.get('termination_reason') == 'TIME_LIMIT',
        'velodyne_mean_at_least_5hz_sim': (
            summary['runtime_health']['velodyne_hz_sim']['mean'] or 0) >= 5.0,
        'plane_mean_at_least_1hz_sim': (
            summary['runtime_health']['plane_hz_sim']['mean'] or 0) >= 1.0,
        'graph_mean_at_least_0_5hz_sim': (
            summary['runtime_health']['informative_graph_hz_sim']['mean'] or 0) >= 0.5,
        'greedy_mean_at_least_0_5hz_sim': (
            summary['runtime_health']['greedy_hz_sim']['mean'] or 0) >= 0.5,
        'planner_produced_paths': max(
            number(row.get('local_planner_hz_sim')) for row in runtime) > 0,
        'gazebo_rtf_mean_at_least_0_2': (
            summary['runtime_health']['gazebo_rtf']['mean'] or 0) >= 0.2,
        'pathFollower_is_cmd_vel_publisher': '/pathFollower' in topic_info,
        'no_safe_stop': not any(
            row.get('state') == 'SAFE_STOP' for row in runtime),
        'at_least_one_valid_target': bool(valid_decisions),
        'frozen_parameters_match': parameter_validation['passed'],
    }
    summary['validation']['health_checks'] = health_checks
    summary['smoke_pass'] = all(health_checks.values())
    # run 的有效性只由基础设施与参数冻结决定。"整段窗口没有出现合格目标"是
    # 一个真实的算法/场景结果（例如 Scene 3 的走廊式可通行区导致 Graph 不连通），
    # 把它判成 INVALID 会把算法结论伪装成基础设施失败，因此单独成列。
    infrastructure_checks = {key: value for key, value in health_checks.items()
                             if key != 'at_least_one_valid_target'}
    summary['validation']['infrastructure_pass'] = all(
        infrastructure_checks.values())
    summary['validation']['exploration_produced_valid_target'] = bool(
        valid_decisions)
    summary['run_status'] = (
        'VALID' if summary['validation']['infrastructure_pass'] else 'INVALID')
    summary['exploration_outcome'] = (
        'PRODUCED_VALID_TARGETS' if valid_decisions
        else 'NO_VALID_TARGET_IN_WINDOW')
    with open(run_dir / 'summary.json', 'w') as stream:
        json.dump(summary, stream, indent=2, sort_keys=True, ensure_ascii=False)
        stream.write('\n')
    print(json.dumps({
        'run_dir': str(run_dir), 'run_status': summary['run_status'],
        'termination_reason': summary['termination_reason'],
        'simulation_duration_s': sim_duration,
        'known_area_gain_m2': known_gain, 'travelled_distance_m': distance,
        'selected_count': selected_count, 'reached_count': reached,
        'cancelled_count': cancelled, 'failed_count': failed,
        'smoke_pass': summary['smoke_pass'],
    }, indent=2, ensure_ascii=False))
    return 0 if summary['run_status'] == 'VALID' else 3


if __name__ == '__main__':
    sys.exit(main())
