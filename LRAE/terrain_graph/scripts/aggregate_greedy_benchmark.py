#!/usr/bin/env python3
"""聚合 Scene 1--4 的 Greedy-Terrain-v1 benchmark，并生成固定图表。"""

import argparse
import csv
import json
import math
import pathlib
import statistics

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


METRICS = (
    'known_area_gain_m2', 'travelled_distance_m',
    'known_area_gain_per_meter_m2_per_m',
    'known_area_gain_per_sim_second_m2_per_s', 'selected_count',
    'reached_count', 'cancelled_count', 'failed_or_timeout_count',
    'reach_rate_per_selected', 'cancel_rate_per_selected',
    'mean_selected_path_risk', 'max_executed_path_risk',
    'frame_change_ratio_vs_frontier_only',
    'frame_change_ratio_vs_distance_aware', 'gazebo_rtf_mean',
    'plane_hz_sim_mean', 'greedy_hz_sim_mean',
)


def nested(value, *keys):
    for key in keys:
        if value is None:
            return None
        value = value.get(key)
    return value


def run_row(path, summary):
    return {
        'scene_id': summary.get('scene_id'), 'run_id': summary.get('run_id'),
        'run_status': summary.get('run_status'),
        'termination_reason': summary.get('termination_reason'),
        'simulation_duration_s': summary.get('simulation_duration_s'),
        'wall_duration_s': summary.get('wall_duration_s'),
        'known_area_start_m2': nested(summary, 'progress', 'known_area_m2', 'start'),
        'known_area_end_m2': nested(summary, 'progress', 'known_area_m2', 'end'),
        'known_area_gain_m2': nested(summary, 'exploration_efficiency', 'known_area_gain_m2'),
        'travelled_distance_m': nested(summary, 'exploration_efficiency', 'travelled_distance_m'),
        'known_area_gain_per_meter_m2_per_m': nested(
            summary, 'exploration_efficiency', 'known_area_gain_per_meter_m2_per_m'),
        'known_area_gain_per_sim_second_m2_per_s': nested(
            summary, 'exploration_efficiency',
            'known_area_gain_per_sim_second_m2_per_s'),
        'frontier_cells_start': nested(summary, 'progress', 'frontier_cells', 'start'),
        'frontier_cells_end': nested(summary, 'progress', 'frontier_cells', 'end'),
        'visited_nodes_end': nested(summary, 'progress', 'visited_nodes', 'end'),
        'selected_count': nested(summary, 'targets', 'selected_count'),
        'reached_count': nested(summary, 'targets', 'reached_count'),
        'cancelled_count': nested(summary, 'targets', 'cancelled_count'),
        'failed_or_timeout_count': nested(summary, 'targets', 'failed_or_timeout_count'),
        'reach_rate_per_selected': nested(summary, 'targets', 'reach_rate_per_selected'),
        'cancel_rate_per_selected': nested(summary, 'targets', 'cancel_rate_per_selected'),
        'mean_selected_path_risk': nested(summary, 'targets', 'mean_selected_path_risk'),
        'max_executed_path_risk': nested(summary, 'targets', 'max_executed_path_risk'),
        'frame_change_ratio_vs_frontier_only': nested(
            summary, 'terrain_decisions', 'frame_change_ratio_vs_frontier_only'),
        'frame_change_ratio_vs_distance_aware': nested(
            summary, 'terrain_decisions', 'frame_change_ratio_vs_distance_aware'),
        'target_events_changed_vs_frontier_only': nested(
            summary, 'terrain_decisions', 'target_events_changed_vs_frontier_only'),
        'target_events_changed_vs_distance_aware': nested(
            summary, 'terrain_decisions', 'target_events_changed_vs_distance_aware'),
        'gazebo_rtf_mean': nested(summary, 'runtime_health', 'gazebo_rtf', 'mean'),
        'plane_hz_sim_mean': nested(summary, 'runtime_health', 'plane_hz_sim', 'mean'),
        'greedy_hz_sim_mean': nested(summary, 'runtime_health', 'greedy_hz_sim', 'mean'),
        'summary_path': str(path),
    }


def write_rows(path, rows):
    with open(path, 'w', newline='') as stream:
        if not rows:
            return
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def numeric(rows, key):
    values = []
    for row in rows:
        value = row.get(key)
        try:
            converted = float(value)
        except (TypeError, ValueError):
            continue
        if math.isfinite(converted):
            values.append(converted)
    return values


def scene_rows(rows):
    output = []
    for scene in range(1, 5):
        selected = [row for row in rows if int(row['scene_id']) == scene]
        valid = [row for row in selected if row['run_status'] == 'VALID']
        result = {
            'scene_id': scene, 'runs_total': len(selected),
            'runs_valid': len(valid),
            'valid_run_rate': len(valid) / len(selected) if selected else None,
        }
        for metric in METRICS:
            values = numeric(valid, metric)
            result[metric + '_mean'] = statistics.mean(values) if values else None
            result[metric + '_std'] = statistics.pstdev(values) if values else None
            result[metric + '_min'] = min(values) if values else None
            result[metric + '_max'] = max(values) if values else None
        output.append(result)
    return output


def smoke_row(path, summary):
    validation = summary.get('validation', {})
    return {
        'scene_id': summary.get('scene_id'), 'run_id': summary.get('run_id'),
        'run_status': summary.get('run_status'),
        'smoke_pass': summary.get('smoke_pass'),
        'termination_reason': summary.get('termination_reason'),
        'simulation_duration_s': summary.get('simulation_duration_s'),
        'validation_error': validation.get('error'),
        'summary_path': str(path),
    }


def plot_known_area(root, rows, charts):
    fig, axis = plt.subplots(figsize=(9, 5.4))
    for row in rows:
        if row['run_status'] != 'VALID':
            continue
        run_dir = pathlib.Path(row['summary_path']).parent
        with open(run_dir / 'runtime.csv', newline='') as stream:
            runtime = list(csv.DictReader(stream))
        if not runtime:
            continue
        t0 = float(runtime[0]['ros_timestamp'])
        times = [float(item['ros_timestamp']) - t0 for item in runtime]
        areas = [float(item['known_area_m2']) for item in runtime]
        axis.plot(times, areas, linewidth=1.2, alpha=0.82,
                  label='S{}-{}'.format(row['scene_id'], row['run_id']))
    axis.set_xlabel('Simulation time (s)')
    axis.set_ylabel('Known terrain area (m²)')
    axis.set_title('Greedy-Terrain-v1: known area vs. simulation time')
    axis.grid(True, alpha=0.25)
    axis.legend(fontsize=7, ncol=2)
    fig.tight_layout()
    fig.savefig(charts / 'known_area_vs_time.png', dpi=170)
    plt.close(fig)


def plot_efficiency(rows, charts):
    valid = [row for row in rows if row['run_status'] == 'VALID']
    labels = ['S{}-{}'.format(row['scene_id'], row['run_id']) for row in valid]
    values = [float(row['known_area_gain_per_meter_m2_per_m'] or 0) for row in valid]
    fig, axis = plt.subplots(figsize=(9, 5.2))
    axis.bar(range(len(values)), values, color='#2878B5')
    axis.set_xticks(range(len(labels)), labels, rotation=45, ha='right')
    axis.set_ylabel('Known-area gain / travel (m²/m)')
    axis.set_title('Exploration efficiency by run')
    axis.grid(axis='y', alpha=0.25)
    fig.tight_layout()
    fig.savefig(charts / 'known_area_gain_per_distance.png', dpi=170)
    plt.close(fig)


def plot_goals(rows, charts):
    valid = [row for row in rows if row['run_status'] == 'VALID']
    labels = ['S{}-{}'.format(row['scene_id'], row['run_id']) for row in valid]
    reached = [float(row['reached_count'] or 0) for row in valid]
    cancelled = [float(row['cancelled_count'] or 0) for row in valid]
    failed = [float(row['failed_or_timeout_count'] or 0) for row in valid]
    x = list(range(len(valid)))
    fig, axis = plt.subplots(figsize=(9, 5.2))
    axis.bar(x, reached, label='Reached', color='#3BA272')
    axis.bar(x, cancelled, bottom=reached, label='Cancelled', color='#FAC858')
    bases = [a + b for a, b in zip(reached, cancelled)]
    axis.bar(x, failed, bottom=bases, label='Failed/timeout', color='#EE6666')
    axis.set_xticks(x, labels, rotation=45, ha='right')
    axis.set_ylabel('Completed goal cycles')
    axis.set_title('Goal execution outcomes by run')
    axis.legend()
    axis.grid(axis='y', alpha=0.25)
    fig.tight_layout()
    fig.savefig(charts / 'goal_execution_counts.png', dpi=170)
    plt.close(fig)


def plot_decision_changes(rows, charts):
    valid = [row for row in rows if row['run_status'] == 'VALID']
    labels = ['S{}-{}'.format(row['scene_id'], row['run_id']) for row in valid]
    frontier = [float(row['frame_change_ratio_vs_frontier_only'] or 0)
                for row in valid]
    distance = [float(row['frame_change_ratio_vs_distance_aware'] or 0)
                for row in valid]
    x = list(range(len(valid)))
    width = 0.38
    fig, axis = plt.subplots(figsize=(9, 5.2))
    axis.bar([item - width / 2 for item in x], frontier, width,
             label='vs Frontier-only')
    axis.bar([item + width / 2 for item in x], distance, width,
             label='vs Distance-aware')
    axis.set_xticks(x, labels, rotation=45, ha='right')
    axis.set_ylabel('Different-target frame ratio')
    axis.set_ylim(bottom=0)
    axis.set_title('Offline counterfactual target differences')
    axis.legend()
    axis.grid(axis='y', alpha=0.25)
    fig.tight_layout()
    fig.savefig(charts / 'terrain_target_change_ratio.png', dpi=170)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--benchmark-root', required=True)
    args = parser.parse_args()
    root = pathlib.Path(args.benchmark_root).resolve()
    summaries = sorted(root.glob('scene[1-4]/run*/summary.json'))
    rows = []
    for path in summaries:
        with open(path) as stream:
            rows.append(run_row(path, json.load(stream)))
    rows.sort(key=lambda row: (int(row['scene_id']), row['run_id']))
    write_rows(root / 'benchmark_summary.csv', rows)
    smoke = []
    for path in sorted(root.glob('smoke/scene[1-4]/run*/summary.json')):
        with open(path) as stream:
            smoke.append(smoke_row(path, json.load(stream)))
    smoke.sort(key=lambda row: (int(row['scene_id']), row['run_id']))
    write_rows(root / 'smoke_summary.csv', smoke)
    scenes = scene_rows(rows)
    smoke_by_scene = {int(row['scene_id']): row for row in smoke}
    for row in scenes:
        qualification = smoke_by_scene.get(int(row['scene_id']))
        row['smoke_attempted'] = qualification is not None
        row['smoke_pass'] = qualification.get('smoke_pass') if qualification else None
        row['smoke_termination_reason'] = (
            qualification.get('termination_reason') if qualification else None)
        row['smoke_validation_error'] = (
            qualification.get('validation_error') if qualification else None)
    write_rows(root / 'scene_summary.csv', scenes)
    charts = root / 'charts'
    charts.mkdir(exist_ok=True)
    plot_known_area(root, rows, charts)
    plot_efficiency(rows, charts)
    plot_goals(rows, charts)
    plot_decision_changes(rows, charts)
    aggregate = {
        'baseline_name': 'Greedy-Terrain-v1', 'full_runs': len(rows),
        'valid_runs': sum(row['run_status'] == 'VALID' for row in rows),
        'smoke_runs': smoke,
        'scene_rows': scenes,
    }
    with open(root / 'aggregate_summary.json', 'w') as stream:
        json.dump(aggregate, stream, indent=2, sort_keys=True,
                  ensure_ascii=False)
        stream.write('\n')
    print(json.dumps(aggregate, indent=2, ensure_ascii=False))


if __name__ == '__main__':
    main()
