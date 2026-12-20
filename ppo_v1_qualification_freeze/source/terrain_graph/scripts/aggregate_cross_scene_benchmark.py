#!/usr/bin/env python3
"""聚合 Greedy-Terrain-v1 跨场景 benchmark。

输出统一 run CSV、scene summary CSV、macro/pooled 跨场景统计和少量图表。
macro 与 pooled 明确分开：场景难度不同，把 12 个 run 直接混合平均会被难度
差异掩盖，因此以 macro（先场景内平均，再跨场景平均）为主口径。
"""

import argparse
import collections
import csv
import json
import math
import pathlib
import statistics

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


# 统一 run CSV 的列顺序按协议要求固定。
RUN_FIELDS = (
    'Scene', 'Run', 'Valid', 'Status', 'ExplorationOutcome',
    'TerminationReason', 'Duration',
    'KnownStart', 'KnownEnd', 'KnownGain', 'KnownPeak', 'Distance',
    'AreaPerMeter', 'AreaPerSecond', 'TargetsAccepted', 'Reached',
    'Cancelled', 'Failed', 'Timeout', 'ActiveAtEnd', 'ReachRate',
    'CancelRate', 'FailureRate', 'MeanPathRisk', 'MaxPathRisk',
    'VisitedNodesEnd', 'FrontierCellsStart', 'FrontierCellsEnd',
    'ValidGraphFrames', 'TargetChangeEvents',
    'TerrainVsFrontierFrames', 'TerrainVsDistanceFrames',
    'TerrainVsFrontierFrameRatio', 'TerrainVsDistanceFrameRatio',
    'TerrainVsFrontierEvents', 'TerrainVsDistanceEvents',
    'RTF', 'VelodyneHz', 'RegisteredHz', 'PlaneHz', 'GraphHz', 'GreedyHz',
    'PlannerHz', 'SensorConversionCPU', 'FitplaneCPU',
    'GzserverCPU', 'GzserverRSSMiB', 'GzserverRSSGrowthRatio',
    'MapResolution', 'RunDir',
)
# 场景级与跨场景统计的核心指标。
SCENE_METRICS = (
    'KnownGain', 'Distance', 'AreaPerMeter', 'AreaPerSecond',
    'TargetsAccepted', 'Reached', 'Cancelled', 'Failed', 'Timeout',
    'ReachRate', 'CancelRate', 'FailureRate', 'MeanPathRisk', 'MaxPathRisk',
    'VisitedNodesEnd', 'TerrainVsFrontierFrameRatio',
    'TerrainVsDistanceFrameRatio', 'RTF', 'GzserverCPU', 'GzserverRSSMiB',
)


def nested(value, *keys):
    for key in keys:
        if value is None:
            return None
        value = value.get(key)
    return value


def to_float(value):
    try:
        converted = float(value)
    except (TypeError, ValueError):
        return None
    return converted if math.isfinite(converted) else None


def numbers(rows, key):
    return [value for value in (to_float(row.get(key)) for row in rows)
            if value is not None]


def describe(values):
    if not values:
        return {'count': 0, 'mean': None, 'std': None, 'min': None,
                'max': None}
    return {'count': len(values), 'mean': statistics.mean(values),
            'std': statistics.pstdev(values), 'min': min(values),
            'max': max(values)}


def run_row(path, summary):
    resources = nested(summary, 'runtime_health', 'resources') or {}
    rss_mean = nested(resources, 'gzserver_rss_bytes', 'mean')
    return {
        'Scene': summary.get('scene_id'), 'Run': summary.get('run_id'),
        'Valid': summary.get('run_status') == 'VALID',
        'Status': summary.get('run_status'),
        'ExplorationOutcome': summary.get('exploration_outcome'),
        'TerminationReason': summary.get('termination_reason'),
        'Duration': summary.get('simulation_duration_s'),
        'KnownStart': nested(summary, 'known_area', 'start_m2'),
        'KnownEnd': nested(summary, 'known_area', 'end_m2'),
        'KnownGain': nested(summary, 'known_area', 'gain_m2'),
        'KnownPeak': nested(summary, 'known_area', 'peak_m2'),
        'Distance': nested(summary, 'exploration_efficiency',
                           'travelled_distance_m'),
        'AreaPerMeter': nested(summary, 'exploration_efficiency',
                               'known_area_gain_per_meter_m2_per_m'),
        'AreaPerSecond': nested(summary, 'exploration_efficiency',
                                'known_area_gain_per_sim_second_m2_per_s'),
        'TargetsAccepted': nested(summary, 'targets', 'selected_count'),
        'Reached': nested(summary, 'targets', 'reached_count'),
        'Cancelled': nested(summary, 'targets', 'cancelled_count'),
        'Failed': nested(summary, 'targets', 'failed_count'),
        'Timeout': nested(summary, 'targets', 'timeout_count'),
        'ActiveAtEnd': nested(summary, 'targets', 'active_at_end_count'),
        'ReachRate': nested(summary, 'targets', 'reach_rate_per_selected'),
        'CancelRate': nested(summary, 'targets', 'cancel_rate_per_selected'),
        'FailureRate': nested(summary, 'targets', 'failure_rate_per_selected'),
        'MeanPathRisk': nested(summary, 'targets', 'mean_selected_path_risk'),
        'MaxPathRisk': nested(summary, 'targets', 'max_executed_path_risk'),
        'VisitedNodesEnd': nested(summary, 'progress', 'visited_nodes', 'end'),
        'FrontierCellsStart': nested(summary, 'progress', 'frontier_cells',
                                     'start'),
        'FrontierCellsEnd': nested(summary, 'progress', 'frontier_cells', 'end'),
        'ValidGraphFrames': nested(summary, 'terrain_decisions',
                                   'valid_graph_frames'),
        'TargetChangeEvents': nested(summary, 'terrain_decisions',
                                     'actual_target_decision_events'),
        'TerrainVsFrontierFrames': nested(summary, 'terrain_decisions',
                                          'frames_changed_vs_frontier_only'),
        'TerrainVsDistanceFrames': nested(summary, 'terrain_decisions',
                                          'frames_changed_vs_distance_aware'),
        'TerrainVsFrontierFrameRatio': nested(
            summary, 'terrain_decisions',
            'frame_change_ratio_vs_frontier_only'),
        'TerrainVsDistanceFrameRatio': nested(
            summary, 'terrain_decisions',
            'frame_change_ratio_vs_distance_aware'),
        'TerrainVsFrontierEvents': nested(
            summary, 'terrain_decisions',
            'target_events_changed_vs_frontier_only'),
        'TerrainVsDistanceEvents': nested(
            summary, 'terrain_decisions',
            'target_events_changed_vs_distance_aware'),
        'RTF': nested(summary, 'runtime_health', 'gazebo_rtf', 'mean'),
        'VelodyneHz': nested(summary, 'runtime_health', 'velodyne_hz_sim',
                             'mean'),
        'RegisteredHz': nested(summary, 'runtime_health', 'registered_hz_sim',
                               'mean'),
        'PlaneHz': nested(summary, 'runtime_health', 'plane_hz_sim', 'mean'),
        'GraphHz': nested(summary, 'runtime_health',
                          'informative_graph_hz_sim', 'mean'),
        'GreedyHz': nested(summary, 'runtime_health', 'greedy_hz_sim', 'mean'),
        'PlannerHz': nested(summary, 'runtime_health', 'local_planner_hz_sim',
                            'mean'),
        'SensorConversionCPU': nested(summary, 'runtime_health',
                                      'sensor_conversion_cpu', 'mean'),
        'FitplaneCPU': nested(summary, 'runtime_health', 'fitplane_cpu',
                              'mean'),
        'GzserverCPU': nested(resources, 'gzserver_cpu_percent', 'mean'),
        'GzserverRSSMiB': (rss_mean / 2 ** 20) if rss_mean else None,
        'GzserverRSSGrowthRatio': resources.get('gzserver_rss_growth_ratio'),
        'MapResolution': summary.get('map_resolution_m'),
        'RunDir': str(path.parent),
    }


def write_csv(path, rows, fieldnames):
    with open(path, 'w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=fieldnames,
                                extrasaction='ignore')
        writer.writeheader()
        writer.writerows(rows)


def scene_summary_rows(rows, scenes):
    output = []
    for scene in scenes:
        selected = [row for row in rows if row['Scene'] == scene]
        valid = [row for row in selected if row['Valid']]
        entry = {'Scene': scene, 'Runs': len(selected), 'ValidRuns': len(valid),
                 'InvalidRuns': len(selected) - len(valid),
                 'RunsWithValidTarget': sum(
                     row['ExplorationOutcome'] == 'PRODUCED_VALID_TARGETS'
                     for row in selected)}
        for metric in SCENE_METRICS:
            summary = describe(numbers(valid, metric))
            entry[metric + 'Mean'] = summary['mean']
            entry[metric + 'Std'] = summary['std']
            entry[metric + 'Min'] = summary['min']
            entry[metric + 'Max'] = summary['max']
        output.append(entry)
    return output


def cross_scene_statistics(rows, scene_rows):
    """macro：先场景内平均再跨场景平均；pooled：所有 valid run 直接混合。"""
    valid = [row for row in rows if row['Valid']]
    macro = {}
    pooled = {}
    for metric in SCENE_METRICS:
        scene_means = [row[metric + 'Mean'] for row in scene_rows
                       if row[metric + 'Mean'] is not None
                       and row['ValidRuns'] > 0]
        macro[metric] = describe(scene_means)
        macro[metric]['scene_count'] = len(scene_means)
        pooled[metric] = describe(numbers(valid, metric))
    return {
        'macro_average': macro,
        'pooled_average': pooled,
        'macro_definition': (
            '先对每个 Scene 的 valid run 求均值，再对各 Scene 均值求平均；'
            '每个场景权重相同'),
        'pooled_definition': (
            '把所有 valid run 混合后直接统计；场景难度不同，仅作参考'),
        'valid_run_count': len(valid),
        'total_run_count': len(rows),
    }


def failure_inventory(root, rows):
    """汇总所有 run 的失败事件，失败 run 一律保留。"""
    inventory = []
    counter = collections.Counter()
    for row in rows:
        path = pathlib.Path(row['RunDir']) / 'failure_events.csv'
        if not path.exists():
            continue
        with open(path, newline='') as stream:
            for event in csv.DictReader(stream):
                entry = {'Scene': row['Scene'], 'Run': row['Run']}
                entry.update(event)
                inventory.append(entry)
                if str(event.get('counts_as_failure')).lower() == 'true':
                    counter[event.get('failure_class')] += 1
    if inventory:
        fields = ['Scene', 'Run', 'ros_timestamp', 'source', 'event_type',
                  'failure_class', 'counts_as_failure', 'target_id', 'reason']
        write_csv(root / 'cross_scene_failures.csv', inventory, fields)
    return dict(counter)


def degradation_inventory(rows):
    """长时退化观察：registered cloud / plane / RTF 的前后半窗差异。"""
    output = []
    for row in rows:
        if not row['Valid']:
            continue
        path = pathlib.Path(row['RunDir']) / 'summary.json'
        with open(path) as stream:
            summary = json.load(stream)
        degradation = nested(summary, 'runtime_health', 'degradation') or {}
        if not degradation.get('available'):
            continue
        entry = {'Scene': row['Scene'], 'Run': row['Run']}
        for field in ('registered_hz_sim', 'plane_hz_sim', 'gazebo_rtf',
                      'sensor_conversion_cpu'):
            block = degradation.get(field) or {}
            entry[field + '_first_half'] = block.get('first_half_mean')
            entry[field + '_second_half'] = block.get('second_half_mean')
            entry[field + '_relative_change'] = block.get('relative_change')
        entry['gzserver_rss_growth_ratio'] = row['GzserverRSSGrowthRatio']
        output.append(entry)
    return output


def boxplot_by_scene(rows, scenes, metric, title, ylabel, path):
    groups = []
    labels = []
    for scene in scenes:
        values = numbers([row for row in rows
                          if row['Scene'] == scene and row['Valid']], metric)
        groups.append(values if values else [0.0])
        labels.append('Scene {}\n(n={})'.format(scene, len(values)))
    figure, axis = plt.subplots(figsize=(8.4, 5.0))
    axis.boxplot(groups, labels=labels, showmeans=True)
    for index, values in enumerate(groups, start=1):
        axis.scatter([index] * len(values), values, alpha=0.65, s=26,
                     color='#2878B5', zorder=3)
    axis.set_ylabel(ylabel)
    axis.set_title(title)
    axis.grid(axis='y', alpha=0.25)
    figure.tight_layout()
    figure.savefig(path, dpi=170)
    plt.close(figure)


def stacked_outcomes(rows, scenes, path):
    labels, reached, cancelled, failed, active = [], [], [], [], []
    for scene in scenes:
        valid = [row for row in rows if row['Scene'] == scene and row['Valid']]
        labels.append('Scene {}'.format(scene))
        reached.append(sum(numbers(valid, 'Reached')))
        cancelled.append(sum(numbers(valid, 'Cancelled')))
        failed.append(sum(numbers(valid, 'Failed')) +
                      sum(numbers(valid, 'Timeout')))
        active.append(sum(numbers(valid, 'ActiveAtEnd')))
    x = list(range(len(labels)))
    figure, axis = plt.subplots(figsize=(8.4, 5.0))
    axis.bar(x, reached, label='Reached', color='#3BA272')
    axis.bar(x, cancelled, bottom=reached, label='Cancelled', color='#FAC858')
    base = [a + b for a, b in zip(reached, cancelled)]
    axis.bar(x, failed, bottom=base, label='Failed/Timeout', color='#EE6666')
    base = [a + b for a, b in zip(base, failed)]
    axis.bar(x, active, bottom=base, label='Active at end (not a failure)',
             color='#9DA7B3')
    axis.set_xticks(x)
    axis.set_xticklabels(labels)
    axis.set_ylabel('Goal cycles (sum over valid runs)')
    axis.set_title('Goal execution outcomes by scene')
    axis.legend(fontsize=8)
    axis.grid(axis='y', alpha=0.25)
    figure.tight_layout()
    figure.savefig(path, dpi=170)
    plt.close(figure)


def terrain_change_chart(rows, scenes, path):
    labels, frontier, distance = [], [], []
    for scene in scenes:
        valid = [row for row in rows if row['Scene'] == scene and row['Valid']]
        labels.append('Scene {}'.format(scene))
        frontier_values = numbers(valid, 'TerrainVsFrontierFrameRatio')
        distance_values = numbers(valid, 'TerrainVsDistanceFrameRatio')
        frontier.append(statistics.mean(frontier_values)
                        if frontier_values else 0.0)
        distance.append(statistics.mean(distance_values)
                        if distance_values else 0.0)
    x = list(range(len(labels)))
    width = 0.38
    figure, axis = plt.subplots(figsize=(8.4, 5.0))
    axis.bar([item - width / 2 for item in x], frontier, width,
             label='vs Frontier-only', color='#2878B5')
    axis.bar([item + width / 2 for item in x], distance, width,
             label='vs Distance-aware', color='#F8AC8C')
    axis.set_xticks(x)
    axis.set_xticklabels(labels)
    axis.set_ylabel('Different-target frame ratio (mean of runs)')
    axis.set_title('Deployed terrain-aware target vs offline counterfactuals')
    axis.legend(fontsize=8)
    axis.grid(axis='y', alpha=0.25)
    figure.tight_layout()
    figure.savefig(path, dpi=170)
    plt.close(figure)


def runtime_chart(rows, scenes, path):
    labels, rtf, rss = [], [], []
    for scene in scenes:
        valid = [row for row in rows if row['Scene'] == scene and row['Valid']]
        labels.append('Scene {}'.format(scene))
        rtf_values = numbers(valid, 'RTF')
        rss_values = numbers(valid, 'GzserverRSSMiB')
        rtf.append(statistics.mean(rtf_values) if rtf_values else 0.0)
        rss.append(statistics.mean(rss_values) if rss_values else 0.0)
    figure, axis = plt.subplots(figsize=(8.4, 5.0))
    x = list(range(len(labels)))
    axis.bar(x, rtf, color='#2878B5', label='Gazebo RTF (mean)')
    axis.set_xticks(x)
    axis.set_xticklabels(labels)
    axis.set_ylabel('Gazebo RTF')
    axis.set_ylim(0, max(1.0, max(rtf) * 1.25) if rtf else 1.0)
    axis.grid(axis='y', alpha=0.25)
    twin = axis.twinx()
    twin.plot(x, rss, color='#C82423', marker='o', linewidth=1.6,
              label='gzserver RSS (MiB)')
    twin.set_ylabel('gzserver RSS (MiB)')
    handles = axis.get_legend_handles_labels()[0] + \
        twin.get_legend_handles_labels()[0]
    labels_all = axis.get_legend_handles_labels()[1] + \
        twin.get_legend_handles_labels()[1]
    axis.legend(handles, labels_all, fontsize=8, loc='lower left')
    axis.set_title('Runtime cost by scene')
    figure.tight_layout()
    figure.savefig(path, dpi=170)
    plt.close(figure)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--benchmark-root', required=True)
    args = parser.parse_args()
    root = pathlib.Path(args.benchmark_root).resolve()

    rows = []
    for path in sorted(root.glob('scene[1-4]/run*/summary.json')):
        with open(path) as stream:
            rows.append(run_row(path, json.load(stream)))
    rows.sort(key=lambda row: (int(row['Scene'] or 0), str(row['Run'])))
    if not rows:
        raise SystemExit('没有找到任何 run summary: {}'.format(root))
    scenes = sorted({int(row['Scene']) for row in rows})

    write_csv(root / 'cross_scene_runs.csv', rows, list(RUN_FIELDS))
    scene_rows = scene_summary_rows(rows, scenes)
    scene_fields = ['Scene', 'Runs', 'ValidRuns', 'InvalidRuns',
                    'RunsWithValidTarget']
    for metric in SCENE_METRICS:
        scene_fields += [metric + suffix
                         for suffix in ('Mean', 'Std', 'Min', 'Max')]
    write_csv(root / 'cross_scene_summary.csv', scene_rows, scene_fields)

    statistics_block = cross_scene_statistics(rows, scene_rows)
    failures = failure_inventory(root, rows)
    degradation = degradation_inventory(rows)
    if degradation:
        write_csv(root / 'cross_scene_degradation.csv', degradation,
                  list(degradation[0]))

    charts = root / 'charts'
    charts.mkdir(exist_ok=True)
    boxplot_by_scene(rows, scenes, 'KnownGain',
                     'Known area gain by scene (300 s runs)',
                     'Known area gain (m²)', charts / 'known_area_gain.png')
    boxplot_by_scene(rows, scenes, 'AreaPerMeter',
                     'Known area gain per metre travelled by scene',
                     'Gain / travel (m²/m)', charts / 'area_gain_per_meter.png')
    stacked_outcomes(rows, scenes, charts / 'goal_outcomes.png')
    terrain_change_chart(rows, scenes, charts / 'terrain_change_ratio.png')
    runtime_chart(rows, scenes, charts / 'runtime_health.png')

    aggregate = {
        'baseline_name': 'Greedy-Terrain-v1',
        'scenes': scenes,
        'run_count': len(rows),
        'valid_run_count': sum(row['Valid'] for row in rows),
        'scene_summary': scene_rows,
        'cross_scene_statistics': statistics_block,
        'failure_class_counts': failures,
        'closed_loop_controllers_executed': ['Greedy-Terrain-v1'],
        'counterfactual_only': ['Frontier-only', 'Distance-aware'],
        'coverage_percent_reported': False,
        'interpretation_limit': (
            '只有 Greedy-Terrain-v1 真正闭环执行；Frontier-only 与 '
            'Distance-aware 仅为离线反事实，因此只能声称 terrain 项改变决策，'
            '不能声称探索性能更优'),
    }
    with open(root / 'cross_scene_aggregate.json', 'w') as stream:
        json.dump(aggregate, stream, indent=2, sort_keys=True,
                  ensure_ascii=False)
        stream.write('\n')
    print(json.dumps({
        'run_count': aggregate['run_count'],
        'valid_run_count': aggregate['valid_run_count'],
        'failure_class_counts': failures,
        'scene_valid_runs': {row['Scene']: row['ValidRuns']
                             for row in scene_rows},
    }, indent=2, ensure_ascii=False))


if __name__ == '__main__':
    main()
