#!/usr/bin/env python3
"""汇总 Scene 3 冷启动正式记录与只读诊断记录。"""

import argparse
import csv
import gzip
import json
import math
import pathlib

from terrain_graph.core import TerrainGrid, build_graph


CHECKPOINTS = (0, 10, 30, 60, 90, 120)
FORMAL_RUNS = ('run01', 'run02', 'run03')
DIAGNOSTIC_RUNS = ('diag01', 'diag02', 'diag03', 'diag04')


def read_csv(path):
    with open(path, newline='') as stream:
        return list(csv.DictReader(stream))


def write_csv(path, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    if not rows:
        return
    with open(path, 'w', newline='') as stream:
        writer = csv.DictWriter(
            stream, fieldnames=list(rows[0]), lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)


def nearest(rows, timestamp):
    return min(rows, key=lambda row: abs(float(row['ros_timestamp']) - timestamp))


def load_snapshots(path):
    with gzip.open(path, 'rt') as stream:
        return [json.loads(line) for line in stream]


def snapshot_grid(snapshot, replace_99=False):
    data = [98 if replace_99 and value == 99 else value
            for value in snapshot['data']]
    return TerrainGrid(
        snapshot['origin_x'], snapshot['origin_y'], snapshot['resolution'],
        snapshot['width'], snapshot['height'], data)


def graph_connectivity(graph, robot_x, robot_y, threshold=0.3):
    nodes = {node.node_id: node for node in graph.nodes}
    safe = [edge for edge in graph.edges
            if not edge.blocked and edge.unknown_ratio <= threshold + 1e-9]
    if not nodes:
        return len(safe), 0
    current = min(nodes.values(), key=lambda node: (
        math.hypot(node.x - robot_x, node.y - robot_y), node.node_id))
    if math.hypot(current.x - robot_x, current.y - robot_y) > 3.0 + 1e-9:
        return len(safe), 0
    adjacency = {node_id: [] for node_id in nodes}
    for edge in safe:
        adjacency[edge.from_id].append(edge.to_id)
        adjacency[edge.to_id].append(edge.from_id)
    reached = {current.node_id}
    queue = [current.node_id]
    while queue:
        node_id = queue.pop()
        for other in adjacency[node_id]:
            if other not in reached:
                reached.add(other)
                queue.append(other)
    return len(safe), len(reached)


def offset_graph(grid, spacing, offset_x, offset_y, edge_radius=4.5,
                 sample_step=0.15, unknown_threshold=0.3):
    max_x = grid.origin_x + grid.width * grid.resolution
    max_y = grid.origin_y + grid.height * grid.resolution
    ix0 = int(math.ceil((grid.origin_x - offset_x) / spacing))
    ix1 = int(math.floor((max_x - spacing * 1e-9 - offset_x) / spacing))
    iy0 = int(math.ceil((grid.origin_y - offset_y) / spacing))
    iy1 = int(math.floor((max_y - spacing * 1e-9 - offset_y) / spacing))
    nodes = []
    for iy in range(iy0, iy1 + 1):
        for ix in range(ix0, ix1 + 1):
            x, y = ix * spacing + offset_x, iy * spacing + offset_y
            query = grid.query(x, y)
            if query.known and not query.blocked:
                nodes.append((x, y))
    base = []
    blocked = 0
    for index, left in enumerate(nodes):
        for right in nodes[index + 1:]:
            distance = math.hypot(right[0] - left[0], right[1] - left[1])
            if distance > edge_radius + 1e-9:
                continue
            _, _, unknown_ratio, is_blocked = grid.line_statistics(
                left[0], left[1], right[0], right[1], sample_step)
            if is_blocked:
                blocked += 1
            else:
                base.append(unknown_ratio)
    return len(nodes), len(base), sum(
        ratio <= unknown_threshold + 1e-9 for ratio in base), blocked


def formal_timeline(formal_root):
    output = []
    for run in FORMAL_RUNS:
        run_dir = formal_root / run
        metadata = json.load(open(run_dir / 'run_metadata.json'))
        t0 = metadata['benchmark_start_ros_s']
        runtime = read_csv(run_dir / 'runtime.csv')
        terrain = read_csv(run_dir / 'terrain_graph_runtime.csv')
        informative = read_csv(run_dir / 'informative_runtime.csv')
        greedy = read_csv(run_dir / 'greedy_runtime.csv')
        for checkpoint in CHECKPOINTS:
            row = {'run': run, 'checkpoint_s': checkpoint}
            samples = {
                'runtime': nearest(runtime, t0 + checkpoint),
                'terrain': nearest(terrain, t0 + checkpoint),
                'informative': nearest(informative, t0 + checkpoint),
                'greedy': nearest(greedy, t0 + checkpoint),
            }
            row['actual_time_s'] = (
                float(samples['greedy']['ros_timestamp']) - t0)
            for key in ('known_cells', 'known_area_m2', 'travelled_distance_m'):
                row[key] = samples['runtime'][key]
            for key in ('nodes', 'edges', 'blocked_edge_count',
                        'unknown_edge_ratio_mean', 'map_width', 'map_height',
                        'origin_x', 'origin_y'):
                row['graph_' + key] = samples['terrain'][key]
            for key in ('frontier_cells', 'frontier_clusters', 'visited_nodes',
                        'execution_safe_edges', 'execution_unsafe_edges'):
                row[key] = samples['informative'][key]
            for key in ('eligible_candidate_count', 'reachable_candidate_count',
                        'valid', 'reason'):
                row['greedy_' + key] = samples['greedy'][key]
            output.append(row)
    return output


def first_time(rows, t0, predicate, clamp=True):
    times = [float(row['ros_timestamp']) - t0 for row in rows if predicate(row)]
    if not times:
        return None
    value = min(times)
    return max(0.0, value) if clamp else value


def diagnostic_outputs(root):
    checkpoints = []
    transitions = []
    initial_rejections = []
    sensitivity = []
    edge_samples = []
    run_data = {}
    for run in DIAGNOSTIC_RUNS:
        run_dir = root / 'scene3' / run
        metadata = json.load(open(run_dir / 'run_metadata.json'))
        t0 = metadata['benchmark_start_ros_s']
        rows = read_csv(run_dir / 'diagnostic' / 'scene3_coldstart_timeseries.csv')
        snapshots = load_snapshots(run_dir / 'diagnostic' / 'map_snapshots.jsonl.gz')
        snapshot_by_index = {item['sample_index']: item for item in snapshots}
        run_data[run] = (metadata, rows, snapshot_by_index)
        after_start = [row for row in rows
                       if float(row['ros_timestamp']) >= t0 - 0.6]
        transition = {
            'run': run,
            'T_graph_s': first_time(after_start, t0, lambda row:
                int(row['graph_nodes']) >= 5 and int(row['base_graph_edges']) >= 1),
            'T_safe_s': first_time(after_start, t0, lambda row:
                int(row['safe_current_component_nodes']) >= 2),
            'T_candidate_s': first_time(after_start, t0, lambda row:
                int(row['funnel_reachable_safe']) > 0),
            'T_target_s': first_time(after_start, t0, lambda row:
                row['greedy_valid'] == 'True'),
            'first_observed_target_relative_t0_s': first_time(
                rows, t0, lambda row: row['greedy_valid'] == 'True', False),
        }
        transitions.append(transition)
        for checkpoint in CHECKPOINTS:
            row = dict(nearest(rows, t0 + checkpoint))
            row = {'run': run, 'checkpoint_s': checkpoint,
                   'actual_time_s': float(row['ros_timestamp']) - t0, **row}
            checkpoints.append(row)

        initial = rows[0]
        for reason in ('generated', 'out_of_map', 'unknown', 'blocked_99',
                       'blocked_100', 'other'):
            initial_rejections.append({
                'run': run, 'sample_index': initial['sample_index'],
                'reason': reason.upper(),
                'count': initial['lattice_' + reason],
            })

        initial_snapshot = snapshot_by_index[int(initial['sample_index'])]
        grid = snapshot_grid(initial_snapshot)
        robot_x, robot_y = float(initial['laser_x']), float(initial['laser_y'])
        for resolution in (1.5, 2.0, 2.5):
            graph = build_graph(grid, resolution, 4.5, 0.9, 0.15)
            safe, component = graph_connectivity(graph, robot_x, robot_y, 0.3)
            sensitivity.append({
                'run': run, 'kind': 'node_resolution_m', 'value': resolution,
                'nodes': len(graph.nodes), 'base_edges': len(graph.edges),
                'safe_edges': safe, 'current_component_nodes': component,
                'blocked_pairs': graph.blocked_edge_count,
            })
        for radius in (3.5, 4.5, 5.5):
            graph = build_graph(grid, 2.0, radius, 0.9, 0.15)
            safe, component = graph_connectivity(graph, robot_x, robot_y, 0.3)
            sensitivity.append({
                'run': run, 'kind': 'edge_radius_m', 'value': radius,
                'nodes': len(graph.nodes), 'base_edges': len(graph.edges),
                'safe_edges': safe, 'current_component_nodes': component,
                'blocked_pairs': graph.blocked_edge_count,
            })
        baseline = build_graph(grid, 2.0, 4.5, 0.9, 0.15)
        for threshold in (0.2, 0.3, 0.4, 0.5, 0.6):
            safe, component = graph_connectivity(
                baseline, robot_x, robot_y, threshold)
            sensitivity.append({
                'run': run, 'kind': 'unknown_threshold', 'value': threshold,
                'nodes': len(baseline.nodes), 'base_edges': len(baseline.edges),
                'safe_edges': safe, 'current_component_nodes': component,
                'blocked_pairs': baseline.blocked_edge_count,
            })
        inflated = snapshot_grid(initial_snapshot, replace_99=True)
        graph = build_graph(inflated, 2.0, 4.5, 0.9, 0.15)
        safe, component = graph_connectivity(graph, robot_x, robot_y, 0.3)
        sensitivity.append({
            'run': run, 'kind': 'raw99_as_traversable', 'value': 1.0,
            'nodes': len(graph.nodes), 'base_edges': len(graph.edges),
            'safe_edges': safe, 'current_component_nodes': component,
            'blocked_pairs': graph.blocked_edge_count,
        })
        for offset_x in (0.0, 0.5, 1.0, 1.5):
            for offset_y in (0.0, 0.5, 1.0, 1.5):
                nodes, edges, safe, blocked = offset_graph(
                    grid, 2.0, offset_x, offset_y)
                sensitivity.append({
                    'run': run, 'kind': 'lattice_phase_xy_m',
                    'value': '{:.1f},{:.1f}'.format(offset_x, offset_y),
                    'nodes': nodes, 'base_edges': edges,
                    'safe_edges': safe, 'current_component_nodes': '',
                    'blocked_pairs': blocked,
                })

    # 边界型 diag01 首次 target 与失败型 diag03/04 首次出现 3 nodes 的帧。
    selections = {
        'diag01': lambda row: row['greedy_valid'] == 'True',
        'diag03': lambda row: int(row['graph_nodes']) >= 3,
        'diag04': lambda row: int(row['graph_nodes']) >= 3,
    }
    for run, predicate in selections.items():
        metadata, rows, snapshots = run_data[run]
        selected = next(row for row in rows if predicate(row))
        # graph_diagnostics 与 timeseries 共用 sample_index。
        details_path = root / 'scene3' / run / 'diagnostic' / 'graph_diagnostics.jsonl.gz'
        with gzip.open(details_path, 'rt') as stream:
            detail = None
            for line in stream:
                candidate = json.loads(line)
                if candidate['sample_index'] == int(selected['sample_index']):
                    detail = candidate
                    break
        if detail is None:
            raise RuntimeError('缺少 sample {} 的 edge 诊断'.format(
                selected['sample_index']))
        for edge in detail['edge_pairs']:
            if edge['within_edge_radius'] and edge['reason'] != 'BLOCKED':
                edge_samples.append({
                    'run': run,
                    'relative_time_s': (float(selected['ros_timestamp']) -
                                        metadata['benchmark_start_ros_s']),
                    'from_xy': '{},{}'.format(edge['x0'], edge['y0']),
                    'to_xy': '{},{}'.format(edge['x1'], edge['y1']),
                    'unknown_ratio': edge['unknown_ratio'],
                    'reason': edge['reason'],
                })
    return checkpoints, transitions, initial_rejections, sensitivity, edge_samples, run_data


def plots(output, run_data, edge_samples):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    import numpy as np
    from matplotlib.colors import ListedColormap
    from matplotlib.lines import Line2D
    from matplotlib.patches import Patch

    colors = {'diag01': '#d97706', 'diag02': '#16803c',
              'diag03': '#c53030', 'diag04': '#7b2cbf'}
    fields = (
        ('continuous_cells_0_98', 'Traversable cells (raw 0-98)'),
        ('registered_points', 'Registered cloud points'),
        ('graph_nodes', 'Graph nodes'),
        ('safe_current_component_nodes', 'Safe current component nodes'),
        ('funnel_reachable_safe', 'Reachable candidates'),
    )
    fig, axes = plt.subplots(len(fields), 1, figsize=(9, 12), sharex=True)
    for run, (metadata, rows, _) in run_data.items():
        t0 = metadata['benchmark_start_ros_s']
        times = [float(row['ros_timestamp']) - t0 for row in rows]
        for axis, (field, label) in zip(axes, fields):
            axis.plot(times, [float(row[field]) for row in rows],
                      label=run, color=colors[run], linewidth=1.4)
            axis.set_ylabel(label)
            axis.grid(alpha=0.25)
    axes[0].legend(ncol=4, fontsize=8)
    axes[-1].set_xlabel('Time from formal benchmark start (s)')
    fig.tight_layout()
    fig.savefig(output / 'coldstart_timeseries.png', dpi=180)
    plt.close(fig)

    fig, axis = plt.subplots(figsize=(8, 4.5))
    bins = np.linspace(0.0, 1.0, 11)
    for run in ('diag01', 'diag03', 'diag04'):
        values = [float(row['unknown_ratio']) for row in edge_samples
                  if row['run'] == run]
        axis.hist(values, bins=bins, alpha=0.45, label=run)
    axis.axvline(0.3, color='black', linestyle='--', label='threshold=0.3')
    axis.set_xlabel('Candidate base-edge unknown ratio')
    axis.set_ylabel('Count')
    axis.legend()
    axis.grid(alpha=0.25)
    fig.tight_layout()
    fig.savefig(output / 'edge_unknown_ratio_histogram.png', dpi=180)
    plt.close(fig)

    fig, axes = plt.subplots(1, 2, figsize=(12, 4.5), sharex=True, sharey=True)
    for axis, run in zip(axes, ('diag02', 'diag03')):
        metadata, rows, snapshots = run_data[run]
        row = rows[0]
        snap = snapshots[int(row['sample_index'])]
        data = np.array(snap['data']).reshape(snap['height'], snap['width'])
        rendered = np.zeros(data.shape, dtype=np.int8)
        rendered[(data >= 0) & (data <= 98)] = 1
        rendered[data == 99] = 2
        rendered[data >= 100] = 3
        extent = [snap['origin_x'], snap['origin_x'] + snap['width'] * snap['resolution'],
                  snap['origin_y'], snap['origin_y'] + snap['height'] * snap['resolution']]
        axis.imshow(rendered, origin='lower', extent=extent, interpolation='nearest',
                    cmap=ListedColormap(('#eeeeee', '#3ca370', '#f0a128', '#c83f49')),
                    vmin=0, vmax=3, aspect='equal')
        y_values = np.arange(math.ceil(snap['origin_y'] / 2.0) * 2.0,
                             snap['origin_y'] + snap['height'] * snap['resolution'], 2.0)
        x_values = np.arange(math.ceil(snap['origin_x'] / 2.0) * 2.0,
                             snap['origin_x'] + snap['width'] * snap['resolution'], 2.0)
        for y in y_values:
            for x in x_values:
                query = snapshot_grid(snap).query(float(x), float(y))
                if query.known and not query.blocked:
                    axis.plot(x, y, 'o', markersize=5, color='#00e5ff',
                              markeredgecolor='black', markeredgewidth=0.4)
                else:
                    axis.plot(x, y, 'x', markersize=3, color='black')
        axis.set_xlim(-2, 6)
        axis.set_ylim(-3, 2)
        axis.set_title('{} initial map'.format(run))
        axis.set_xlabel('map x (m)')
        axis.grid(alpha=0.2)
    axes[0].set_ylabel('map y (m)')
    axes[1].legend(handles=[
        Patch(color='#eeeeee', label='unknown'),
        Patch(color='#3ca370', label='raw 0-98'),
        Patch(color='#f0a128', label='raw 99'),
        Patch(color='#c83f49', label='raw >=100'),
        Line2D([], [], marker='o', linestyle='None', color='#00e5ff',
               markeredgecolor='black', label='generated lattice node'),
        Line2D([], [], marker='x', linestyle='None', color='black',
               label='rejected lattice point'),
    ], fontsize=7, loc='lower right')
    fig.tight_layout()
    fig.savefig(output / 'initial_map_lattice_diag02_vs_diag03.png', dpi=180)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--formal-root', required=True)
    parser.add_argument('--diagnostic-root', required=True)
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    output = pathlib.Path(args.output)
    output.mkdir(parents=True, exist_ok=True)
    formal = formal_timeline(pathlib.Path(args.formal_root))
    diagnostic = diagnostic_outputs(pathlib.Path(args.diagnostic_root))
    checkpoints, transitions, rejections, sensitivity, edge_samples, run_data = diagnostic
    write_csv(output / 'existing_formal_timeline.csv', formal)
    write_csv(output / 'diagnostic_checkpoints.csv', checkpoints)
    write_csv(output / 'diagnostic_transition_times.csv', transitions)
    write_csv(output / 'initial_lattice_rejections.csv', rejections)
    write_csv(output / 'offline_sensitivity.csv', sensitivity)
    write_csv(output / 'edge_unknown_ratio_samples.csv', edge_samples)
    plots(output, run_data, edge_samples)
    print(json.dumps({
        'formal_rows': len(formal), 'diagnostic_rows': len(checkpoints),
        'transitions': transitions, 'sensitivity_rows': len(sensitivity),
        'edge_samples': edge_samples,
    }, indent=2, ensure_ascii=False))


if __name__ == '__main__':
    main()
