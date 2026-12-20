#!/usr/bin/env python3
"""汇总 Greedy 闭环运行 CSV，输出机器可读 JSON。"""

import argparse
import csv
import json
import statistics


RATE_FIELDS = (
    'velodyne_hz_sim', 'registered_hz_sim', 'plane_hz_sim',
    'informative_graph_hz_sim', 'greedy_hz_sim', 'local_planner_hz_sim',
    'gazebo_rtf', 'sensor_conversion_cpu', 'fitplane_cpu',
)
PROGRESS_FIELDS = (
    'known_cells', 'known_area_m2', 'frontier_cells', 'frontier_clusters',
    'visited_nodes', 'travelled_distance_m',
)


def numeric(rows, field):
    return [float(row[field]) for row in rows]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--runtime-csv', required=True)
    parser.add_argument('--cycles-csv', required=True)
    parser.add_argument('--output', required=True)
    args = parser.parse_args()

    with open(args.runtime_csv, newline='') as stream:
        runtime = list(csv.DictReader(stream))
    with open(args.cycles_csv, newline='') as stream:
        cycles = list(csv.DictReader(stream))
    if len(runtime) < 3:
        raise ValueError('runtime CSV 至少需要 3 行')

    summary = {
        'runtime_rows': len(runtime),
        'wall_duration_s': numeric(runtime, 'wall_timestamp')[-1] -
        numeric(runtime, 'wall_timestamp')[0],
        'simulation_duration_s': numeric(runtime, 'ros_timestamp')[-1] -
        numeric(runtime, 'ros_timestamp')[0],
        'progress': {},
        'runtime_health': {},
        'cycles': {
            'recorded': len(cycles),
            'reached': sum(row['result'] == 'REACHED' for row in cycles),
            'failed': sum(row['result'] in ('FAILED', 'TIMEOUT') for row in cycles),
            'cancelled': sum(row['result'] == 'CANCELLED' for row in cycles),
            'actual_travel_distance_sum_m': sum(
                float(row['actual_travel_distance']) for row in cycles),
            'records': cycles,
        },
    }
    for field in PROGRESS_FIELDS:
        values = numeric(runtime, field)
        summary['progress'][field] = {
            'start': values[0], 'end': values[-1],
            'delta': values[-1] - values[0],
            'minimum': min(values), 'maximum': max(values),
        }
    # 去掉启动时首两行，避免 ROS /clock 尚未稳定产生的虚假 RTF/Hz。
    for field in RATE_FIELDS:
        values = numeric(runtime, field)[2:]
        summary['runtime_health'][field] = {
            'mean': statistics.mean(values),
            'median': statistics.median(values),
            'minimum': min(values), 'maximum': max(values),
        }
    with open(args.output, 'w') as stream:
        json.dump(summary, stream, indent=2, sort_keys=True)
        stream.write('\n')
    print(json.dumps(summary, indent=2, sort_keys=True))


if __name__ == '__main__':
    main()
