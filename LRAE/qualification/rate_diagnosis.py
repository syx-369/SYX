#!/usr/bin/env python3
"""用一个连续运行采集 30/60/120 秒嵌套窗口的消息率、RTF、点数与进程 CPU。"""

import argparse
import collections
import json
import os
import time
from pathlib import Path

import rospy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import OccupancyGrid

try:
    from gazebo_msgs.msg import PerformanceMetrics
except ImportError:
    PerformanceMetrics = None


PROCESS_TOKENS = {
    'gazebo': 'gzserver',
    'sensor_conversion': 'slam_sim_output_node',
    'fitplane': 'Traversibility_mapping',
}


def find_pids():
    found = {name: [] for name in PROCESS_TOKENS}
    for entry in os.listdir('/proc'):
        if not entry.isdigit():
            continue
        try:
            cmdline = Path('/proc', entry, 'cmdline').read_bytes().replace(b'\0', b' ').decode(errors='ignore')
        except (OSError, PermissionError):
            continue
        for name, token in PROCESS_TOKENS.items():
            if token in cmdline and 'rate_diagnosis.py' not in cmdline:
                found[name].append(int(entry))
    return found


def process_ticks(pid):
    try:
        fields = Path('/proc', str(pid), 'stat').read_text().split()
        return int(fields[13]) + int(fields[14])
    except (OSError, ValueError, IndexError):
        return None


def rate(records, end_s):
    chosen = [record for record in records if record['wall'] <= end_s]
    result = {'messages': len(chosen)}
    if len(chosen) >= 2:
        wall_dt = chosen[-1]['wall'] - chosen[0]['wall']
        ros_dt = chosen[-1]['ros'] - chosen[0]['ros']
        stamp_dt = chosen[-1]['stamp'] - chosen[0]['stamp']
        result['wall_hz'] = (len(chosen) - 1) / wall_dt if wall_dt > 0 else None
        result['sim_receive_hz'] = (len(chosen) - 1) / ros_dt if ros_dt > 0 else None
        result['header_stamp_hz'] = (len(chosen) - 1) / stamp_dt if stamp_dt > 0 else None
    points = [record.get('points') for record in chosen if record.get('points') is not None]
    if points:
        result.update(first_points=points[0], last_points=points[-1],
                      min_points=min(points), max_points=max(points),
                      point_growth=points[-1] - points[0])
    return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', required=True)
    parser.add_argument('--seconds', type=float, default=120.0)
    args = parser.parse_args()

    rospy.init_node('rate_diagnosis', anonymous=True)
    start = time.monotonic()
    records = collections.defaultdict(list)
    clocks = []
    gazebo_metrics = []

    def message_callback(message, topic):
        item = {
            'wall': time.monotonic() - start,
            'ros': rospy.Time.now().to_sec(),
            'stamp': message.header.stamp.to_sec(),
        }
        if isinstance(message, PointCloud2):
            item['points'] = message.width * message.height
        records[topic].append(item)

    def clock_callback(message):
        clocks.append({'wall': time.monotonic() - start, 'sim': message.clock.to_sec()})

    def metrics_callback(message):
        gazebo_metrics.append({'wall': time.monotonic() - start,
                               'rtf': message.real_time_factor})

    rospy.Subscriber('/velodyne_points', PointCloud2, message_callback,
                     callback_args='/velodyne_points', queue_size=100)
    rospy.Subscriber('/registered_point_cloud', PointCloud2, message_callback,
                     callback_args='/registered_point_cloud', queue_size=20)
    rospy.Subscriber('/plane_OccMap', OccupancyGrid, message_callback,
                     callback_args='/plane_OccMap', queue_size=20)
    rospy.Subscriber('/clock', Clock, clock_callback, queue_size=100)
    if PerformanceMetrics is not None:
        rospy.Subscriber('/gazebo/performance_metrics', PerformanceMetrics,
                         metrics_callback, queue_size=20)

    tick_hz = os.sysconf(os.sysconf_names['SC_CLK_TCK'])
    cpu_records = collections.defaultdict(list)
    last_cpu = {}
    while time.monotonic() - start < args.seconds and not rospy.is_shutdown():
        sample_wall = time.monotonic() - start
        for name, pids in find_pids().items():
            ticks = sum(value for value in (process_ticks(pid) for pid in pids) if value is not None)
            key = (name, tuple(pids))
            if key in last_cpu:
                previous_wall, previous_ticks = last_cpu[key]
                elapsed = sample_wall - previous_wall
                if elapsed > 0:
                    cpu_records[name].append({
                        'wall': sample_wall,
                        'percent_one_core': 100.0 * (ticks - previous_ticks) / tick_hz / elapsed,
                        'pids': pids,
                    })
            last_cpu[key] = (sample_wall, ticks)
        time.sleep(1.0)

    windows = {}
    for end_s in (30, 60, 120):
        if args.seconds + 0.5 < end_s:
            continue
        window = {'topics': {topic: rate(items, end_s) for topic, items in records.items()}}
        clock_window = [item for item in clocks if item['wall'] <= end_s]
        if len(clock_window) >= 2:
            wall_dt = clock_window[-1]['wall'] - clock_window[0]['wall']
            sim_dt = clock_window[-1]['sim'] - clock_window[0]['sim']
            window['gazebo_rtf_from_clock'] = sim_dt / wall_dt if wall_dt > 0 else None
        metrics_window = [item['rtf'] for item in gazebo_metrics if item['wall'] <= end_s]
        if metrics_window:
            window['gazebo_reported_rtf_mean'] = sum(metrics_window) / len(metrics_window)
        window['cpu'] = {}
        for name in PROCESS_TOKENS:
            samples = [item['percent_one_core'] for item in cpu_records[name] if item['wall'] <= end_s]
            window['cpu'][name] = {
                'samples': len(samples),
                'mean_percent_one_core': sum(samples) / len(samples) if samples else None,
                'max_percent_one_core': max(samples) if samples else None,
            }
        windows[str(end_s)] = window

    result = {
        'requested_wall_seconds': args.seconds,
        'actual_wall_seconds': time.monotonic() - start,
        'windows': windows,
        'notes': {
            'window_definition': '同一次连续运行，从诊断节点启动时刻起算的嵌套窗口',
            'cpu_definition': '单核容量百分比；100% 表示占满一个逻辑核',
            'rtf_definition': '/clock 仿真时间增量除以墙钟时间增量',
        },
    }
    output = Path(args.output)
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(result, ensure_ascii=False, indent=2) + '\n')
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
