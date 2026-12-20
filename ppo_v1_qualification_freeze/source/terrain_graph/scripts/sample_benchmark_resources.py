#!/usr/bin/env python3
"""Benchmark 资源采样 sidecar。

Greedy-Terrain-v1 的 execution manager 已被 manifest 冻结，只记录
sensor_conversion / fitplane CPU，不记录 gzserver。跨场景 benchmark 需要
gzserver CPU/RSS 与长时退化证据，因此用独立进程采样，不触碰冻结算法。

采样只读 /proc 与 ROS /clock，不向仿真发布任何话题。
"""

import argparse
import csv
import os
import pathlib
import signal
import sys
import time

import psutil

# 进程按命令行模式归类；与 execution_manager 的口径保持一致，
# 另外补上 gzserver/gzclient 与 Graph/Greedy/planner 节点。
PATTERNS = (
    ('gzserver', 'gzserver'),
    ('gzclient', 'gzclient'),
    ('sensor_conversion', 'slam_sim_output_node'),
    ('fitplane', 'Traversibility_mapping'),
    ('terrain_graph', 'terrain_graph_node.py'),
    ('informative_graph', 'informative_graph_node.py'),
    ('greedy_selector', 'greedy_selector_node.py'),
    ('execution_manager', 'greedy_execution_manager_node.py'),
    ('local_planner', 'localPlanner'),
    ('path_follower', 'pathFollower'),
)
FIELDS = (['wall_timestamp'] +
          ['{}_{}'.format(name, suffix)
           for name, _ in PATTERNS
           for suffix in ('cpu_percent', 'rss_bytes', 'process_count')] +
          ['system_cpu_percent', 'system_available_bytes'])


class Sampler(object):
    """按 pattern 聚合进程资源；对同名多进程求和。"""

    def __init__(self):
        self._tracked = {}

    def sample(self):
        totals = {name: {'cpu_percent': 0.0, 'rss_bytes': 0,
                         'process_count': 0} for name, _ in PATTERNS}
        live = set()
        for process in psutil.process_iter(['pid', 'cmdline']):
            try:
                command = ' '.join(process.info['cmdline'] or [])
            except (psutil.NoSuchProcess, psutil.AccessDenied):
                continue
            if not command:
                continue
            for name, pattern in PATTERNS:
                if pattern not in command:
                    continue
                pid = process.info['pid']
                live.add(pid)
                try:
                    tracked = self._tracked.get(pid)
                    if tracked is None:
                        tracked = psutil.Process(pid)
                        self._tracked[pid] = tracked
                        # 第一次调用返回 0.0，仅用于建立基线。
                        tracked.cpu_percent(None)
                    totals[name]['cpu_percent'] += tracked.cpu_percent(None)
                    totals[name]['rss_bytes'] += tracked.memory_info().rss
                    totals[name]['process_count'] += 1
                except (psutil.NoSuchProcess, psutil.AccessDenied,
                        psutil.ZombieProcess):
                    continue
        self._tracked = {pid: proc for pid, proc in self._tracked.items()
                         if pid in live}
        return totals


# 采样刻意不引入 rospy：sidecar 必须能在 ROS master 就绪之前启动，而
# rospy.init_node 在没有 master 时会阻塞在注册上。仿真时间通过 wall_timestamp
# 与冻结 execution manager 已记录的 runtime.csv(wall_timestamp, ros_timestamp)
# 对齐即可，无需 sidecar 自己订阅 /clock。


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', required=True)
    parser.add_argument('--interval', type=float, default=1.0)
    args = parser.parse_args()

    output = pathlib.Path(args.output).resolve()
    output.parent.mkdir(parents=True, exist_ok=True)
    stop = {'flag': False}

    def handle(_signum, _frame):
        stop['flag'] = True

    signal.signal(signal.SIGINT, handle)
    signal.signal(signal.SIGTERM, handle)

    sampler = Sampler()
    psutil.cpu_percent(None)
    sampler.sample()  # 建立 CPU 基线，首行不会是全 0。
    time.sleep(min(1.0, args.interval))

    with open(output, 'w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=FIELDS)
        writer.writeheader()
        while not stop['flag']:
            totals = sampler.sample()
            row = {'wall_timestamp': time.time(),
                   'system_cpu_percent': psutil.cpu_percent(None),
                   'system_available_bytes': psutil.virtual_memory().available}
            for name, _ in PATTERNS:
                for suffix, value in totals[name].items():
                    row['{}_{}'.format(name, suffix)] = value
            writer.writerow(row)
            stream.flush()
            os.fsync(stream.fileno())
            deadline = time.monotonic() + args.interval
            while not stop['flag'] and time.monotonic() < deadline:
                time.sleep(0.1)
    return 0


if __name__ == '__main__':
    sys.exit(main())
