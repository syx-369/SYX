#!/usr/bin/env python3
"""为每个 Scene 截取一张代表性 RViz 图像。

按协议每个场景最多 1 张、总共最多 4 张。截图只是定性证据，不参与统计；
使用与正式 run 完全相同的冻结参数，但独立启动，不污染正式 run 的输出目录。
"""

import argparse
import os
import pathlib
import re
import signal
import subprocess
import sys
import time

SCENES = {
    1: (-14.0, -14.0, 0.3),
    2: (-27.0, -27.0, 0.3),
    3: (-18.0, -20.0, 0.5),
    4: (0.0, 0.0, 0.5),
}


def scrub_environment():
    environment = os.environ.copy()
    for key in list(environment):
        upper = key.upper()
        if ('KEY' in upper or 'TOKEN' in upper or 'SECRET' in upper or
                'PASSWORD' in upper or 'CREDENTIAL' in upper):
            environment.pop(key, None)
    return environment


def stop(process):
    if process.poll() is not None:
        return
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
        try:
            os.killpg(process.pid, sig)
            process.wait(timeout=12)
            return
        except (ProcessLookupError, subprocess.TimeoutExpired):
            continue


def cleanup():
    for pattern in ('rviz', 'greedy_execution_manager_node.py',
                    'greedy_selector_node.py', 'informative_graph_node.py',
                    'terrain_graph_node.py', 'localPlanner', 'pathFollower',
                    'slam_sim_output_node', 'Traversibility_mapping',
                    'roslaunch', 'gzserver', 'rosmaster'):
        subprocess.run(['pkill', '-TERM', '-f', pattern], capture_output=True)
    time.sleep(3)
    for pattern in ('roslaunch', 'gzserver', 'rosmaster', 'rviz'):
        subprocess.run(['pkill', '-KILL', '-f', pattern], capture_output=True)
    time.sleep(2)


def capture_window(output_path):
    """抓取 RViz 窗口而不是整块桌面。"""
    tree = subprocess.check_output(['xwininfo', '-root', '-tree'], text=True)
    line = None
    for item in tree.splitlines():
        if 'RViz' in item and '.rviz' in item:
            line = item
            break
    if line is None:
        raise RuntimeError('没有找到 RViz 窗口')
    window_id = int(re.search(r'0x[0-9a-f]+', line).group(), 16)
    subprocess.run(['xdotool', 'windowactivate', '--sync', str(window_id)],
                   check=False)
    time.sleep(2)
    from PyQt5.QtWidgets import QApplication
    app = QApplication.instance() or QApplication([])
    pixmap = app.primaryScreen().grabWindow(window_id)
    if not pixmap.save(str(output_path)):
        raise RuntimeError('保存截图失败: {}'.format(output_path))
    return pixmap.width(), pixmap.height()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--scene', type=int, choices=sorted(SCENES),
                        required=True)
    parser.add_argument('--output', required=True)
    parser.add_argument('--warmup-wall', type=float, default=150.0,
                        help='等待地图/Graph/Target/Path 形成的墙钟时间')
    parser.add_argument('--startup-timeout-wall', type=float, default=300.0)
    args = parser.parse_args()

    output = pathlib.Path(args.output).resolve()
    output.parent.mkdir(parents=True, exist_ok=True)
    environment = scrub_environment()
    logs = output.parent / 'logs'
    logs.mkdir(parents=True, exist_ok=True)
    spawn = SCENES[args.scene]

    cleanup()
    processes = []
    streams = []
    try:
        sim_log = open(logs / 'scene{}_sim.log'.format(args.scene), 'w')
        streams.append(sim_log)
        sim = subprocess.Popen(
            ['roslaunch', 'terrain_graph', 'benchmark_scene.launch',
             'scene_id:={}'.format(args.scene),
             'spawn_x:={}'.format(spawn[0]), 'spawn_y:={}'.format(spawn[1]),
             'spawn_z:={}'.format(spawn[2])],
            stdout=sim_log, stderr=subprocess.STDOUT, env=environment,
            start_new_session=True, text=True)
        processes.append(sim)

        deadline = time.monotonic() + args.startup_timeout_wall
        while time.monotonic() < deadline:
            result = subprocess.run(['rostopic', 'list'], capture_output=True,
                                    text=True, timeout=10)
            topics = set(result.stdout.split())
            if {'/clock', '/plane_OccMap', '/laser_odom_init'} <= topics:
                break
            time.sleep(4)
        else:
            raise RuntimeError('Scene {} 仿真前端就绪超时'.format(args.scene))

        stack_log = open(logs / 'scene{}_stack.log'.format(args.scene), 'w')
        streams.append(stack_log)
        stack = subprocess.Popen(
            ['roslaunch', 'terrain_graph', 'greedy_closed_loop.launch',
             'enable_execution:=true', 'rviz:=true',
             'goal_cycles_csv:={}'.format(
                 logs / 'scene{}_cycles.csv'.format(args.scene)),
             'runtime_csv:={}'.format(
                 logs / 'scene{}_runtime.csv'.format(args.scene)),
             'ranking_jsonl:={}'.format(
                 logs / 'scene{}_rankings.jsonl'.format(args.scene))],
            stdout=stack_log, stderr=subprocess.STDOUT, env=environment,
            start_new_session=True, text=True)
        processes.append(stack)

        # 等 Terrain Map / Graph / Frontier / Target / Path 都形成再截图。
        time.sleep(args.warmup_wall)
        width, height = capture_window(output)
        print('{} {}x{}'.format(output, width, height))
    finally:
        for process in reversed(processes):
            stop(process)
        for stream in streams:
            stream.close()
        cleanup()
    return 0


if __name__ == '__main__':
    sys.exit(main())
