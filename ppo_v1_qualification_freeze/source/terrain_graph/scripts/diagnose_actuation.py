#!/usr/bin/env python3
"""诊断闭环执行时机器人是否真正前进。

单独一个进程内完成启动、观测、清理，避免外部 shell 超时杀掉整个进程组后
在半启动状态下取样导致误判。只读取话题，不修改任何算法与参数。
"""

import argparse
import collections
import json
import os
import pathlib
import signal
import subprocess
import sys
import time

SCENES = {1: (-14.0, -14.0, 0.3), 2: (-27.0, -27.0, 0.3),
          3: (-18.0, -20.0, 0.5), 4: (0.0, 0.0, 0.5)}


def scrub():
    environment = os.environ.copy()
    for key in list(environment):
        upper = key.upper()
        if ('KEY' in upper or 'TOKEN' in upper or 'SECRET' in upper or
                'PASSWORD' in upper or 'CREDENTIAL' in upper):
            environment.pop(key, None)
    return environment


def cleanup():
    for pattern in ('greedy_execution_manager_node.py', 'greedy_selector_node.py',
                    'informative_graph_node.py', 'terrain_graph_node.py',
                    'localPlanner', 'pathFollower', 'slam_sim_output_node',
                    'Traversibility_mapping', 'roslaunch', 'gzserver',
                    'gzclient', 'rosmaster'):
        subprocess.run(['pkill', '-TERM', '-f', pattern], capture_output=True)
    time.sleep(3)
    for pattern in ('roslaunch', 'gzserver', 'rosmaster'):
        subprocess.run(['pkill', '-KILL', '-f', pattern], capture_output=True)
    time.sleep(2)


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


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--scene', type=int, default=1, choices=sorted(SCENES))
    parser.add_argument('--observe-seconds', type=float, default=180.0)
    parser.add_argument('--output', required=True)
    args = parser.parse_args()

    output = pathlib.Path(args.output).resolve()
    output.mkdir(parents=True, exist_ok=True)
    environment = scrub()
    environment['ROS_LOG_DIR'] = str(output / 'ros')
    os.makedirs(environment['ROS_LOG_DIR'], exist_ok=True)
    spawn = SCENES[args.scene]

    cleanup()
    processes = []
    result = {'scene': args.scene, 'observations': []}
    try:
        sim_log = open(output / 'sim.log', 'w')
        sim = subprocess.Popen(
            ['roslaunch', 'terrain_graph', 'benchmark_scene.launch',
             'scene_id:={}'.format(args.scene),
             'spawn_x:={}'.format(spawn[0]), 'spawn_y:={}'.format(spawn[1]),
             'spawn_z:={}'.format(spawn[2])],
            stdout=sim_log, stderr=subprocess.STDOUT, env=environment,
            start_new_session=True, text=True)
        processes.append(sim)

        deadline = time.monotonic() + 240
        while time.monotonic() < deadline:
            probe = subprocess.run(['rostopic', 'list'], capture_output=True,
                                   text=True, env=environment)
            if '/plane_OccMap' in probe.stdout and '/clock' in probe.stdout:
                break
            time.sleep(4)

        stack_log = open(output / 'stack.log', 'w')
        stack = subprocess.Popen(
            ['roslaunch', 'terrain_graph', 'greedy_closed_loop.launch',
             'enable_execution:=true', 'rviz:=false',
             'goal_cycles_csv:={}'.format(output / 'cycles.csv'),
             'runtime_csv:={}'.format(output / 'runtime.csv'),
             'ranking_jsonl:={}'.format(output / 'rank.jsonl')],
            stdout=stack_log, stderr=subprocess.STDOUT, env=environment,
            start_new_session=True, text=True)
        processes.append(stack)

        # 以全速率把 /cmd_vel 落盘：1 Hz 抽样可能恰好落在线速度为 0 的相位，
        # 必须用完整序列判断 pathFollower 是否真的从未输出前进速度。
        cmd_dump = open(output / 'cmd_vel_full.txt', 'w')
        cmd_recorder = subprocess.Popen(
            ['rostopic', 'echo', '-p', '/cmd_vel'],
            stdout=cmd_dump, stderr=subprocess.STDOUT, env=environment,
            start_new_session=True, text=True)
        processes.append(cmd_recorder)

        # 在同一进程内持续取样，避免外部超时打断整个进程组。
        end = time.monotonic() + args.observe_seconds
        while time.monotonic() < end:
            sample = {'wall': time.time()}
            for topic in ('/stop', '/cmd_vel', '/way_point', '/path',
                          '/laser_odom_init'):
                # 话题可能暂时没有发布者；超时记为 <no message>，不中断诊断。
                try:
                    probe = subprocess.run(
                        ['rostopic', 'echo', '-n', '1', topic],
                        capture_output=True, text=True, env=environment,
                        timeout=12)
                    text = probe.stdout.strip()
                except subprocess.TimeoutExpired:
                    text = '<no message>'
                sample[topic] = text[:400]
                if topic == '/path':
                    sample['path_point_count'] = text.count('position:')
            # pathFollower 的前进条件依赖 /state_estimation 的 yaw 反馈；
            # 确认它到底有没有订阅到 odometry。
            info = subprocess.run(
                ['rostopic', 'info', '/state_estimation'],
                capture_output=True, text=True, env=environment, timeout=12)
            sample['state_estimation_info'] = info.stdout.strip()[:500]
            result['observations'].append(sample)
            time.sleep(12)
    finally:
        for process in reversed(processes):
            stop(process)
        cleanup()

    # 汇总：pathFollower 是否真的输出了非零线速度
    linear = []
    for sample in result['observations']:
        text = sample.get('/cmd_vel', '')
        for line in text.splitlines():
            stripped = line.strip()
            if stripped.startswith('x:') and len(linear) < len(
                    result['observations']):
                try:
                    linear.append(float(stripped.split(':', 1)[1]))
                except ValueError:
                    pass
                break
    result['cmd_linear_x_samples'] = linear
    result['nonzero_linear_samples'] = sum(
        1 for value in linear if abs(value) > 0.01)
    result['stop_values'] = collections.Counter(
        sample.get('/stop', '') for sample in result['observations'])
    result['stop_values'] = {key: value for key, value
                             in result['stop_values'].items()}
    with open(output / 'diagnosis.json', 'w') as stream:
        json.dump(result, stream, indent=2, ensure_ascii=False)
        stream.write('\n')
    print(json.dumps({
        'observations': len(result['observations']),
        'cmd_linear_x_samples': linear,
        'nonzero_linear_samples': result['nonzero_linear_samples'],
        'path_point_counts': [sample['path_point_count']
                              for sample in result['observations']],
        'stop_values': result['stop_values'],
    }, indent=2, ensure_ascii=False))
    return 0


if __name__ == '__main__':
    sys.exit(main())
