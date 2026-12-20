#!/usr/bin/env python3
"""对 LRAE 场景执行 A-D 四层、dry-run 的可重复 smoke qualification。"""

import argparse
import csv
import json
import os
import pathlib
import signal
import subprocess
import sys
import time

import psutil


SCENES = {
    1: (-14.0, -14.0, 0.3),
    2: (-27.0, -27.0, 0.3),
    3: (-18.0, -20.0, 0.5),
    4: (0.0, 0.0, 0.5),
}


def capture(command, timeout=15):
    try:
        result = subprocess.run(
            command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            text=True, timeout=timeout, check=False)
        return result.stdout, result.returncode
    except subprocess.TimeoutExpired as error:
        return (error.stdout or '') + (error.stderr or ''), 124


def start_process(command, log_path, environment):
    stream = open(log_path, 'w')
    process = subprocess.Popen(
        command, stdout=stream, stderr=subprocess.STDOUT,
        env=environment, start_new_session=True, text=True)
    return process, stream


def stop_process(process, timeout=20):
    if process.poll() is not None:
        return process.returncode
    for sig, wait_seconds in ((signal.SIGINT, timeout),
                              (signal.SIGTERM, 8),
                              (signal.SIGKILL, 3)):
        try:
            os.killpg(process.pid, sig)
            process.wait(timeout=wait_seconds)
            return process.returncode
        except ProcessLookupError:
            return process.poll()
        except subprocess.TimeoutExpired:
            continue
    return process.poll()


def wait_master(process, timeout):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if process.poll() is not None:
            raise RuntimeError('simulation roslaunch exited before ROS master')
        _, code = capture(['rosnode', 'list'], timeout=5)
        if code == 0:
            return
        time.sleep(1)
    raise RuntimeError('ROS master timeout')


def wait_command(command, process, timeout, description):
    deadline = time.monotonic() + timeout
    last_output = ''
    while time.monotonic() < deadline:
        if process.poll() is not None:
            raise RuntimeError('{}: roslaunch exited'.format(description))
        output, code = capture(command, timeout=min(12, timeout))
        last_output = output
        if code == 0 and output.strip():
            return output
        time.sleep(1)
    raise RuntimeError('{} timeout: {}'.format(description, last_output[-300:]))


def wait_world_model(process, model_name, timeout):
    """等待异步 spawn 完成，并返回包含指定模型的 world properties。"""
    deadline = time.monotonic() + timeout
    last_output = ''
    while time.monotonic() < deadline:
        if process.poll() is not None:
            raise RuntimeError('robot spawn: roslaunch exited')
        output, code = capture(
            ['rosservice', 'call', '/gazebo/get_world_properties'], timeout=12)
        last_output = output
        if code == 0 and model_name in output:
            return output
        time.sleep(1)
    raise RuntimeError(
        'model {!r} did not appear in world: {}'.format(
            model_name, last_output[-300:]))


def clock_time(process, timeout=20):
    output = wait_command(
        ['rostopic', 'echo', '-n', '1', '-p', '/clock'], process,
        timeout, 'first /clock')
    rows = list(csv.reader(output.splitlines()))
    if len(rows) < 2:
        raise RuntimeError('invalid /clock CSV: {}'.format(output[:200]))
    if len(rows[1]) >= 3:
        value = float(rows[1][1]) + float(rows[1][2]) * 1e-9
    elif len(rows[1]) == 2:
        # ROS time 的单字段 CSV 表示是整数纳秒。
        value = float(rows[1][1]) * 1e-9
    else:
        raise RuntimeError('invalid /clock data row: {}'.format(rows[1]))
    return value, output


def wait_csv_nodes(path, process, timeout):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if process.poll() is not None:
            raise RuntimeError('exploration roslaunch exited before graph')
        if path.exists() and path.stat().st_size:
            try:
                with open(path, newline='') as stream:
                    rows = list(csv.DictReader(stream))
                if rows and int(float(rows[-1].get('nodes', 0))) > 0:
                    return rows[-1]
            except (OSError, ValueError, csv.Error):
                pass
        time.sleep(1)
    raise RuntimeError('Terrain Graph nodes timeout')


def gzserver_resources():
    samples = []
    for process in psutil.process_iter(['pid', 'name', 'cmdline', 'memory_info']):
        try:
            command = ' '.join(process.info['cmdline'] or [])
            if 'gzserver' not in command or 'grep' in command:
                continue
            samples.append({
                'pid': process.pid, 'cpu_percent': process.cpu_percent(0.1),
                'rss_bytes': process.memory_info().rss,
                'command': command,
            })
        except (psutil.NoSuchProcess, psutil.AccessDenied):
            continue
    return samples


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--scene', type=int, choices=sorted(SCENES), required=True)
    parser.add_argument('--output-dir', required=True)
    parser.add_argument('--duration', type=float, default=20.0)
    parser.add_argument('--startup-timeout-wall', type=float, default=120.0)
    args = parser.parse_args()
    output = pathlib.Path(args.output_dir).resolve()
    if output.exists() and any(output.iterdir()):
        raise SystemExit('refuse to overwrite {}'.format(output))
    output.mkdir(parents=True, exist_ok=True)
    logs = output / 'logs'
    logs.mkdir()
    environment = os.environ.copy()
    # roslaunch 的 DEBUG 日志会序列化完整子进程环境；资格测试不需要任何
    # 凭据，主动移除它们，避免证据目录意外保存 API key/token/password。
    for key in list(environment):
        upper = key.upper()
        if (upper.endswith('_KEY') or 'TOKEN' in upper or
                'SECRET' in upper or 'PASSWORD' in upper):
            environment.pop(key, None)
    environment['ROS_LOG_DIR'] = str(logs / 'ros')
    os.makedirs(environment['ROS_LOG_DIR'], exist_ok=True)
    spawn = SCENES[args.scene]
    sim_command = [
        'roslaunch', 'terrain_graph', 'benchmark_scene.launch',
        'scene_id:={}'.format(args.scene),
        'spawn_x:={}'.format(spawn[0]), 'spawn_y:={}'.format(spawn[1]),
        'spawn_z:={}'.format(spawn[2]),
    ]
    stack_command = [
        'roslaunch', 'terrain_graph', 'greedy_closed_loop.launch',
        'enable_execution:=false', 'rviz:=false',
        'goal_cycles_csv:={}'.format(output / 'goal_cycles.csv'),
        'runtime_csv:={}'.format(output / 'runtime.csv'),
        'terrain_metrics_csv:={}'.format(output / 'terrain_graph_runtime.csv'),
        'informative_metrics_csv:={}'.format(output / 'informative_runtime.csv'),
        'greedy_metrics_csv:={}'.format(output / 'greedy_runtime.csv'),
        'ranking_jsonl:={}'.format(output / 'candidate_rankings.jsonl'),
    ]
    summary = {
        'scene': args.scene, 'spawn_xyz': list(spawn),
        'duration_requested_sim_s': args.duration,
        'simulation_launch': sim_command, 'exploration_launch': stack_command,
        'enable_execution': False, 'levels': {}, 'timings_wall_s': {},
        'samples': {}, 'result': 'FAIL', 'error': None,
    }
    processes = []
    streams = []
    t0 = time.monotonic()
    try:
        sim, sim_stream = start_process(
            sim_command, logs / 'simulation_console.log', environment)
        processes.append(sim); streams.append(sim_stream)
        wait_master(sim, args.startup_timeout_wall)

        clock0, clock_text = clock_time(sim, args.startup_timeout_wall)
        summary['timings_wall_s']['first_clock'] = time.monotonic() - t0
        (output / 'clock_first.csv').write_text(clock_text)
        # benchmark_scene.launch 会在 Gazebo 就绪后异步 spawn Scout；不能用首次
        # 可调用的 world properties 判定机器人层，否则快机器上会产生竞态误报。
        world = wait_world_model(sim, 'scout', args.startup_timeout_wall)
        summary['timings_wall_s']['world_properties'] = time.monotonic() - t0
        (output / 'world_properties.txt').write_text(world)
        services, _ = capture(['rosservice', 'list'], timeout=10)
        (output / 'rosservices.txt').write_text(services)
        level_a = all(name in services for name in (
            '/gazebo/get_world_properties', '/gazebo/spawn_urdf_model',
            '/gazebo/set_physics_properties'))
        summary['levels']['A_gazebo'] = 'PASS' if level_a else 'FAIL'

        probes = (
            ('odom', '/base_pose_ground_truth/header'),
            ('lidar', '/velodyne_points/header'),
            ('registered', '/registered_point_cloud/header'),
            ('plane_map', '/plane_OccMap/info'),
        )
        for label, topic in probes:
            sample = wait_command(
                ['rostopic', 'echo', '-n', '1', topic], sim,
                args.startup_timeout_wall, 'first {}'.format(topic))
            summary['timings_wall_s']['first_' + label] = time.monotonic() - t0
            (output / '{}_first.txt'.format(label)).write_text(sample)
        model_ok = 'scout' in world
        tf_output, _ = capture(
            ['timeout', '6', 'rosrun', 'tf', 'tf_echo', 'map', 'base_link'],
            timeout=9)
        (output / 'tf_map_to_base_link.txt').write_text(tf_output)
        tf_ok = 'Translation:' in tf_output
        summary['levels']['B_robot'] = (
            'PASS' if model_ok and tf_ok else 'FAIL')
        summary['levels']['C_terrain'] = 'PASS'

        stack, stack_stream = start_process(
            stack_command, logs / 'exploration_console.log', environment)
        processes.append(stack); streams.append(stack_stream)
        graph_row = wait_csv_nodes(
            output / 'terrain_graph_runtime.csv', stack,
            args.startup_timeout_wall)
        summary['timings_wall_s']['first_graph'] = time.monotonic() - t0
        summary['samples']['first_graph_metrics'] = graph_row
        frontier = wait_command(
            ['rostopic', 'echo', '-n', '1',
             '/terrain_graph/informative_metrics'], stack,
            args.startup_timeout_wall, 'Frontier metrics')
        summary['timings_wall_s']['first_frontier'] = time.monotonic() - t0
        (output / 'frontier_first.txt').write_text(frontier)
        greedy = wait_command(
            ['rostopic', 'echo', '-n', '1', '/terrain_graph/greedy_target'],
            stack, args.startup_timeout_wall, 'Greedy target')
        summary['timings_wall_s']['first_greedy'] = time.monotonic() - t0
        (output / 'greedy_target_first.txt').write_text(greedy)
        path = wait_command(
            ['rostopic', 'echo', '-n', '1', '/path/header'], stack,
            args.startup_timeout_wall, 'local planner path')
        (output / 'local_path_first.txt').write_text(path)
        summary['levels']['D_exploration'] = 'PASS'

        smoke_start, _ = clock_time(stack, 20)
        wall_start = time.monotonic()
        deadline = wall_start + max(120, args.duration * 6)
        smoke_end = smoke_start
        while smoke_end - smoke_start < args.duration:
            if sim.poll() is not None or stack.poll() is not None:
                raise RuntimeError('roslaunch exited during smoke window')
            if time.monotonic() > deadline:
                raise RuntimeError('simulation time failed to reach smoke duration')
            time.sleep(2)
            smoke_end, _ = clock_time(stack, 10)
        wall_end = time.monotonic()
        summary['simulation_duration_s'] = smoke_end - smoke_start
        summary['wall_duration_s'] = wall_end - wall_start
        summary['gazebo_rtf'] = ((smoke_end - smoke_start) /
                                 max(1e-9, wall_end - wall_start))
        summary['gzserver_resources'] = gzserver_resources()
        stop_value = wait_command(
            ['rostopic', 'echo', '-n', '1', '/stop'], stack, 10, '/stop')
        (output / 'stop_value.txt').write_text(stop_value)
        summary['dry_run_stop_is_2'] = 'data: 2' in stop_value
        summary['result'] = ('PASS' if
                             all(value == 'PASS' for value in
                                 summary['levels'].values()) and
                             summary['dry_run_stop_is_2'] else 'FAIL')
    except Exception as error:
        summary['error'] = repr(error)
    finally:
        for process in reversed(processes):
            stop_process(process)
        for stream in streams:
            stream.close()
        summary['total_wall_s'] = time.monotonic() - t0
        with open(output / 'summary.json', 'w') as stream:
            json.dump(summary, stream, indent=2, sort_keys=True,
                      ensure_ascii=False)
            stream.write('\n')
    print(json.dumps(summary, indent=2, ensure_ascii=False))
    return 0 if summary['result'] == 'PASS' else 2


if __name__ == '__main__':
    sys.exit(main())
